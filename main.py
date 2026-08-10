"""Run the MOVU edge-telemetry simulator and optional Rich dashboard."""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import select
import sys
import time
from collections.abc import Sequence
from pathlib import Path
from typing import Callable

from rich.console import Console, Group
from rich.layout import Layout
from rich.live import Live
from rich.panel import Panel
from rich.text import Text

from src.plc_server import PlcSimulator
from src.ros2_compat import NodeAPI, create_node
from src.ros2_telemetry_node import TelemetryBridge
from src.safety_monitor import SafetyMonitor


LOGGER = logging.getLogger(__name__)
_CONFIG_PATH = Path(__file__).with_name("config") / "plc_registers.json"
_DASHBOARD_MAX_HZ = 10.0


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line options for a simulator session.

    Args:
        argv: Optional argument sequence, excluding the executable name.

    Returns:
        The validated parsed argument namespace.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="Modbus listener host")
    parser.add_argument("--port", type=_port, default=5020, help="Modbus listener port")
    parser.add_argument(
        "--hz",
        type=_positive_float,
        default=_DASHBOARD_MAX_HZ,
        help="dashboard refresh rate (capped at 10 Hz)",
    )
    parser.add_argument(
        "--duration",
        type=_nonnegative_float,
        default=None,
        help="optional session duration in seconds",
    )
    parser.add_argument(
        "--scenario",
        choices=("calm", "busy", "estop-demo"),
        default="calm",
        help="deterministic obstacle scenario",
    )
    parser.add_argument("--seed", type=int, default=42, help="deterministic RNG seed")
    parser.add_argument("--headless", action="store_true", help="emit JSON rather than UI")
    parser.add_argument(
        "--log-level",
        choices=("DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"),
        default="WARNING",
        type=str.upper,
        help="Python logging level",
    )
    parser.add_argument("--no-color", action="store_true", help="disable Rich color")
    return parser.parse_args(argv)


async def async_main(args: argparse.Namespace) -> int:
    """Run the PLC, bridge, safety monitor, and display until termination.

    The return code remains zero for normal duration expiry and explicit Ctrl-C;
    startup and teardown are deliberately ordered to preserve safe boundaries.
    """
    _configure_logging(args.log_level)
    started_at = time.monotonic()
    plc = PlcSimulator(args.host, args.port, _CONFIG_PATH, args.seed, args.scenario)
    bridge_node = create_node("telemetry_bridge")
    safety_node = create_node("safety_monitor")
    dashboard_node = create_node("dashboard")
    bridge = TelemetryBridge(
        args.host, args.port, _CONFIG_PATH, bridge_node, reconnect_seed=args.seed
    )
    safety = SafetyMonitor(args.host, args.port, _CONFIG_PATH, safety_node)
    dashboard = Dashboard(
        dashboard_node,
        refresh_hz=min(float(args.hz), _DASHBOARD_MAX_HZ),
        no_color=bool(args.no_color),
    )
    try:
        plc.start()
        bridge.start()
        safety.start()
        dashboard.start(headless=bool(args.headless))
        await _run_session(args, plc, bridge, safety, dashboard, started_at)
    except KeyboardInterrupt:
        LOGGER.info("KeyboardInterrupt received; ending simulator session")
    finally:
        # Dashboard first prevents it from issuing a late command during shutdown.
        dashboard.stop()
        await safety.stop()
        await bridge.stop()
        plc.stop()
        _print_summary(bridge, safety, started_at)
    return 0


async def _run_session(
    args: argparse.Namespace,
    plc: PlcSimulator,
    bridge: TelemetryBridge,
    safety: SafetyMonitor,
    dashboard: "Dashboard",
    started_at: float,
) -> None:
    """Poll controls and render or emit telemetry until a stop condition occurs."""
    stopped = asyncio.Event()
    next_headless_emit_at = started_at
    next_refresh_at = started_at
    command_target = 0
    while not stopped.is_set():
        _spin_nodes(bridge.node, safety.node, dashboard.node)
        now = time.monotonic()
        if args.duration is not None and now - started_at >= args.duration:
            stopped.set()
            continue

        if not args.headless:
            command_target = _handle_hotkey(
                _read_hotkey(), stopped, plc, safety, dashboard.command, command_target
            )
            if now >= next_refresh_at:
                dashboard.update(bridge, safety, now - started_at)
                next_refresh_at = now + (1.0 / min(float(args.hz), _DASHBOARD_MAX_HZ))
        elif bridge.latest_json is not None and now >= next_headless_emit_at:
            print(bridge.latest_json, flush=True)
            next_headless_emit_at = now + 1.0

        await asyncio.sleep(0.02)


def _spin_nodes(*nodes: NodeAPI) -> None:
    """Service ready bus callbacks while retaining asyncio as the main loop."""
    for node in nodes:
        node.spin_once()


class Dashboard:
    """Small Rich dashboard and command publisher used by the orchestrator."""

    def __init__(self, node: NodeAPI, refresh_hz: float, no_color: bool) -> None:
        """Create dashboard rendering resources without writing to the terminal."""
        self._node = node
        self.command: Callable[[str], None] = node.create_publisher("/amr/cmd_vel")
        self._console = Console(no_color=no_color)
        self._live = Live(
            self._layout("starting", "waiting for telemetry", "waiting for safety", "q quit"),
            console=self._console,
            refresh_per_second=refresh_hz,
            screen=True,
        )
        self._active = False

    @property
    def node(self) -> NodeAPI:
        """Expose the dashboard node for the orchestrator's executor service."""
        return self._node

    def start(self, *, headless: bool) -> None:
        """Start Live rendering unless the caller requested machine-readable output."""
        if not headless:
            self._live.start(refresh=True)
            self._active = True

    def update(
        self, bridge: TelemetryBridge, safety: SafetyMonitor, uptime_s: float
    ) -> None:
        """Refresh the dashboard with the newest runtime state."""
        if not self._active:
            return
        telemetry = bridge.latest
        header = self._header(uptime_s)
        connection = (
            f"state: {bridge.link_state.value}\npackets: {bridge.stats.packets}\n"
            f"reconnects: {bridge.stats.reconnects}"
        )
        metrics = "waiting for telemetry"
        if telemetry is not None:
            metrics = (
                f"velocity: {telemetry.velocity_mm_s} mm/s\n"
                f"battery: {telemetry.battery_pct}%\n"
                f"obstacle: {telemetry.obstacle_cm} cm\n"
                f"E-stop: {telemetry.estop}\nlatency: {telemetry.latency_ms:.2f} ms"
            )
        safety_text = (
            f"trips: {safety.trip_count}\n"
            f"last reaction: {self._reaction_text(safety.last_reaction_ms)}"
        )
        footer = "q quit | e manual E-stop | r reset | +/- speed command"
        self._live.update(self._layout(header, connection, metrics, safety_text, footer))

    def stop(self) -> None:
        """Stop rendering and release the dashboard node."""
        if self._active:
            self._live.stop()
            self._active = False
        self._node.shutdown()

    def _header(self, uptime_s: float) -> str:
        """Return the generic dashboard heading with the selected runtime."""
        clock = time.strftime("%H:%M:%S")
        return (
            "Edge telemetry simulator "
            f"| runtime: {self._node.runtime} | {clock} | uptime {uptime_s:.1f}s"
        )

    @staticmethod
    def _reaction_text(reaction_ms: float | None) -> str:
        return "n/a" if reaction_ms is None else f"{reaction_ms:.2f} ms"

    @staticmethod
    def _layout(
        header: str, connection: str, metrics: str, safety: str, footer: str = ""
    ) -> Layout:
        layout = Layout()
        layout.split_column(
            Layout(Panel(Text(header), title="Runtime"), size=3),
            Layout(name="body"),
            Layout(Panel(Text(footer), title="Controls"), size=3),
        )
        layout["body"].split_row(
            Layout(Panel(Text(connection), title="Connection")),
            Layout(Panel(Text(metrics), title="Metrics")),
            Layout(Panel(Text(safety), title="Safety")),
        )
        return layout


def _handle_hotkey(
    key: str | None,
    stopped: asyncio.Event,
    plc: PlcSimulator,
    safety: SafetyMonitor,
    command: Callable[[str], None],
    command_target: int,
) -> int:
    """Apply one nonblocking terminal command and return the current target."""
    if key == "q":
        stopped.set()
    elif key == "e":
        plc.trigger_estop()
    elif key == "r":
        safety.request_operator_reset()
    elif key in ("+", "-"):
        command_target = max(0, min(2000, command_target + (100 if key == "+" else -100)))
        command(json.dumps({"target_mm_s": command_target}))
    return command_target


def _read_hotkey() -> str | None:
    """Return one available TTY key without blocking on Windows or POSIX."""
    if not sys.stdin.isatty():
        return None
    if os.name == "nt":
        import msvcrt

        return msvcrt.getwch().lower() if msvcrt.kbhit() else None
    ready, _, _ = select.select([sys.stdin], [], [], 0)
    return sys.stdin.read(1).lower() if ready else None


def _print_summary(
    bridge: TelemetryBridge, safety: SafetyMonitor, started_at: float) -> None:
    """Print one concise session summary for interactive and headless sessions."""
    print(
        "summary "
        f"uptime_s={time.monotonic() - started_at:.2f} "
        f"packets={bridge.stats.packets} "
        f"p95_ms={bridge.stats.p95_ms:.2f} "
        f"safety_trips={safety.trip_count}",
        flush=True,
    )


def _configure_logging(level: str) -> None:
    """Configure package logging once per executable invocation."""
    logging.basicConfig(level=getattr(logging, level), format="%(levelname)s %(message)s")


def _positive_float(value: str) -> float:
    """Parse a strictly positive float for argparse."""
    parsed = float(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return parsed


def _nonnegative_float(value: str) -> float:
    """Parse a nonnegative float for argparse."""
    parsed = float(value)
    if parsed < 0:
        raise argparse.ArgumentTypeError("must not be negative")
    return parsed


def _port(value: str) -> int:
    """Parse a valid TCP port number for argparse."""
    parsed = int(value)
    if not 1 <= parsed <= 65535:
        raise argparse.ArgumentTypeError("must be between 1 and 65535")
    return parsed


def main() -> int:
    """Run the command-line entry point."""
    return asyncio.run(async_main(parse_args()))


if __name__ == "__main__":
    raise SystemExit(main())
