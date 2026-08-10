"""Asynchronous Modbus-to-ROS telemetry bridge for the AMR simulator."""

from __future__ import annotations

import asyncio
import json
import logging
import random
import statistics
import time
from collections import deque
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
from typing import Any

from pyModbusTCP.client import ModbusClient

from src.ros2_compat import NodeAPI, Publisher


LOGGER = logging.getLogger(__name__)


class LinkState(str, Enum):
    """Connection-health states exposed by the telemetry bridge."""

    CONNECTING = "CONNECTING"
    ONLINE = "ONLINE"
    DEGRADED = "DEGRADED"
    OFFLINE = "OFFLINE"


@dataclass(frozen=True, slots=True)
class TelemetryRecord:
    """One normalized telemetry sample published by the bridge."""

    seq: int
    ts: str
    velocity_mm_s: int
    battery_pct: int
    obstacle_cm: int
    estop: bool
    heartbeat: int
    latency_ms: float
    link: str

    def to_json(self) -> str:
        """Serialize this record using the public telemetry JSON schema."""
        return json.dumps(asdict(self), separators=(",", ":"))


@dataclass(slots=True)
class BridgeStats:
    """Rolling operational measurements gathered by a bridge instance."""

    packets: int = 0
    reconnects: int = 0
    p50_ms: float = 0.0
    p95_ms: float = 0.0

    @property
    def p50_latency_ms(self) -> float:
        """Return the p50 latency with an explicit unit-bearing alias."""
        return self.p50_ms

    @property
    def p95_latency_ms(self) -> float:
        """Return the p95 latency with an explicit unit-bearing alias."""
        return self.p95_ms


class TelemetryBridge:
    """Poll a PLC over Modbus and publish normalized telemetry JSON.

    Args:
        host: PLC listener host.
        port: PLC listener port.
        config_path: Canonical register-map JSON path.
        node: Bus implementation used for commands and telemetry.
        reconnect_seed: Deterministic seed for retry jitter.
    """

    _HEARTBEAT_STALE_S = 0.5
    _INITIAL_RECONNECT_S = 0.5
    _MAX_RECONNECT_S = 8.0

    def __init__(
        self,
        host: str,
        port: int,
        config_path: Path,
        node: NodeAPI,
        *,
        reconnect_seed: int = 0,
    ) -> None:
        """Configure one bridge with its own Modbus TCP client."""
        payload = json.loads(config_path.read_text(encoding="utf-8"))
        modbus = self._mapping(payload, "modbus")
        poll = self._mapping(payload, "poll")
        block_read = self._mapping(modbus, "block_read")
        registers = payload["registers"]
        if not isinstance(registers, list):
            raise ValueError("registers must be a list")

        self.node = node
        self._client = ModbusClient(
            host=host,
            port=port,
            unit_id=int(modbus["unit_id"]),
            auto_open=True,
        )
        self._period_s = 1.0 / float(poll["bridge_hz"])
        self._block_start = int(block_read["start"])
        self._block_count = int(block_read["count"])
        self._registers_by_name = {
            str(item["name"]): item for item in registers if isinstance(item, dict)
        }
        self._register_offsets = {
            str(item["name"]): int(item["address"]) - self._block_start
            for item in registers
            if isinstance(item, dict)
        }
        self._setpoint = self._registers_by_name["velocity_setpoint_mm_s"]
        self._publisher: Publisher = node.create_publisher("/amr/telemetry")
        node.create_subscription("/amr/cmd_vel", self.handle_command)

        self.latest: TelemetryRecord | None = None
        self.latest_json: str | None = None
        self.link_state = LinkState.CONNECTING
        self.stats = BridgeStats()
        self._latencies_ms: deque[float] = deque(maxlen=200)
        self._sequence = 0
        self._last_heartbeat: int | None = None
        self._last_heartbeat_change_at: float | None = None
        self._task: asyncio.Task[None] | None = None
        self._command_tasks: set[asyncio.Task[None]] = set()
        self._modbus_lock = asyncio.Lock()
        self._running = False
        self._next_reconnect_at = 0.0
        self._reconnect_backoff_s = self._INITIAL_RECONNECT_S
        self._rng = random.Random(reconnect_seed)

    def start(self) -> asyncio.Task[None]:
        """Start polling and return the long-running bridge task."""
        if self._task is None or self._task.done():
            self._running = True
            self._task = asyncio.get_running_loop().create_task(self._poll_loop())
        return self._task

    async def stop(self) -> None:
        """Cancel polling, finish command cleanup, and close owned resources."""
        self._running = False
        tasks = [task for task in (self._task, *self._command_tasks) if task is not None]
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        self._command_tasks.clear()
        await asyncio.to_thread(self._client.close)
        self.node.shutdown()

    def handle_command(self, payload: str) -> None:
        """Validate a velocity command and schedule its FC06 setpoint write."""
        try:
            command = json.loads(payload)
            if not isinstance(command, dict):
                raise ValueError("command must be a JSON object")
            target = command["target_mm_s"]
            if isinstance(target, bool) or not isinstance(target, (int, float)):
                raise ValueError("target_mm_s must be a number")
            minimum = int(self._setpoint["min"])
            maximum = int(self._setpoint["max"])
            setpoint = max(minimum, min(maximum, int(round(target))))
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
            LOGGER.warning("Ignoring invalid velocity command: %s", error)
            return

        task = asyncio.get_running_loop().create_task(self._write_setpoint(setpoint))
        self._command_tasks.add(task)
        task.add_done_callback(self._command_tasks.discard)

    async def _poll_loop(self) -> None:
        """Run FC03 cycles at absolute monotonic deadlines until stopped."""
        next_deadline = time.monotonic()
        try:
            while self._running:
                now = time.monotonic()
                if now < next_deadline:
                    await asyncio.sleep(next_deadline - now)
                cycle_started_at = time.monotonic()
                next_deadline += self._period_s
                while next_deadline <= cycle_started_at:
                    next_deadline += self._period_s

                if cycle_started_at < self._next_reconnect_at:
                    continue
                try:
                    await self._poll_once(cycle_started_at)
                except asyncio.CancelledError:
                    raise
                except Exception as error:
                    await self._handle_modbus_failure(error)
        except asyncio.CancelledError:
            raise

    async def _poll_once(self, cycle_started_at: float) -> None:
        """Read one configured FC03 block and publish its telemetry record."""
        started_at = time.monotonic()
        async with self._modbus_lock:
            values = await asyncio.to_thread(
                self._client.read_holding_registers, self._block_start, self._block_count
            )
        latency_ms = float((time.monotonic() - started_at) * 1000)
        if values is None or len(values) != self._block_count:
            raise ConnectionError("configured FC03 block read failed")

        velocity = self._register_value(values, "velocity_actual_mm_s")
        battery = self._register_value(values, "battery_pct")
        obstacle = self._register_value(values, "obstacle_distance_cm")
        estop = bool(self._register_value(values, "emergency_stop_flag"))
        heartbeat = self._register_value(values, "heartbeat")
        self._update_link_state(heartbeat, cycle_started_at)
        self._record_latency(latency_ms)
        self._sequence += 1
        record = TelemetryRecord(
            seq=self._sequence,
            ts=datetime.now(timezone.utc).isoformat(),
            velocity_mm_s=velocity,
            battery_pct=battery,
            obstacle_cm=obstacle,
            estop=estop,
            heartbeat=heartbeat,
            latency_ms=latency_ms,
            link=self.link_state.value,
        )
        self.latest = record
        self.latest_json = record.to_json()
        self.stats.packets += 1
        self._publisher(self.latest_json)
        self._reconnect_backoff_s = self._INITIAL_RECONNECT_S
        self._next_reconnect_at = 0.0

    async def _write_setpoint(self, setpoint: int) -> None:
        """Write one clamped velocity setpoint without blocking the event loop."""
        try:
            async with self._modbus_lock:
                written = await asyncio.to_thread(
                    self._client.write_single_register,
                    int(self._setpoint["address"]),
                    setpoint,
                )
            if not written:
                raise ConnectionError("FC06 velocity setpoint write failed")
        except asyncio.CancelledError:
            raise
        except Exception as error:
            await self._handle_modbus_failure(error)

    async def _handle_modbus_failure(self, error: Exception) -> None:
        """Mark the link offline and schedule the next jittered reconnect attempt."""
        self._set_link_state(LinkState.OFFLINE)
        self.stats.reconnects += 1
        try:
            async with self._modbus_lock:
                await asyncio.to_thread(self._client.close)
        except asyncio.CancelledError:
            raise
        except Exception as close_error:
            LOGGER.warning("Closing failed Modbus client failed: %s", close_error)
        delay_s = min(
            self._MAX_RECONNECT_S,
            max(
                self._INITIAL_RECONNECT_S,
                self._reconnect_backoff_s * self._rng.uniform(0.8, 1.2),
            ),
        )
        self._next_reconnect_at = time.monotonic() + delay_s
        self._reconnect_backoff_s = min(
            self._MAX_RECONNECT_S, self._reconnect_backoff_s * 2
        )
        LOGGER.warning("Modbus operation failed; reconnecting in %.2fs: %s", delay_s, error)

    def _update_link_state(self, heartbeat: int, now: float) -> None:
        """Derive ONLINE or DEGRADED from the configured heartbeat field."""
        if heartbeat != self._last_heartbeat:
            self._last_heartbeat = heartbeat
            self._last_heartbeat_change_at = now
            self._set_link_state(LinkState.ONLINE)
            return
        if (
            self._last_heartbeat_change_at is not None
            and now - self._last_heartbeat_change_at > self._HEARTBEAT_STALE_S
        ):
            self._set_link_state(LinkState.DEGRADED)
        else:
            self._set_link_state(LinkState.ONLINE)

    def _record_latency(self, latency_ms: float) -> None:
        """Store one latency and update the bounded p50/p95 statistics."""
        self._latencies_ms.append(latency_ms)
        ordered = sorted(self._latencies_ms)
        self.stats.p50_ms = float(statistics.median(ordered))
        index_95 = max(0, (95 * len(ordered) + 99) // 100 - 1)
        self.stats.p95_ms = float(ordered[index_95])

    def _register_value(self, values: list[int], name: str) -> int:
        """Read a named configured register value from the FC03 block response."""
        try:
            return int(values[self._register_offsets[name]])
        except (KeyError, IndexError) as error:
            raise ValueError(f"FC03 response does not contain {name}") from error

    def _set_link_state(self, state: LinkState) -> None:
        """Record and report connection state transitions once."""
        if self.link_state is state:
            return
        self.link_state = state
        LOGGER.warning("Telemetry bridge link state changed to %s", state.value)

    @staticmethod
    def _mapping(payload: Mapping[str, Any], key: str) -> Mapping[str, Any]:
        """Return one object-valued configuration field with validation."""
        value = payload[key]
        if not isinstance(value, dict):
            raise ValueError(f"{key} must be an object")
        return value
