"""Integration tests and shared helpers for the telemetry simulator."""

import asyncio
import json
import socket
import time
from collections.abc import Callable
from pathlib import Path

from pyModbusTCP.client import ModbusClient

from src.plc_server import PlcSimulator
from src.ros2_compat import CompatNode
from src.ros2_telemetry_node import TelemetryBridge
from src.safety_monitor import SafetyMonitor
import main
from main import Dashboard, async_main, parse_args


def free_port() -> int:
    """Return an available TCP port bound on the loopback interface."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(("127.0.0.1", 0))
        return int(listener.getsockname()[1])


async def wait_for(predicate: Callable[[], bool], timeout_s: float = 2.0) -> None:
    """Wait until a predicate succeeds or raise after the timeout."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.01)
    raise AssertionError("condition was not met before timeout")


def test_register_config_has_six_contiguous_registers() -> None:
    """The supplied register map exposes one contiguous FC03 block."""
    payload = json.loads(Path("config/plc_registers.json").read_text(encoding="utf-8"))
    assert [item["address"] for item in payload["registers"]] == list(range(6))


def test_server_starts_and_initializes_registers() -> None:
    """The PLC exposes its configured initial values through Modbus TCP."""
    plc = PlcSimulator(
        "127.0.0.1", free_port(), Path("config/plc_registers.json"), 42, "calm"
    )
    client = ModbusClient(host="127.0.0.1", port=plc.port, auto_open=True)
    try:
        plc.start()
        assert client.read_holding_registers(0, 6) == [0, 87, 350, 0, 0, 0]
    finally:
        client.close()
        plc.stop()


def test_velocity_ramps_toward_setpoint() -> None:
    """The actual velocity obeys the configured acceleration limit."""
    plc = PlcSimulator(
        "127.0.0.1", free_port(), Path("config/plc_registers.json"), 42, "calm"
    )
    client = ModbusClient(host="127.0.0.1", port=plc.port, auto_open=True)
    try:
        plc.start()
        assert client.write_single_register(
            plc.config.registers_by_name["velocity_setpoint_mm_s"].address, 600
        )
        time.sleep(0.25)
        velocity = client.read_holding_registers(
            plc.config.registers_by_name["velocity_actual_mm_s"].address, 1
        )
        assert velocity is not None
        assert 45 <= velocity[0] <= 105
    finally:
        client.close()
        plc.stop()


async def test_compat_node_delivers_json_payload() -> None:
    """A native node dispatches published JSON strings to its subscriber."""
    node = CompatNode("test")
    received: list[str] = []
    node.create_subscription("/amr/telemetry", received.append)
    node.create_publisher("/amr/telemetry")('{"seq": 1}')
    await asyncio.sleep(0)
    assert received == ['{"seq": 1}']
    node.shutdown()


def test_compat_node_allows_timer_setup_before_spin() -> None:
    """Timer registration does not require an already-running event loop."""
    node = CompatNode("timer-setup")
    node.create_timer(1.0, lambda: None)
    node.shutdown()


async def test_subscriber_shutdown_stops_its_queued_messages() -> None:
    """A subscriber shutdown during delivery prevents a later queued callback."""
    publisher_node = CompatNode("publisher")
    subscriber_node = CompatNode("subscriber")
    received: list[str] = []

    def receive(payload: str) -> None:
        received.append(payload)
        subscriber_node.shutdown()

    subscriber_node.create_subscription("/amr/telemetry", receive)
    publish = publisher_node.create_publisher("/amr/telemetry")
    publish('{"seq": 1}')
    publish('{"seq": 2}')

    await asyncio.sleep(0)
    assert received == ['{"seq": 1}']
    publisher_node.shutdown()


async def started_bridge(seed: int) -> tuple[TelemetryBridge, PlcSimulator]:
    """Start a PLC and its telemetry bridge on an isolated loopback port."""
    plc = PlcSimulator(
        "127.0.0.1", free_port(), Path("config/plc_registers.json"), seed, "calm"
    )
    plc.start()
    bridge = TelemetryBridge(
        "127.0.0.1", plc.port, Path("config/plc_registers.json"), CompatNode("bridge")
    )
    bridge.start()
    return bridge, plc


async def stop_pair(bridge: TelemetryBridge, plc: PlcSimulator) -> None:
    """Release bridge and PLC resources after an integration test."""
    await bridge.stop()
    plc.stop()


async def test_block_read_roundtrip() -> None:
    """The bridge reads the configured FC03 block from a real PLC endpoint."""
    bridge, plc = await started_bridge(seed=7)
    try:
        await wait_for(lambda: bridge.latest is not None)
        assert bridge.latest is not None
        assert bridge.latest.velocity_mm_s >= 0
    finally:
        await stop_pair(bridge, plc)


async def test_telemetry_json_schema_valid() -> None:
    """Published telemetry has the stable public JSON schema and number types."""
    bridge, plc = await started_bridge(seed=7)
    try:
        await wait_for(lambda: bridge.latest_json is not None)
        assert bridge.latest_json is not None
        payload = json.loads(bridge.latest_json)
        assert set(payload) == {
            "seq",
            "ts",
            "velocity_mm_s",
            "battery_pct",
            "obstacle_cm",
            "estop",
            "heartbeat",
            "latency_ms",
            "link",
        }
        assert isinstance(payload["seq"], int)
        assert isinstance(payload["latency_ms"], float)
    finally:
        await stop_pair(bridge, plc)


async def test_write_setpoint_clamps_out_of_range(monkeypatch: object) -> None:
    """An oversized command reaches the bridge FC06 boundary as the maximum."""
    bridge, plc = await started_bridge(seed=7)
    command_node = CompatNode("command-source")
    writes: list[tuple[int, int]] = []

    def capture_write(address: int, value: int) -> bool:
        writes.append((address, value))
        return True

    monkeypatch.setattr(bridge._client, "write_single_register", capture_write)
    try:
        command_node.create_publisher("/amr/cmd_vel")('{"target_mm_s": 9999}')
        await wait_for(lambda: bool(writes))
        assert writes == [(4, 2000)]
    finally:
        command_node.shutdown()
        await stop_pair(bridge, plc)


async def test_bridge_survives_server_dropout() -> None:
    """The bridge reports offline, reconnects, and resumes polling after restart."""
    bridge, plc = await started_bridge(seed=7)
    command_node = CompatNode("dropout-command-source")
    try:
        await wait_for(lambda: bridge.link_state.value == "ONLINE")
        command_node.create_publisher("/amr/cmd_vel")('{"target_mm_s": 777}')
        await wait_for(lambda: plc.read_register("velocity_setpoint_mm_s") == 777)
        packets_before_dropout = bridge.stats.packets
        plc.stop()
        await wait_for(lambda: bridge.link_state.value == "OFFLINE")
        assert bridge._task is not None
        assert not bridge._task.done()

        plc.start()
        await wait_for(lambda: bridge.link_state.value == "ONLINE")
        await wait_for(lambda: bridge.stats.packets > packets_before_dropout)
        assert plc.read_register("velocity_setpoint_mm_s") == 777
        assert bridge._task is not None
        assert not bridge._task.done()
    finally:
        command_node.shutdown()
        await stop_pair(bridge, plc)


async def test_heartbeat_stall_flags_degraded() -> None:
    """A live Modbus link becomes degraded when its heartbeat stops changing."""
    bridge, plc = await started_bridge(seed=7)
    try:
        await wait_for(lambda: bridge.link_state.value == "ONLINE")
        plc.pause_heartbeat_for_test(True)
        await wait_for(lambda: bridge.link_state.value == "DEGRADED", timeout_s=1.5)
        assert bridge.latest is not None
        assert bridge.latest.link == "DEGRADED"
    finally:
        await stop_pair(bridge, plc)


async def started_safety_pair() -> tuple[PlcSimulator, SafetyMonitor, ModbusClient]:
    """Start isolated real PLC, monitor, and inspection-client instances."""
    plc = PlcSimulator(
        "127.0.0.1", free_port(), Path("config/plc_registers.json"), 42, "calm"
    )
    client = ModbusClient(host="127.0.0.1", port=plc.port, auto_open=True)
    plc.start()
    monitor = SafetyMonitor(
        "127.0.0.1", plc.port, Path("config/plc_registers.json"), CompatNode("safety")
    )
    monitor.start()
    return plc, monitor, client


async def stop_safety_pair(
    plc: PlcSimulator, monitor: SafetyMonitor, client: ModbusClient
) -> None:
    """Release all resources owned by a safety-monitor integration test."""
    await monitor.stop()
    client.close()
    plc.stop()


async def test_estop_trips_below_50cm() -> None:
    """A sub-50 cm obstacle causes an FC06 E-stop within the reaction budget."""
    plc, monitor, client = await started_safety_pair()
    try:
        plc.inject_obstacle(30)
        await wait_for(lambda: client.read_holding_registers(3, 1) == [1])
        await wait_for(lambda: monitor.last_reaction_ms is not None)
        assert monitor.last_reaction_ms is not None
        assert monitor.last_reaction_ms < 50
        print(f"safety reaction: {monitor.last_reaction_ms:.3f} ms")
    finally:
        await stop_safety_pair(plc, monitor, client)


async def test_estop_latches_until_reset() -> None:
    """E-stop remains latched after clearance until an operator requests reset."""
    plc, monitor, client = await started_safety_pair()
    try:
        plc.inject_obstacle(30)
        await wait_for(lambda: client.read_holding_registers(3, 1) == [1])
        await asyncio.sleep(0.11)
        plc.inject_obstacle(90)
        await asyncio.sleep(0.03)
        assert client.read_holding_registers(3, 1) == [1]
        assert monitor.request_operator_reset()
        await wait_for(lambda: client.read_holding_registers(3, 1) == [0])
        await asyncio.sleep(0.11)
        assert client.read_holding_registers(3, 1) == [0]
    finally:
        await stop_safety_pair(plc, monitor, client)


async def test_reaction_time_starts_when_obstacle_is_detected(monkeypatch: object) -> None:
    """Reaction timing includes the E-stop read after obstacle detection.

    A controlled delay is unavoidable here because localhost Modbus reads are
    too fast to distinguish whether the timer starts before or after the second
    register read.
    """
    monitor = SafetyMonitor(
        "127.0.0.1", free_port(), Path("config/plc_registers.json"), CompatNode("timing")
    )

    async def delayed_read(address: int) -> int:
        if address == monitor._obstacle_address:
            return 30
        assert address == monitor._estop_address
        await asyncio.sleep(0.02)
        return 0

    async def delayed_write(value: int) -> None:
        assert value == 1
        await asyncio.sleep(0.005)

    monkeypatch.setattr(monitor, "_read_register", delayed_read)
    monkeypatch.setattr(monitor, "_write_estop", delayed_write)
    try:
        await monitor._poll_once()
        assert monitor.last_reaction_ms is not None
        assert monitor.last_reaction_ms >= 20
    finally:
        monitor.node.shutdown()


async def test_headless_run_exits_with_summary(capsys: object) -> None:
    """A bounded headless session emits telemetry and exits successfully."""
    args = parse_args(["--headless", "--duration", "0.2", "--seed", "11"])
    assert await async_main(args) == 0
    assert '"link"' in capsys.readouterr().out


def test_dashboard_header_identifies_the_active_runtime() -> None:
    """The interactive header makes the selected node runtime visible."""
    dashboard = Dashboard(CompatNode("header"), refresh_hz=10, no_color=True)
    try:
        assert "runtime: compat" in dashboard._header(1.2)
    finally:
        dashboard.stop()


async def test_async_session_services_every_node_without_blocking(monkeypatch: object) -> None:
    """The asyncio orchestrator repeatedly services each node's queued work."""
    nodes: list[RecordingNode] = []

    def create_recording_node(name: str) -> "RecordingNode":
        node = RecordingNode(name)
        nodes.append(node)
        return node

    monkeypatch.setattr(main, "create_node", create_recording_node)
    args = parse_args(["--headless", "--duration", "0.08", "--seed", "11"])

    assert await async_main(args) == 0
    assert len(nodes) == 3
    assert all(node.spin_count > 0 for node in nodes)


class RecordingNode:
    """Minimal node that records nonblocking executor service requests."""

    runtime = "rclpy"

    def __init__(self, name: str) -> None:
        self.name = name
        self.spin_count = 0

    def create_publisher(self, topic: str) -> Callable[[str], None]:
        return lambda payload: None

    def create_subscription(self, topic: str, callback: Callable[[str], None]) -> None:
        return None

    def create_timer(self, period_s: float, callback: Callable[[], None]) -> None:
        return None

    def spin_once(self) -> None:
        self.spin_count += 1

    def spin(self) -> None:
        return None

    def shutdown(self) -> None:
        return None


def test_delivery_assets_exist() -> None:
    """Portable launch, container, CI, and portfolio assets are delivered."""
    required = [
        "run_sim.bat",
        "run_sim.ps1",
        "Dockerfile",
        "docker/entrypoint.sh",
        "docker-compose.yml",
        ".github/workflows/ci.yml",
        "README.md",
    ]
    assert all(Path(path).is_file() for path in required)


def test_entrypoint_sources_ros_before_enabling_nounset() -> None:
    """ROS setup can reference optional variables while it is being sourced."""
    lines = Path("docker/entrypoint.sh").read_text(encoding="utf-8").splitlines()
    source_index = lines.index("source /opt/ros/humble/setup.bash")
    nounset_index = lines.index("set -u")

    assert source_index < nounset_index
