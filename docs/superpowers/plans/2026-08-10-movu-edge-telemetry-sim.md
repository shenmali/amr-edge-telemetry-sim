# movu-edge-telemetry-sim Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a deterministic Windows-first AMR edge-telemetry simulator with Modbus TCP, dual-mode ROS 2 messaging, safety interlock, dashboard, tests, and delivery assets.

**Architecture:** The PLC owns the Modbus server and 50 ms physics loop. The bridge and safety monitor are independent asyncio Modbus clients that communicate with the dashboard through NodeAPI; native mode supplies an asyncio bus and Docker supplies a guarded rclpy adapter.

**Tech Stack:** Python 3.10+, pyModbusTCP, Rich, pytest, pytest-asyncio, pytest-timeout, Docker ROS 2 Humble, GitHub Actions.

## Global Constraints

- Dependencies are exactly pyModbusTCP>=0.2.1, rich>=13.7, pytest>=8.0, pytest-asyncio>=0.23, pytest-timeout>=2.2.
- Use pathlib, dataclasses, public type hints, Google-style docstrings, and loopback 127.0.0.1:5020 by default.
- Put all synchronous Modbus calls behind asyncio.to_thread and all periodic scheduling on time.monotonic().
- Load addresses, limits, and timing from config/plc_registers.json; do not hard-code register business addresses.
- Seed all scenario and noise RNG behavior; do not share the bridge and safety Modbus clients.
- No unfinished markers, extra dependencies, native Windows ROS 2 requirement, or hard real-time safety claim.

---

## File Structure

- config/plc_registers.json: supplied canonical map.
- src/ros2_compat.py: NodeAPI, native bus, guarded rclpy adapter.
- src/plc_server.py: instance DataBank, Modbus server, deterministic physics/scenario engine.
- src/ros2_telemetry_node.py: FC03 polling, FC06 command writes, latency/link state.
- src/safety_monitor.py: independent 200 Hz latch and safety events.
- main.py: CLI, lifecycle, Rich dashboard, hotkeys, session summary.
- tests/test_telemetry_bridge.py: all required nine tests and fixtures.
- launchers, Docker, CI, README: portable delivery and evidence.

### Task 1: Foundation and configuration

**Files:**
- Create: config/plc_registers.json, src/__init__.py, requirements.txt, pytest.ini, .gitignore, LICENSE
- Create: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: free_port() -> int, test helpers wait_for(predicate: Callable[[], bool], timeout_s: float = 2.0) -> None, and the JSON keys modbus, poll, safety, registers.

- [ ] **Step 1: Write the failing configuration test**

```python
def test_register_config_has_six_contiguous_registers() -> None:
    payload = json.loads(Path("config/plc_registers.json").read_text(encoding="utf-8"))
    assert [item["address"] for item in payload["registers"]] == list(range(6))
```

- [ ] **Step 2: Run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_register_config_has_six_contiguous_registers -v`

Expected: FAIL because the configuration file is absent.

- [ ] **Step 3: Implement the foundation**

Copy section 4's JSON verbatim. Add the five exact requirements, `asyncio_mode = auto` and `timeout = 10` in pytest.ini, a package marker, standard MIT license for 2026 M. Ali ŞEN, and ignore venv caches plus .superpowers.

Add this reusable test utility alongside `free_port`:

```python
async def wait_for(predicate: Callable[[], bool], timeout_s: float = 2.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return
        await asyncio.sleep(0.01)
    raise AssertionError("condition was not met before timeout")
```

- [ ] **Step 4: Re-run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_register_config_has_six_contiguous_registers -v`

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add config src requirements.txt pytest.ini .gitignore LICENSE tests
git commit -m "chore: add simulator foundation and register map"
```

### Task 2: NodeAPI and native message bus

**Files:**
- Create: src/ros2_compat.py
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: ROS2_AVAILABLE: bool, NodeAPI, CompatNode, create_node(name: str) -> NodeAPI.
- NodeAPI methods: create_publisher(topic: str), create_subscription(topic: str, callback), create_timer(period_s: float, callback), spin(), shutdown().

- [ ] **Step 1: Write the failing message-delivery test**

```python
async def test_compat_node_delivers_json_payload() -> None:
    node = CompatNode("test")
    received: list[str] = []
    node.create_subscription("/amr/telemetry", received.append)
    node.create_publisher("/amr/telemetry")('{"seq": 1}')
    await asyncio.sleep(0)
    assert received == ['{"seq": 1}']
```

- [ ] **Step 2: Run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_compat_node_delivers_json_payload -v`

Expected: FAIL because CompatNode is absent.

- [ ] **Step 3: Implement NodeAPI**

Guard rclpy and String imports. Implement native topics as a registry of one asyncio.Queue per subscriber, each with a cancellation-safe dispatch task. Implement the rclpy adapter using String.data JSON payloads. shutdown cancels tasks and releases rclpy when it owns initialization.

- [ ] **Step 4: Re-run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_compat_node_delivers_json_payload -v`

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/ros2_compat.py tests/test_telemetry_bridge.py
git commit -m "feat: add native and ROS 2 node compatibility"
```

### Task 3: PLC simulator

**Files:**
- Create: src/plc_server.py
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: RegisterDefinition, SimulatorConfig, load_simulator_config(path: Path) -> SimulatorConfig, PlcSimulator.
- PlcSimulator(host: str, port: int, config_path: Path, seed: int, scenario: str) has start(), stop(), trigger_estop(), reset_estop() -> bool, inject_obstacle(distance_cm: int), read_register(name: str) -> int, pause_heartbeat_for_test(paused: bool).

- [ ] **Step 1: Write failing initialization and ramp tests**

```python
def test_server_starts_and_initializes_registers() -> None:
    port = free_port()
    plc = PlcSimulator("127.0.0.1", port, Path("config/plc_registers.json"), 42, "calm")
    plc.start()
    client = ModbusClient(host="127.0.0.1", port=port, auto_open=True)
    assert client.read_holding_registers(0, 6) == [0, 87, 350, 0, 0, 0]
    plc.stop()

def test_velocity_ramps_toward_setpoint() -> None:
    port = free_port()
    plc = PlcSimulator("127.0.0.1", port, Path("config/plc_registers.json"), 42, "calm")
    plc.start()
    client = ModbusClient(host="127.0.0.1", port=port, auto_open=True)
    assert client.write_single_register(4, 1000)
    time.sleep(0.25)
    assert 45 <= client.read_holding_registers(0, 1)[0] <= 105
    plc.stop()
```

- [ ] **Step 2: Run the tests**

Run: `pytest tests/test_telemetry_bridge.py::test_server_starts_and_initializes_registers tests/test_telemetry_bridge.py::test_velocity_ramps_toward_setpoint -v`

Expected: FAIL because PlcSimulator is absent.

- [ ] **Step 3: Implement the server**

Use instance DataBank and ModbusServer(no_block=True). Initialize registers through DataBank only. Run a 50 ms daemon thread with seeded CLEAR, APPROACHING, BLOCKED, RETREAT durations, 300 mm/s² velocity limit, battery and obstacle noise, wrapping heartbeat, bounds clamping, and estop-demo event in ten seconds. While E-stop is 1, force velocity to zero and ignore setpoint.

- [ ] **Step 4: Re-run PLC tests**

Run: same command as Step 2.

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/plc_server.py tests/test_telemetry_bridge.py
git commit -m "feat: add deterministic Modbus PLC simulator"
```

### Task 4: Telemetry bridge

**Files:**
- Create: src/ros2_telemetry_node.py
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: LinkState, TelemetryRecord, BridgeStats, TelemetryBridge.
- TelemetryBridge has start() -> asyncio.Task[None], stop(), handle_command(payload: str), latest: TelemetryRecord | None, latest_json: str | None, link_state: LinkState.

- [ ] **Step 1: Write failing block-read and schema tests**

```python
async def test_block_read_roundtrip() -> None:
    bridge, plc = await started_bridge(seed=7)
    await wait_for(lambda: bridge.latest is not None)
    assert bridge.latest is not None and bridge.latest.velocity_mm_s >= 0
    await stop_pair(bridge, plc)

async def test_telemetry_json_schema_valid() -> None:
    bridge, plc = await started_bridge(seed=7)
    await wait_for(lambda: bridge.latest_json is not None)
    payload = json.loads(bridge.latest_json)
    assert set(payload) == {"seq", "ts", "velocity_mm_s", "battery_pct", "obstacle_cm", "estop", "heartbeat", "latency_ms", "link"}
    assert isinstance(payload["seq"], int) and isinstance(payload["latency_ms"], float)
    await stop_pair(bridge, plc)
```

- [ ] **Step 2: Run the tests**

Run: `pytest tests/test_telemetry_bridge.py::test_block_read_roundtrip tests/test_telemetry_bridge.py::test_telemetry_json_schema_valid -v`

Expected: FAIL because TelemetryBridge is absent.

- [ ] **Step 3: Implement bridge behavior**

At monotonic absolute 50 ms deadlines, issue one FC03 registers 0–5 read through asyncio.to_thread. Build and publish exactly the specified JSON. Subscribe to /amr/cmd_vel, parse target_mm_s, clamp from JSON metadata, and FC06 write it through asyncio.to_thread. Calculate p50/p95 over 200 timings. Implement CONNECTING, ONLINE, DEGRADED, OFFLINE with warning logs, 500 ms stale heartbeat detection, and seeded jittered 0.5–8 s exponential retries.

- [ ] **Step 4: Re-run bridge tests**

Run: same command as Step 2.

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/ros2_telemetry_node.py tests/test_telemetry_bridge.py
git commit -m "feat: add asynchronous Modbus telemetry bridge"
```

### Task 5: Independent safety monitor

**Files:**
- Create: src/safety_monitor.py
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: SafetyEvent, SafetyMonitor, start() -> asyncio.Task[None], stop(), request_operator_reset() -> bool, last_reaction_ms: float | None.

- [ ] **Step 1: Write failing safety tests**

```python
async def test_estop_trips_below_50cm() -> None:
    plc, monitor, client = await started_safety_pair()
    plc.inject_obstacle(30)
    await wait_for(lambda: client.read_holding_registers(3, 1) == [1])
    assert monitor.last_reaction_ms is not None and monitor.last_reaction_ms < 50
    print(monitor.last_reaction_ms)
    await stop_safety_pair(plc, monitor)

async def test_estop_latches_until_reset() -> None:
    plc, monitor, client = await started_safety_pair()
    plc.inject_obstacle(30)
    await wait_for(lambda: client.read_holding_registers(3, 1) == [1])
    plc.inject_obstacle(90)
    assert monitor.request_operator_reset()
    await wait_for(lambda: client.read_holding_registers(3, 1) == [0])
    await stop_safety_pair(plc, monitor)
```

- [ ] **Step 2: Run the tests**

Run: `pytest tests/test_telemetry_bridge.py::test_estop_trips_below_50cm tests/test_telemetry_bridge.py::test_estop_latches_until_reset -v`

Expected: FAIL because SafetyMonitor is absent.

- [ ] **Step 3: Implement monitor behavior**

Use a dedicated ModbusClient. At 5 ms monotonic absolute deadlines, read configured obstacle and E-stop registers with asyncio.to_thread. When obstacle is below trip threshold and E-stop is clear, measure detection-to-FC06 acknowledgement time, log CRITICAL, and publish /amr/safety_events JSON. Clear only after explicit request and obstacle above the configured clear threshold.

- [ ] **Step 4: Re-run safety tests**

Run: same command as Step 2.

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add src/safety_monitor.py tests/test_telemetry_bridge.py
git commit -m "feat: add independent safety interlock"
```

### Task 6: Resilience and remaining required tests

**Files:**
- Modify: src/plc_server.py, src/ros2_telemetry_node.py, tests/test_telemetry_bridge.py

**Interfaces:**
- Consumes: PlcSimulator lifecycle and bridge link_state.
- Produces: verified setpoint clamp, OFFLINE recovery, and DEGRADED heartbeat behavior.

- [ ] **Step 1: Write the remaining named tests**

```python
async def test_write_setpoint_clamps_out_of_range() -> None:
    bridge, plc = await started_bridge(seed=9)
    bridge.node.create_publisher("/amr/cmd_vel")('{"target_mm_s": 9999}')
    await wait_for(lambda: plc.read_register("velocity_setpoint_mm_s") == 2000)
    await stop_pair(bridge, plc)

async def test_bridge_survives_server_dropout() -> None:
    bridge, plc = await started_bridge(seed=9)
    plc.stop()
    await wait_for(lambda: bridge.link_state is LinkState.OFFLINE, timeout_s=3.0)
    plc.start()
    await wait_for(lambda: bridge.link_state is LinkState.ONLINE, timeout_s=5.0)
    await stop_pair(bridge, plc)

async def test_heartbeat_stall_flags_degraded() -> None:
    bridge, plc = await started_bridge(seed=9)
    plc.pause_heartbeat_for_test(True)
    await wait_for(lambda: bridge.link_state is LinkState.DEGRADED, timeout_s=2.0)
    await stop_pair(bridge, plc)
```

- [ ] **Step 2: Run the tests**

Run: `pytest tests/test_telemetry_bridge.py::test_write_setpoint_clamps_out_of_range tests/test_telemetry_bridge.py::test_bridge_survives_server_dropout tests/test_telemetry_bridge.py::test_heartbeat_stall_flags_degraded -v`

Expected: FAIL until recovery edges are completed.

- [ ] **Step 3: Complete resilience edges**

Preserve DataBank values across listener restarts. Increment reconnect count; close/reopen clients in worker threads after socket failures; transition ONLINE only after a successful full block. When paused heartbeat exceeds 500 ms, report DEGRADED while continuing reads.

- [ ] **Step 4: Run all nine required tests**

Run: `pytest -q --timeout=10`

Expected: PASS in under 30 seconds.

- [ ] **Step 5: Commit**

```bash
git add src/plc_server.py src/ros2_telemetry_node.py tests/test_telemetry_bridge.py
git commit -m "test: cover bridge resilience and safety behavior"
```

### Task 7: Orchestrator, dashboard, and headless mode

**Files:**
- Create: main.py
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: parse_args(argv: Sequence[str] | None) -> argparse.Namespace and async_main(args: argparse.Namespace) -> int.

- [ ] **Step 1: Write the failing headless test**

```python
async def test_headless_run_exits_with_summary(capsys: pytest.CaptureFixture[str]) -> None:
    args = parse_args(["--headless", "--duration", "0.2", "--seed", "11"])
    assert await async_main(args) == 0
    assert '"link"' in capsys.readouterr().out
```

- [ ] **Step 2: Run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_headless_run_exits_with_summary -v`

Expected: FAIL because main.py is absent.

- [ ] **Step 3: Implement runtime UI and lifecycle**

Implement all mandated argparse flags. Start PLC, bridge, safety, dashboard and stop in reverse order under duration, q, or explicit KeyboardInterrupt. Build Rich Layout panels and cap refresh at 10 Hz. Implement TTY-only nonblocking msvcrt hotkeys on Windows and select fallback on POSIX: q quits, e trips, r requests reset, + and - publish 100 mm/s setpoint changes. Headless emits one telemetry JSON line per second and every termination prints packets, p95, and safety trip summary before returning zero.

- [ ] **Step 4: Re-run test and compilation**

Run: `pytest tests/test_telemetry_bridge.py::test_headless_run_exits_with_summary -v; python -m compileall .`

Expected: PASS.

- [ ] **Step 5: Commit**

```bash
git add main.py tests/test_telemetry_bridge.py
git commit -m "feat: add dashboard orchestration and hotkeys"
```

### Task 8: Native launchers, Docker, CI, README, and final verification

**Files:**
- Create: run_sim.bat, run_sim.ps1, Dockerfile, docker/entrypoint.sh, docker-compose.yml, .github/workflows/ci.yml, README.md, docs/dashboard.png
- Modify: tests/test_telemetry_bridge.py

**Interfaces:**
- Produces: one-click Windows launch, Docker ROS 2 launch, platform matrix CI, and complete English portfolio documentation.

- [ ] **Step 1: Write delivery-file test**

```python
def test_delivery_assets_exist() -> None:
    required = ["run_sim.bat", "run_sim.ps1", "Dockerfile", "docker/entrypoint.sh", "docker-compose.yml", ".github/workflows/ci.yml", "README.md"]
    assert all(Path(path).is_file() for path in required)
```

- [ ] **Step 2: Run the test**

Run: `pytest tests/test_telemetry_bridge.py::test_delivery_assets_exist -v`

Expected: FAIL because delivery assets are absent.

- [ ] **Step 3: Implement delivery**

Launchers validate Python 3.10+, create venv, quietly install requirements, set PYTHONUTF8=1, and forward parameters; PowerShell documents process execution-policy bypass. Docker uses ros:humble-ros-base-jammy, pip, sourced ROS entrypoint, and register-5 health check. Compose is interactive and can map 5020. CI matrix is windows-latest and ubuntu-latest crossed with 3.10 and 3.12. README follows the supplied exact section order, includes honest safety disclosure, Mermaid diagrams, screenshot reference, required candidate facts, and muhalishen@gmail.com.

- [ ] **Step 4: Run final checks**

Run: `pytest -q --timeout=10; python -m compileall .; rg -n "TODO|FIXME|pass  #|[.][.][.]" --glob "!docs/superpowers/**"`

Expected: tests and compilation PASS; ripgrep has no output.

- [ ] **Step 5: Verify interactive and container acceptance**

Run: `run_sim.bat --headless --duration 2 --seed 42` and `docker compose run --rm telemetry-sim --scenario estop-demo --duration 12`.

Expected: native run exits zero with summary; Docker dashboard identifies rclpy and shows estop-demo reaction within ten seconds. Capture an actual dashboard screenshot in docs/dashboard.png.

- [ ] **Step 6: Commit**

```bash
git add run_sim.bat run_sim.ps1 Dockerfile docker docker-compose.yml .github README.md docs tests
git commit -m "docs: add launchers container CI and portfolio documentation"
```

## Plan Self-Review

- **Spec coverage:** Tasks 1–3 implement configuration, deterministic PLC simulation, and dual-mode messaging. Tasks 4–6 implement and test bridge, safety, clamp, recovery, and heartbeat requirements. Task 7 covers UI, hotkeys, CLI, and shutdown. Task 8 delivers Windows, Docker, CI, README, screenshot, and final acceptance verification.
- **Placeholder scan:** The plan contains concrete paths, interfaces, tests, commands, expected outcomes, implementation rules, and commits for every task.
- **Type consistency:** PlcSimulator, NodeAPI, TelemetryBridge, SafetyMonitor, LinkState, and helper APIs are introduced before consumers use them.
