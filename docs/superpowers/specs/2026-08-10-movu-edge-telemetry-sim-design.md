# movu-edge-telemetry-sim Design

## Status

Approved design awaiting user review before implementation planning.

## Goal

Deliver a portfolio-grade, immediately runnable AMR edge-telemetry simulator.
On a clean Windows 11 system with Python 3.10 or newer, a user can launch the
native simulation with `run_sim.bat` and see a live terminal dashboard without
installing ROS 2 or Docker. The repository also supports an honest ROS 2 Humble
runtime in Docker.

The implementation follows the supplied master build prompt. Where that prompt
is prescriptive, it is the source of truth for file contents, dependencies,
register map, CLI flags, and acceptance criteria.

## Scope and Constraints

- Build the complete repository, including native launchers, Docker delivery,
  GitHub Actions CI, documentation, and nine named tests.
- Use Python 3.10+ and only the five required Mode A dependencies.
- Bind the simulated PLC exclusively to `127.0.0.1`; default to port 5020.
- Keep Modbus calls off the asyncio event loop with `asyncio.to_thread`.
- Use deterministic seeded simulation behavior when `--seed` is supplied.
- Keep all register addresses and limits data-driven from
  `config/plc_registers.json`.
- Write the README in English. Its candidate contact block uses
  `muhalishen@gmail.com`.

## Architecture

The system is a single Python process in native mode. It consists of clearly
bounded components that communicate through Modbus TCP or a `NodeAPI` message
interface:

```mermaid
flowchart LR
    PLC["PlcSimulator\nModbus TCP slave · 127.0.0.1:5020"]
    Bridge["TelemetryBridge\n20 Hz FC03 / FC06"]
    Safety["SafetyMonitor\nIndependent 200 Hz Modbus client"]
    Bus["NodeAPI\nCompat asyncio bus / rclpy adapter"]
    UI["Rich dashboard\nand hotkey controller"]

    PLC <-->|"FC03 block read\nFC06 setpoint"| Bridge
    PLC <-->|"FC03 safety read\nFC06 E-stop"| Safety
    Bridge <--> Bus
    Safety -->|"safety event"| Bus
    Bus --> UI
    UI -->|"/amr/cmd_vel"| Bus
```

### PlcSimulator

`PlcSimulator` owns an instance-based pyModbusTCP `DataBank` and `ModbusServer`.
It loads the supplied register map and starts a daemon simulation thread that
ticks every 50 ms. The thread models velocity ramping, battery drain, obstacle
scenarios, heartbeat increments, deterministic noise, and bounds clamping.

The PLC owns the final E-stop behavior: when the E-stop register is latched,
actual velocity is forced to zero and velocity setpoint changes are ignored.
The public API is `start`, `stop`, `trigger_estop`, `reset_estop`, and
`inject_obstacle`.

### NodeAPI and runtime modes

`src/ros2_compat.py` provides one business-logic interface in two runtime
modes. Its guarded `rclpy` import reports whether ROS 2 is available. Native
Windows mode uses an in-process asyncio topic registry with one queue per
subscriber. Docker's ROS 2 Humble image uses a thin adapter over an rclpy node
and `std_msgs/String` JSON messages.

Neither telemetry nor safety business logic imports rclpy directly. The
dashboard reports the active runtime as either the compatibility bus or rclpy.

### TelemetryBridge

The bridge maintains one independent Modbus client and polls registers 0–5 at
20 Hz with monotonic absolute-deadline scheduling. Each cycle executes one FC03
block read in a worker thread, measures latency, updates a rolling 200-cycle
p50/p95 window, and publishes the required JSON record to `/amr/telemetry`.

It subscribes to `/amr/cmd_vel`, clamps `target_mm_s` to the configured range,
and writes the setpoint through FC06 in a worker thread. It owns the connection
state machine: `CONNECTING`, `ONLINE`, `DEGRADED`, and `OFFLINE`. Read failure
causes OFFLINE state and retry with jittered exponential backoff from 0.5 to 8
seconds. A heartbeat unchanged for more than 500 ms produces DEGRADED state.
Polling never propagates operational errors out of its loop.

### SafetyMonitor

The monitor has its own Modbus client, separate from the bridge, and runs a
5 ms (200 Hz) periodic loop. On `obstacle_distance_cm < 50` with an unlatched
E-stop, it writes the E-stop register over FC06, measures detection-to-acknowledgement
reaction time with a monotonic clock, logs a CRITICAL event, and publishes an
event on `/amr/safety_events`.

The E-stop remains latched until both obstacle distance exceeds 80 cm and an
operator explicitly resets it. This hysteresis prevents unsafe flapping. The
README makes clear that this is a soft-real-time localhost demonstration; the
simulated PLC mirrors the hard interlock expected in production rather than
replacing it.

### Orchestration and user interface

`main.py` starts the PLC, bridge, safety monitor, and dashboard in that order.
It stops them in reverse order for Ctrl+C, `q`, duration expiry, and other
normal termination. It explicitly handles Windows `KeyboardInterrupt`, closes
sockets and threads, emits a session summary, and returns exit code zero.

The Rich Live dashboard refreshes at no more than 10 Hz. It displays runtime,
connection health, heartbeat age, metrics, safety state, poll performance, and
packet statistics. Hotkeys publish setpoint commands or request manual E-stop
and reset without blocking the event loop. Headless mode emits one JSON line per
second.

## Data Flow

1. The PLC simulation updates holding registers at 50 ms intervals.
2. The bridge executes one asynchronous FC03 block read every 50 ms and
   publishes JSON telemetry.
3. The compatibility bus or rclpy adapter delivers telemetry, commands, and
   safety events.
4. The safety monitor independently reads safety-relevant registers every 5 ms.
5. A sub-50 cm obstacle triggers an FC06 E-stop write, latency measurement, and
   event publication.
6. The PLC latches E-stop behavior and forces actual velocity to zero.
7. An operator can reset only when obstacle distance is above 80 cm.

## Errors, Logging, and Shutdown

All configuration and telemetry records use dataclasses and full public type
hints. Standard logging is routed through RichHandler; dashboard rendering and
headless JSON output are the only permitted direct-output paths. Expected
connection and validation failures are classified, logged, and contained.
Unexpected failures are logged and converted to a safe ongoing state rather
than terminating background loops.

## Testing and Delivery

Pytest runs against real loopback Modbus traffic. Each test uses a dynamically
allocated free port and a deterministic seed. The required nine tests verify
initialization, block reads, clamping, ramp behavior, E-stop reaction and
latching, bridge recovery after a dropout, heartbeat degradation, and telemetry
schema types. The suite must complete in under 30 seconds.

Windows batch and PowerShell launchers create a virtual environment, validate
Python 3.10+, install required dependencies, set UTF-8 output, and start the
app. Docker uses ROS 2 Humble with an entrypoint that sources ROS before
launching the application. GitHub Actions tests Windows and Ubuntu with Python
3.10 and 3.12.

## File Boundaries

- `src/ros2_compat.py`: NodeAPI, asyncio compatibility bus, guarded ROS 2
  adapter.
- `src/plc_server.py`: Modbus server, register-map loading, simulation physics,
  obstacle scenario engine.
- `src/ros2_telemetry_node.py`: polling, telemetry JSON, command processing,
  latency metrics, connection state.
- `src/safety_monitor.py`: independent safety polling, latching, reaction-time
  measurement, event publication.
- `main.py`: CLI, lifecycle orchestration, dashboard, hotkeys, summary.
- `tests/test_telemetry_bridge.py`: the nine required integration-oriented
  tests.

## Non-goals

- Native Windows ROS 2 installation.
- Custom ROS 2 message packages.
- Hardware safety certification or hard real-time guarantees.
- External telemetry sinks or industrial protocol implementations beyond the
  documented roadmap.

## Acceptance Mapping

The implementation plan must verify the supplied acceptance criteria: native
Windows launch behavior, E-stop demonstration and hotkeys, green test suite,
graceful shutdown, Docker ROS 2 mode, compile and placeholder scans, and README
evidence links.
