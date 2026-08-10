# Edge Telemetry Simulator

A deterministic, Windows-first simulator for a local Modbus TCP controller,
asynchronous telemetry, ROS 2 compatibility, and a guarded soft-real-time
safety interlock. Native mode needs no local ROS 2 installation; the Docker
mode uses ROS 2 Humble.

## Capabilities

| Capability | Behavior |
| --- | --- |
| Local controller | A Modbus TCP PLC exposes one contiguous FC03 register block and FC06 commands. |
| Telemetry bridge | Polls at 20 Hz, publishes JSON, reports latency, and recovers from socket loss. |
| Safety monitor | An independent 200 Hz monitor latches E-stop below 50 cm and permits reset only above 80 cm. |
| Runtime selection | The dashboard identifies whether it is running with the native compatibility bus or `rclpy`. |
| Deterministic operation | Scenario and noise behavior accept `--seed`; tests use real loopback Modbus traffic. |

## Architecture

```mermaid
flowchart LR
    PLC["PLC simulator\nModbus TCP: 127.0.0.1:5020"]
    Bridge["Telemetry bridge\n20 Hz FC03 and FC06"]
    Safety["Safety monitor\n200 Hz independent client"]
    Bus["NodeAPI\nasyncio bus or rclpy"]
    Dashboard["Rich dashboard\nand hotkeys"]

    PLC <--> Bridge
    PLC <--> Safety
    Bridge <--> Bus
    Safety --> Bus
    Bus <--> Dashboard
```

## Quickstarts

### Windows Command Prompt

```bat
run_sim.bat --scenario estop-demo
```

### Windows PowerShell

```powershell
powershell -ExecutionPolicy Bypass -File .\run_sim.ps1 --scenario estop-demo
```

Both launchers require the Windows Python launcher (`py -3`) with Python 3.10
or newer. They create `.venv`, install `requirements.txt`, enable UTF-8 output,
and forward all arguments to `main.py`.

### Docker with ROS 2 Humble

```bash
docker compose run --rm --service-ports telemetry-sim --scenario estop-demo --duration 12
```

`--service-ports` publishes the service's configured Modbus port (`5020`) when
using `docker compose run`. The service is interactive and starts the dashboard.
Append `--headless` for machine-readable output.

## Demo

1. Start either launcher with `--scenario estop-demo`.
2. Watch the telemetry and safety panels; the scenario places an obstacle inside the trip distance.
3. Confirm E-stop latches and the actual velocity is zero.
4. Press `r` after clearing the obstacle to request a safe operator reset.
5. Press `q` for a graceful shutdown and review packets, p95 latency, and the safety-trip summary.

Keyboard controls: `q` quit, `e` manual E-stop, `r` reset request, and `+` or
`-` changes the target speed by 100 mm/s.

## Dashboard

![Rich dashboard capture](docs/dashboard.png)

This capture is generated from the same Rich layout used by the application.

## Tests

```bash
python -m pytest -q --timeout=10
python -m compileall .
```

The suite covers PLC initialization, velocity ramping, telemetry schema,
setpoint clamping, dropout recovery, heartbeat degradation, E-stop reaction,
latching, bounded headless shutdown, dashboard runtime status, and nonblocking
node servicing.

## Operational boundaries

- This is a localhost, soft-real-time simulator, not a safety-certified or hard-real-time control system.
- The simulator mirrors an E-stop interlock in software; production deployments require independently validated hardware safety circuits.
- Native mode uses an asyncio compatibility bus; Docker uses the `rclpy` adapter. The asyncio orchestrator services ready ROS callbacks without blocking.
- Modbus TCP is intentionally local and unauthenticated for focused protocol testing, not a production network-security design.
