# Task 3 report — Deterministic Modbus PLC simulator

## Files changed

- `src/plc_server.py`: Added typed configuration loading and an instance-based
  Modbus TCP PLC simulator with a 50 ms daemon tick, ramped velocity,
  E-stop handling, heartbeat, battery and obstacle simulation, and test hooks.
- `tests/test_telemetry_bridge.py`: Added the required real-client start-up
  and velocity-ramp integration tests with `try`/`finally` cleanup.

## Test-first record

The two required tests were added before the server implementation. Their
initial execution failed during collection with `ModuleNotFoundError: No module
named 'src.plc_server'`, confirming the missing feature. After implementation:

1. `python -m pytest tests/test_telemetry_bridge.py::test_server_starts_and_initializes_registers tests/test_telemetry_bridge.py::test_velocity_ramps_toward_setpoint -v`
   - Result: passed (2 passed).
2. `python -m compileall src tests`
   - Result: completed successfully.
3. `git diff --check`
   - Result: completed successfully with no whitespace errors.

## Remaining concerns

- `pytest` is not on this environment's PATH, so verification uses
  `python -m pytest`.
