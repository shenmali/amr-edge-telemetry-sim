# Task 6 report — resilience tests and completion

## Delivered

- Added `test_write_setpoint_clamps_out_of_range`, which publishes a real
  `9999` command through `CompatNode` and verifies the PLC setpoint is `2000`.
- Added `test_bridge_survives_server_dropout`, which verifies `OFFLINE` after
  a real PLC stop, `ONLINE` after restart, continuing bridge polling, and
  preservation of the existing DataBank setpoint (`777`).
- Added `test_heartbeat_stall_flags_degraded`, which pauses the real PLC
  heartbeat and verifies telemetry reports `DEGRADED`.

No bridge or PLC production changes were required: the pre-existing behavior
satisfied the new integration contracts.

## Verification

- `python -m pytest -q` — 14 passed in 6.28s (under 30 seconds)
- `python -m compileall -q src tests` — exited 0
- `git diff --check` — no whitespace errors
