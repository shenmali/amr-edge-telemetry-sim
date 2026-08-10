"""Independent soft-real-time safety interlock for the AMR simulator."""

from __future__ import annotations

import asyncio
import json
import logging
import time
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from pyModbusTCP.client import ModbusClient

from src.ros2_compat import NodeAPI, Publisher


LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class SafetyEvent:
    """One recorded obstacle-triggered emergency-stop action."""

    ts: str
    obstacle_cm: int
    reaction_ms: float
    trip_count: int

    def to_json(self) -> str:
        """Serialize this event for the public safety-events topic."""
        return json.dumps(asdict(self), separators=(",", ":"))


class SafetyMonitor:
    """Independently monitor obstacle distance and latch the PLC E-stop."""

    def __init__(self, host: str, port: int, config_path: Path, node: NodeAPI) -> None:
        """Configure an independently owned Modbus client and safety thresholds."""
        payload = json.loads(config_path.read_text(encoding="utf-8"))
        modbus = self._mapping(payload, "modbus")
        poll = self._mapping(payload, "poll")
        safety = self._mapping(payload, "safety")
        registers = payload["registers"]
        if not isinstance(registers, list):
            raise ValueError("registers must be a list")
        registers_by_name = {
            str(item["name"]): item for item in registers if isinstance(item, dict)
        }

        self.node = node
        self._client = ModbusClient(
            host=host,
            port=port,
            unit_id=int(modbus["unit_id"]),
            auto_open=True,
        )
        self._period_s = 1.0 / float(poll["safety_hz"])
        self._trip_below_cm = int(safety["trip_below_cm"])
        self._clear_above_cm = int(safety["clear_above_cm"])
        self._obstacle_address = int(registers_by_name["obstacle_distance_cm"]["address"])
        self._estop_address = int(registers_by_name["emergency_stop_flag"]["address"])
        self._publisher: Publisher = node.create_publisher("/amr/safety_events")

        self.last_reaction_ms: float | None = None
        self.trip_count = 0
        self._latched = False
        self._reset_requested = False
        self._running = False
        self._task: asyncio.Task[None] | None = None

    def start(self) -> asyncio.Task[None]:
        """Start the monitor loop and return its long-running task."""
        if self._task is None or self._task.done():
            self._running = True
            self._task = asyncio.get_running_loop().create_task(self._poll_loop())
        return self._task

    async def stop(self) -> None:
        """Stop the loop and close the independently owned Modbus client."""
        self._running = False
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
        await asyncio.to_thread(self._client.close)
        self.node.shutdown()

    def request_operator_reset(self) -> bool:
        """Request a reset; the loop clears only after a safe-distance check."""
        if not self._latched:
            return False
        self._reset_requested = True
        return True

    async def _poll_loop(self) -> None:
        """Poll at configured monotonic absolute deadlines until stopped."""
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
                try:
                    await self._poll_once()
                except asyncio.CancelledError:
                    raise
                except Exception as error:
                    LOGGER.error("Safety monitor Modbus operation failed: %s", error)
        except asyncio.CancelledError:
            raise

    async def _poll_once(self) -> None:
        """Read safety registers and enforce the latched E-stop state."""
        obstacle = await self._read_register(self._obstacle_address)
        detected_at = time.monotonic() if obstacle < self._trip_below_cm else None
        estop = bool(await self._read_register(self._estop_address))

        if obstacle < self._trip_below_cm:
            self._latched = True
            self._reset_requested = False
            if not estop:
                assert detected_at is not None
                await self._trip(obstacle, detected_at)
            return

        if not self._latched:
            if estop:
                self._latched = True
            return

        if self._reset_requested and obstacle > self._clear_above_cm:
            if estop:
                await self._write_estop(0)
            self._latched = False
            self._reset_requested = False
            return

        if not estop:
            await self._write_estop(1)

    async def _trip(self, obstacle_cm: int, detected_at: float) -> None:
        """Write and record one obstacle-triggered FC06 E-stop action."""
        await self._write_estop(1)
        reaction_ms = (time.monotonic() - detected_at) * 1000
        self.last_reaction_ms = reaction_ms
        self.trip_count += 1
        event = SafetyEvent(
            ts=datetime.now(timezone.utc).isoformat(),
            obstacle_cm=obstacle_cm,
            reaction_ms=reaction_ms,
            trip_count=self.trip_count,
        )
        LOGGER.critical(
            "Safety E-stop tripped: obstacle=%dcm reaction=%.3fms trip=%d",
            obstacle_cm,
            reaction_ms,
            self.trip_count,
        )
        self._publisher(event.to_json())

    async def _read_register(self, address: int) -> int:
        """Read one holding register through the event-loop-safe thread boundary."""
        values = await asyncio.to_thread(self._client.read_holding_registers, address, 1)
        if values is None or len(values) != 1:
            raise ConnectionError(f"FC03 safety read failed at address {address}")
        return int(values[0])

    async def _write_estop(self, value: int) -> None:
        """Write the E-stop holding register through the thread boundary."""
        written = await asyncio.to_thread(
            self._client.write_single_register, self._estop_address, value
        )
        if not written:
            raise ConnectionError("FC06 emergency-stop write failed")

    @staticmethod
    def _mapping(payload: Mapping[str, Any], key: str) -> Mapping[str, Any]:
        """Return one object-valued configuration field with validation."""
        value = payload[key]
        if not isinstance(value, dict):
            raise ValueError(f"{key} must be an object")
        return value
