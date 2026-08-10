"""Deterministic Modbus TCP PLC simulator for the AMR telemetry demo."""

from __future__ import annotations

import json
import random
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from pyModbusTCP.server import DataBank, ModbusServer


@dataclass(frozen=True, slots=True)
class RegisterDefinition:
    """A holding-register definition read from the supplied register map."""

    address: int
    name: str
    unit: str
    access: str
    minimum: int
    maximum: int
    initial: int
    description: str


@dataclass(frozen=True, slots=True)
class SimulatorConfig:
    """The configuration required by a single PLC simulator instance."""

    server_tick_ms: int
    safety_trip_below_cm: int
    safety_clear_above_cm: int
    registers: tuple[RegisterDefinition, ...]
    registers_by_name: dict[str, RegisterDefinition]


def load_simulator_config(path: Path) -> SimulatorConfig:
    """Load and validate the simulator settings and register definitions."""
    payload: dict[str, Any] = json.loads(path.read_text(encoding="utf-8"))
    definitions = tuple(
        RegisterDefinition(
            address=int(item["address"]),
            name=str(item["name"]),
            unit=str(item["unit"]),
            access=str(item["access"]),
            minimum=int(item["min"]),
            maximum=int(item["max"]),
            initial=int(item["initial"]),
            description=str(item["description"]),
        )
        for item in payload["registers"]
    )
    by_name = {definition.name: definition for definition in definitions}
    if len(by_name) != len(definitions):
        raise ValueError("register names must be unique")
    if any(
        not definition.minimum <= definition.initial <= definition.maximum
        for definition in definitions
    ):
        raise ValueError("register initial values must lie within their limits")
    return SimulatorConfig(
        server_tick_ms=int(payload["poll"]["server_tick_ms"]),
        safety_trip_below_cm=int(payload["safety"]["trip_below_cm"]),
        safety_clear_above_cm=int(payload["safety"]["clear_above_cm"]),
        registers=definitions,
        registers_by_name=by_name,
    )


class PlcSimulator:
    """Serve deterministic AMR state through a real Modbus TCP endpoint."""

    _SCENARIO_WINDOWS: dict[str, tuple[tuple[str, float, float], ...]] = {
        "calm": (
            ("CLEAR", 25.0, 35.0),
            ("APPROACHING", 3.0, 5.0),
            ("BLOCKED", 0.8, 1.5),
            ("RETREAT", 3.0, 5.0),
        ),
        "busy": (
            ("CLEAR", 2.0, 4.0),
            ("APPROACHING", 1.0, 2.0),
            ("BLOCKED", 2.0, 4.0),
            ("RETREAT", 1.0, 2.0),
        ),
        "estop-demo": (
            ("CLEAR", 1.0, 1.0),
            ("APPROACHING", 1.0, 1.0),
            ("BLOCKED", 8.0, 8.0),
            ("RETREAT", 2.0, 2.0),
        ),
    }
    _SCENARIO_DISTANCES_CM = {
        "CLEAR": 350,
        "APPROACHING": 120,
        "BLOCKED": 35,
        "RETREAT": 180,
    }
    _MAX_ACCELERATION_MM_S2 = 300

    def __init__(
        self, host: str, port: int, config_path: Path, seed: int, scenario: str
    ) -> None:
        if scenario not in self._SCENARIO_WINDOWS:
            raise ValueError(f"unsupported simulator scenario: {scenario}")
        self.host = host
        self.port = port
        self.config = load_simulator_config(config_path)
        self.scenario = scenario
        self._rng = random.Random(seed)
        self._data_bank = DataBank()
        self._server = self._new_server()
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._initialized = False
        self._estop_latched = False
        self._heartbeat_paused = False
        self._battery_pct = float(self._register("battery_pct").initial)
        self._obstacle_override: int | None = None
        self._scenario_step = 0
        self._scenario_remaining_s = self._next_phase_duration()

    def start(self) -> None:
        """Start the Modbus listener and daemon simulation loop."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            if not self._initialized:
                for definition in self.config.registers:
                    self._write(definition, definition.initial)
                self._initialized = True
            if self._server.is_run:
                return
            self._server.start()
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._run, name="plc-simulation", daemon=True
            )
            self._thread.start()

    def stop(self) -> None:
        """Stop the simulation loop and its Modbus listener."""
        with self._lock:
            self._stop_event.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=self.config.server_tick_ms / 1000 * 3)
        with self._lock:
            if self._server.is_run:
                self._server.stop()
            self._thread = None
            self._server = self._new_server()

    def trigger_estop(self) -> None:
        """Latch the E-stop and bring actual velocity to rest immediately."""
        with self._lock:
            self._estop_latched = True
            self._write_named("emergency_stop_flag", 1)
            self._write_named("velocity_actual_mm_s", 0)

    def reset_estop(self) -> bool:
        """Explicitly reset E-stop only once the obstacle is safely clear."""
        with self._lock:
            if self.read_register("obstacle_distance_cm") <= self.config.safety_clear_above_cm:
                return False
            self._estop_latched = False
            self._write_named("emergency_stop_flag", 0)
            return True

    def inject_obstacle(self, distance_cm: int) -> None:
        """Hold a clamped obstacle distance for deterministic safety tests."""
        with self._lock:
            definition = self._register("obstacle_distance_cm")
            self._obstacle_override = self._clamp(definition, distance_cm)
            self._write(definition, self._obstacle_override)

    def read_register(self, name: str) -> int:
        """Return the current integer value of a configured register by name."""
        with self._lock:
            definition = self._register(name)
            values = self._data_bank.get_holding_registers(definition.address, 1)
            if values is None:
                raise RuntimeError(f"could not read register {name}")
            return int(values[0])

    def pause_heartbeat_for_test(self, paused: bool) -> None:
        """Pause heartbeat progression without stopping Modbus service."""
        with self._lock:
            self._heartbeat_paused = paused

    def _new_server(self) -> ModbusServer:
        return ModbusServer(
            self.host, self.port, no_block=True, data_bank=self._data_bank
        )

    def _run(self) -> None:
        tick_seconds = self.config.server_tick_ms / 1000
        while not self._stop_event.wait(tick_seconds):
            with self._lock:
                self._tick(tick_seconds)

    def _tick(self, tick_seconds: float) -> None:
        estop_register = self.read_register("emergency_stop_flag")
        obstacle_distance = self.read_register("obstacle_distance_cm")
        if estop_register:
            self._estop_latched = True
        elif (
            self._estop_latched
            and obstacle_distance > self.config.safety_clear_above_cm
        ):
            self._estop_latched = False
        if self._estop_latched:
            self._write_named("emergency_stop_flag", 1)
            self._write_named("velocity_actual_mm_s", 0)
        else:
            self._update_velocity(tick_seconds)
        self._update_battery(tick_seconds)
        self._update_obstacle(tick_seconds)
        self._update_heartbeat()

    def _update_velocity(self, tick_seconds: float) -> None:
        actual = self.read_register("velocity_actual_mm_s")
        setpoint_definition = self._register("velocity_setpoint_mm_s")
        setpoint = self._clamp(setpoint_definition, self.read_register(setpoint_definition.name))
        self._write(setpoint_definition, setpoint)
        maximum_delta = self._MAX_ACCELERATION_MM_S2 * tick_seconds
        if setpoint > actual:
            next_velocity = min(setpoint, actual + maximum_delta)
        else:
            next_velocity = max(setpoint, actual - maximum_delta)
        self._write_named("velocity_actual_mm_s", round(next_velocity))

    def _update_battery(self, tick_seconds: float) -> None:
        velocity = self.read_register("velocity_actual_mm_s")
        drain = (abs(velocity) / 2000) * tick_seconds / 60
        self._battery_pct += self._rng.gauss(0, 0.2) - drain
        definition = self._register("battery_pct")
        self._battery_pct = float(self._clamp(definition, round(self._battery_pct)))
        self._write(definition, int(self._battery_pct))

    def _update_obstacle(self, tick_seconds: float) -> None:
        definition = self._register("obstacle_distance_cm")
        if self._obstacle_override is not None:
            self._write(definition, self._obstacle_override)
            return
        self._scenario_remaining_s -= tick_seconds
        if self._scenario_remaining_s <= 0:
            self._scenario_step = (self._scenario_step + 1) % len(
                self._SCENARIO_WINDOWS[self.scenario]
            )
            self._scenario_remaining_s = self._next_phase_duration()
        state = self._SCENARIO_WINDOWS[self.scenario][self._scenario_step][0]
        noisy_distance = self._SCENARIO_DISTANCES_CM[state] + self._rng.gauss(0, 4)
        self._write(definition, round(noisy_distance))

    def _update_heartbeat(self) -> None:
        if self._heartbeat_paused:
            return
        heartbeat = self.read_register("heartbeat")
        heartbeat_definition = self._register("heartbeat")
        next_heartbeat = heartbeat + 1
        if next_heartbeat > heartbeat_definition.maximum:
            next_heartbeat = heartbeat_definition.minimum
        self._write(heartbeat_definition, next_heartbeat)

    def _next_phase_duration(self) -> float:
        _, lower, upper = self._SCENARIO_WINDOWS[self.scenario][self._scenario_step]
        return self._rng.uniform(lower, upper)

    def _register(self, name: str) -> RegisterDefinition:
        try:
            return self.config.registers_by_name[name]
        except KeyError as error:
            raise KeyError(f"unknown configured register: {name}") from error

    @staticmethod
    def _clamp(definition: RegisterDefinition, value: int | float) -> int:
        return max(definition.minimum, min(definition.maximum, int(round(value))))

    def _write_named(self, name: str, value: int | float) -> None:
        definition = self._register(name)
        self._write(definition, value)

    def _write(self, definition: RegisterDefinition, value: int | float) -> None:
        if not self._data_bank.set_holding_registers(
            definition.address, [self._clamp(definition, value)]
        ):
            raise RuntimeError(f"could not write register {definition.name}")
