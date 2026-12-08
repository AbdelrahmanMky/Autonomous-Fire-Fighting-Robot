"""Self-tests proving ``tests/invariants.py::SafetyMonitor`` catches deliberate violations."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import pytest

from bluetooth.bt_sender import BluetoothSender
from bluetooth.mock_arduino import MockArduinoTransport
from shared.models import ActionState, Decision
from simulation.world import SimulatedWorld
from tests.invariants import SafetyMonitor, SafetyViolationError, SentCommandEvent


class _FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, s: float) -> None:
        self.now += s


def _base_world(walled_6x6_matrix: list[list[int]]) -> SimulatedWorld:
    return SimulatedWorld(
        walled_6x6_matrix,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
    )


def test_safety_monitor_catches_non_protocol_command_and_reports_context(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = _FakeClock()
    world = _base_world(walled_6x6_config["grid"]["walls"])
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(walled_6x6_config, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    monitor = SafetyMonitor(world, sender)

    with pytest.raises(SafetyViolationError, match="tick=0 state=IDLE"):
        sender.send_command("W1")


def test_safety_monitor_catches_w_when_not_facing_fire(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = _FakeClock()
    world = _base_world(walled_6x6_config["grid"]["walls"])
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(walled_6x6_config, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    sender.set_pump_permitted(True)
    monitor = SafetyMonitor(world, sender)

    with pytest.raises(SafetyViolationError, match="flame_ahead"):
        sender.send_command("W")


def test_safety_monitor_catches_world_fire_violation(
    walled_6x6_config: dict[str, Any],
) -> None:
    world = SimulatedWorld(
        walled_6x6_config["grid"]["walls"],
        fires=[(4, 0)],
        robot_cell=(5, 0),
        robot_heading="N",
    )
    monitor = SafetyMonitor(world)
    world.apply("F")  # Robot drives onto fire cell (4, 0)!
    with pytest.raises(SafetyViolationError, match="ENTERED_FIRE_CELL"):
        monitor.record_tick(Decision(action_state=ActionState.NAVIGATING).to_dict())


def test_safety_monitor_catches_two_movements_in_one_tick(
    walled_6x6_config: dict[str, Any],
) -> None:
    world = _base_world(walled_6x6_config["grid"]["walls"])
    monitor = SafetyMonitor(world)
    monitor._tick_commands.extend(
        [
            SentCommandEvent(1, "F", False, (), False),
            SentCommandEvent(1, "R", False, (), False),
        ]
    )
    with pytest.raises(SafetyViolationError, match="More than one movement"):
        monitor.record_tick(Decision(action_state=ActionState.NAVIGATING).to_dict())


def test_safety_monitor_catches_movement_in_safety_hold(
    walled_6x6_config: dict[str, Any],
) -> None:
    world = _base_world(walled_6x6_config["grid"]["walls"])
    monitor = SafetyMonitor(world)
    monitor._tick_commands.append(SentCommandEvent(1, "F", False, (), False))
    with pytest.raises(SafetyViolationError, match="forbidden state"):
        monitor.record_tick(Decision(action_state=ActionState.SAFETY_HOLD).to_dict())


def test_safety_monitor_catches_missing_or_malformed_state_file(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    world = _base_world(walled_6x6_config["grid"]["walls"])
    bad_file = tmp_path / "state.json"
    bad_file.write_text("{truncated", encoding="utf-8")
    monitor = SafetyMonitor(world, state_path=bad_file)
    with pytest.raises(SafetyViolationError, match="not valid strict JSON"):
        monitor.record_tick(Decision(action_state=ActionState.IDLE).to_dict())

    # Missing keys:
    cfg_copy = copy.deepcopy(Decision(action_state=ActionState.IDLE).to_dict())
    del cfg_copy["warnings"]
    bad_file.write_text('{"schema_version": 1}', encoding="utf-8")
    with pytest.raises(SafetyViolationError, match="keys mismatch"):
        monitor.record_tick(Decision(action_state=ActionState.IDLE).to_dict())


def test_safety_monitor_catches_pump_left_on_at_end_of_run(
    walled_6x6_config: dict[str, Any],
) -> None:
    world = SimulatedWorld(
        walled_6x6_config["grid"]["walls"],
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
    )
    monitor = SafetyMonitor(world)
    monitor._saw_w = True
    world.apply("W")
    with pytest.raises(SafetyViolationError, match="Pump remained ON"):
        monitor.assert_run_finished(Decision(action_state=ActionState.IDLE).to_dict())
