"""Dedicated single-purpose unit tests for ``controller/state_machine.py`` (M7).

Covers every state transition, one-command-per-tick discipline, settle period,
pose mismatch, vision failure, robot-lost grace frames, all pump interlock
refusal conditions, ``X`` on every spraying exit path (including ``X`` timeout
retry), obstacle replanning/TTL/latch/reset, movement timeout resync,
auto-reconnect, ``ack_commands`` subset operation, and schema-v1 state output.
"""

from __future__ import annotations

import copy
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
from typing import Any

import pytest

from bluetooth.bt_sender import BluetoothConnectionError, BluetoothSender
from bluetooth.mock_arduino import MockArduinoTransport, MockFaults
from controller.state_machine import InterlockState, RobotController, may_send_water
from controller.state_writer import AtomicStateWriter
from shared.models import DECISION_KEYS, ActionState
from simulation.mock_vision import MockVisionProvider, StepSequenceProvider
from simulation.scenarios import get_scenario
from simulation.world import SimulatedWorld


class FakeClock:
    """Zero-sleep virtual monotonic clock + UTC datetime generator."""

    def __init__(self, start: float = 1000.0) -> None:
        self.now_s: float = start
        self.sleep_calls: list[float] = []
        self._base_dt = datetime(2026, 12, 8, 5, 30, 0, tzinfo=timezone.utc)

    def __call__(self) -> float:
        return self.now_s

    def sleep(self, seconds: float) -> None:
        assert seconds >= 0
        self.sleep_calls.append(seconds)
        self.now_s += seconds

    def utc_now(self) -> datetime:
        return self._base_dt + timedelta(seconds=self.now_s - 1000.0)


def _make_writer(tmp_path: Path) -> AtomicStateWriter:
    return AtomicStateWriter(
        tmp_path / "shared" / "state.json",
        tmp_path / "outputs" / "navigation_state.json",
    )


def _make_cfg(
    walled_6x6_config: dict[str, Any],
    *,
    settle_time_s: float = 0.0,
    tick_interval_s: float = 0.0,
    grace_frames: int = 2,
    max_replans: int = 2,
    resync_frames: int = 2,
    ttl_ticks: int = 3,
    max_spray_s: float = 10.0,
    auto_reconnect: bool = False,
) -> dict[str, Any]:
    cfg = copy.deepcopy(walled_6x6_config)
    cfg["controller"].update(
        {
            "settle_time_s": settle_time_s,
            "tick_interval_s": tick_interval_s,
            "robot_lost_grace_frames": grace_frames,
            "max_obstacle_replans": max_replans,
            "resync_frames": resync_frames,
            "blocked_cell_ttl_ticks": ttl_ticks,
            "max_spray_s": max_spray_s,
            "auto_reconnect": auto_reconnect,
        }
    )
    return cfg


def _build_sim_stack(
    cfg: dict[str, Any],
    tmp_path: Path,
    *,
    fires: list[tuple[int, int]],
    robot_cell: tuple[int, int] = (5, 0),
    robot_heading: str = "N",
    hidden_obstacles: list[tuple[int, int]] | None = None,
    spray_ticks: int = 2,
    faults: MockFaults | None = None,
) -> tuple[RobotController, SimulatedWorld, MockArduinoTransport, FakeClock, AtomicStateWriter]:
    clock = FakeClock()
    world = SimulatedWorld(
        cfg["grid"]["walls"],
        zones=cfg["zones"],
        fires=fires,
        robot_cell=robot_cell,
        robot_heading=robot_heading,
        hidden_obstacles=hidden_obstacles or [],
        spray_ticks_to_extinguish=spray_ticks,
    )
    mock = MockArduinoTransport(clock=clock, world=world, faults=faults)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    vision = MockVisionProvider(world)
    writer = _make_writer(tmp_path)
    controller = RobotController(
        cfg,
        sender,
        vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=writer,
        on_tick=world.tick,
    )
    return controller, world, mock, clock, writer


# ---------------------------------------------------------------------------
# 1. State transition table tests (one dedicated test per row)
# ---------------------------------------------------------------------------


def test_transition_idle_stays_idle_when_no_fire(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(cfg, tmp_path, fires=[])
    state = ctrl.step()
    assert state["action_state"] == "IDLE"
    assert state["next_command"] is None
    assert mock.received_commands == []


def test_transition_idle_to_navigating_sends_exactly_one_command(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
    )
    state = ctrl.step()
    assert state["action_state"] == "NAVIGATING"
    assert len(state["commands_queue"]) > 1
    # Closed-loop invariant: sends ONLY next_command (1 command per tick), never queue-runs!
    assert mock.received_commands == ["F"]
    assert world.robot_cell.as_list() == [4, 0]


def test_transition_water_forbidden_enters_safety_hold_without_w(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(0, 4)],
        robot_cell=(5, 0),
        robot_heading="N",
    )
    state = ctrl.step()
    assert state["action_state"] == "SAFETY_HOLD"
    assert state["water_allowed"] is False
    assert "W" not in mock.received_commands


def test_transition_navigating_k_starts_settle_period_and_replans_from_observed_pose(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, settle_time_s=0.5)
    ctrl, world, mock, clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
    )
    s1 = ctrl.step()
    assert s1["action_state"] == "NAVIGATING"
    assert clock.sleep_calls == []

    # Tick 2 must sleep settle_time_s=0.5 BEFORE reading vision and replanning from [4, 0]:
    s2 = ctrl.step()
    assert 0.5 in clock.sleep_calls
    assert s2["robot_position"] == [3, 0] or world.robot_cell.as_list() == [3, 0]
    assert mock.received_commands == ["F", "F"]


def test_transition_arrived_with_valid_interlock_sends_w_and_enters_spraying(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=3,
    )
    state = ctrl.step()
    assert state["action_state"] == "SPRAYING"
    assert state["pump_on"] is True
    assert mock.received_commands == ["W"]
    assert world.pump_on is True


def test_transition_arrived_interlock_refusal_enters_safety_hold_without_w(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    # Tampered planner claims ARRIVED at [2, 2] facing N while fire is at [2, 3] (East -> wrong heading!):
    def tampered_planner(_v: Any, _c: Any, _ctx: Any) -> dict[str, Any]:
        return {
            "schema_version": 1,
            "timestamp": None,
            "action_state": "ARRIVED",
            "selected_fire_zone": "food_court",
            "selected_fire_cluster": {"id": 0, "cells": [[2, 3]], "size": 1, "zone": "food_court"},
            "target_standoff_cell": [2, 2],
            "path": [[2, 2]],
            "next_command": "W",
            "commands_queue": [],
            "water_allowed": True,
            "priority_score": 20.0,
            "robot_position": [2, 2],
            "robot_heading": "N",
            "fire_clusters": [],
            "unreachable_clusters": [],
            "last_ack": None,
            "flame_confirmed": False,
            "pump_on": False,
            "bluetooth_connected": True,
            "obstacle_detected": False,
            "error_code": None,
            "error_message": None,
            "warnings": [],
            "command_log": [],
        }

    vision = StepSequenceProvider(
        [
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 2, "col": 2, "heading": "N"},
            }
        ]
    )
    ctrl = RobotController(
        cfg,
        sender,
        vision,
        planner=tampered_planner,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    state = ctrl.step()
    assert state["action_state"] == "SAFETY_HOLD"
    assert "W" not in mock.received_commands
    assert any("PUMP_INTERLOCK_REFUSED" in w for w in state["warnings"])


def test_transition_spraying_records_b_flame_confirmed_idempotently(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=5,
    )
    s1 = ctrl.step()
    assert s1["action_state"] == "SPRAYING"
    assert s1["flame_confirmed"] is True

    # Inject repeated async B bytes -> remains True without error:
    mock.inject_inbound_bytes(b"BBB")
    s2 = ctrl.step()
    assert s2["action_state"] == "SPRAYING"
    assert s2["flame_confirmed"] is True
    assert mock.received_commands == ["W"]  # Sends nothing extra while spraying


def test_transition_spraying_fire_cleared_sends_x_to_completed_then_idle_resets_flame(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=2,
    )
    s_spray = ctrl.step()
    assert s_spray["action_state"] == "SPRAYING"
    assert s_spray["flame_confirmed"] is True

    # Next tick: world.tick extinguishes [2, 3] (2/2 ticks), vision sees SAFE -> COMPLETED + X:
    s_done = ctrl.step()
    assert s_done["action_state"] == "COMPLETED"
    assert s_done["pump_on"] is False
    assert world.pump_on is False
    assert mock.received_commands == ["W", "X"]

    # Following fire-free tick -> IDLE and flame_confirmed resets to False:
    s_idle = ctrl.step()
    assert s_idle["action_state"] == "IDLE"
    assert s_idle["flame_confirmed"] is False


def test_transition_moving_obstacle_o_enters_obstacle_blocked_and_marks_cell(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, settle_time_s=0.25)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        hidden_obstacles=[(4, 0)],
    )
    state = ctrl.step()
    assert state["action_state"] == "OBSTACLE_BLOCKED"
    assert state["obstacle_detected"] is True
    assert mock.received_commands == ["F"]
    assert any("[4, 0]" in w for w in state["warnings"])


def test_transition_ack_timeout_enters_communication_error_without_retry(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(drop_ack_for={0}),
    )
    state = ctrl.step()
    assert state["action_state"] == "COMMUNICATION_ERROR"
    assert state["error_code"] == "ACK_TIMEOUT"
    # Timed-out "F" was sent ONCE (no retry), followed only by emergency "S":
    assert mock.received_commands == ["F", "S"]


def test_transition_robot_lost_grace_holds_then_escalates_and_resets_on_redetection(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, grace_frames=2)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
    )
    # Tick 1 moves once so robot is in NAVIGATING (moving=True):
    assert ctrl.step()["action_state"] == "NAVIGATING"
    assert mock.received_commands == ["F"]

    # Hide robot for 2 grace frames: holds NAVIGATING, sends NO command!
    world.hide_robot(True)
    g1 = ctrl.step()
    g2 = ctrl.step()
    assert g1["action_state"] == "NAVIGATING"
    assert g2["action_state"] == "NAVIGATING"
    assert any("ROBOT_LOST_GRACE" in w for w in g1["warnings"])
    assert any("ROBOT_LOST_GRACE" in w for w in g2["warnings"])
    assert mock.received_commands == ["F"]

    # Reveal robot -> counter resets!
    world.hide_robot(False)
    resumed = ctrl.step()
    assert resumed["action_state"] == "NAVIGATING"
    assert mock.received_commands == ["F", "F"]

    # Hide robot for 3 consecutive frames (> grace=2) -> escalates & sends "S":
    world.hide_robot(True)
    ctrl.step()
    ctrl.step()
    escalated = ctrl.step()
    assert escalated["action_state"] == "PLANNING_ERROR"
    assert escalated["error_code"] == "ROBOT_NOT_DETECTED"
    assert mock.received_commands[-1] == "S"


def test_transition_planner_planning_error_passes_through_and_sends_s_then_x(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    # Frame 1: valid fire -> robot starts moving (F). Frame 2: invalid vision payload!
    vision = StepSequenceProvider(
        [
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
            {"status": "GARBAGE_STATUS"},
        ]
    )
    ctrl = RobotController(
        cfg,
        sender,
        vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    ctrl.step()
    # Simulate pump also believed on when invalid vision hits while moving:
    ctrl._pump_may_be_on = True
    err_state = ctrl.step()
    assert err_state["action_state"] == "PLANNING_ERROR"
    assert err_state["error_code"] == "INVALID_INPUT"
    assert mock.received_commands == ["F", "S", "X"]
    assert err_state["pump_on"] is False


# ---------------------------------------------------------------------------
# 2. Pose mismatch & vision exception tests
# ---------------------------------------------------------------------------


def test_pose_mismatch_logs_warning_trusts_vision_and_drops_expectation(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    # Frame 1 at (5,0,N) sends F -> expects (4,0,N).
    # Frame 2 reports robot slipped/stayed at (5,0,E) -> POSE_MISMATCH warning, trusts (5,0,E)!
    # Frame 3 matches expected pose from Frame 2's command -> NO stale POSE_MISMATCH!
    vision = StepSequenceProvider(
        [
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "E"},
            },
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
        ]
    )
    ctrl = RobotController(
        cfg,
        sender,
        vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    ctrl.step()
    s2 = ctrl.step()
    assert any("POSE_MISMATCH" in w for w in s2["warnings"])
    assert s2["robot_position"] == [5, 0]
    assert s2["robot_heading"] == "E"
    # From (5, 0, E), path up col 0 turns Left ("L") to face N -> expected pose (5, 0, N):
    assert mock.received_commands[-1] == "L"

    s3 = ctrl.step()
    assert not any("POSE_MISMATCH" in w for w in s3["warnings"])


def test_vision_provider_exception_holds_sends_s_and_x_and_never_guesses_pose(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    should_crash = False

    def flaky_vision() -> dict[str, Any]:
        if should_crash:
            raise RuntimeError("camera USB unplugged")
        return {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
            "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
        }

    ctrl = RobotController(
        cfg,
        sender,
        flaky_vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    ctrl.step()  # NAVIGATING, moving=True
    ctrl._pump_may_be_on = True

    should_crash = True
    state = ctrl.step()
    assert any("VISION_ERROR" in w for w in state["warnings"])
    assert state["robot_position"] is None
    assert "X" in mock.received_commands
    assert "S" in mock.received_commands


# ---------------------------------------------------------------------------
# 3. Centralized Pump Interlock (may_send_water) — each condition separately
# ---------------------------------------------------------------------------


def _valid_arrived_decision() -> dict[str, Any]:
    return {
        "action_state": "ARRIVED",
        "water_allowed": True,
        "robot_position": [2, 2],
        "robot_heading": "E",
        "target_standoff_cell": [2, 2],
        "selected_fire_cluster": {
            "id": 0,
            "cells": [[2, 3]],
            "size": 1,
            "zone": "food_court",
        },
    }


def _valid_interlock_state(**overrides: Any) -> InterlockState:
    base = {
        "controller_state": ActionState.ARRIVED,
        "sender_connected": True,
        "sender_uncertain": False,
        "sender_has_pending_ack": False,
        "pose_fresh_this_tick": True,
    }
    base.update(overrides)
    return InterlockState(**base)


def test_pump_interlock_allows_when_all_conditions_hold() -> None:
    ok, reason = may_send_water(_valid_arrived_decision(), _valid_interlock_state())
    assert ok is True
    assert reason == "OK"


def test_pump_interlock_refuses_when_water_allowed_false() -> None:
    d = _valid_arrived_decision()
    d["water_allowed"] = False
    ok, reason = may_send_water(d, _valid_interlock_state())
    assert ok is False and "water_allowed" in reason


def test_pump_interlock_refuses_when_water_allowed_null() -> None:
    d = _valid_arrived_decision()
    d["water_allowed"] = None
    ok, reason = may_send_water(d, _valid_interlock_state())
    assert ok is False and "water_allowed" in reason


def test_pump_interlock_refuses_when_not_arrived() -> None:
    d = _valid_arrived_decision()
    d["action_state"] = "NAVIGATING"
    ok, reason = may_send_water(d, _valid_interlock_state())
    assert ok is False and "ARRIVED" in reason


def test_pump_interlock_refuses_when_wrong_heading() -> None:
    d = _valid_arrived_decision()
    d["robot_heading"] = "N"  # Fire is at [2, 3] (East), so N does not face fire!
    ok, reason = may_send_water(d, _valid_interlock_state())
    assert ok is False and "does not face" in reason


def test_pump_interlock_refuses_when_pose_is_stale() -> None:
    ok, reason = may_send_water(
        _valid_arrived_decision(),
        _valid_interlock_state(pose_fresh_this_tick=False),
    )
    assert ok is False and "freshly observed" in reason


def test_pump_interlock_refuses_when_in_communication_error() -> None:
    ok, reason = may_send_water(
        _valid_arrived_decision(),
        _valid_interlock_state(controller_state=ActionState.COMMUNICATION_ERROR),
    )
    assert ok is False and "COMMUNICATION_ERROR" in reason


def test_pump_interlock_refuses_when_sender_uncertain() -> None:
    ok, reason = may_send_water(
        _valid_arrived_decision(),
        _valid_interlock_state(sender_uncertain=True),
    )
    assert ok is False and "uncertain" in reason


def test_pump_interlock_refuses_when_sender_has_pending_ack() -> None:
    ok, reason = may_send_water(
        _valid_arrived_decision(),
        _valid_interlock_state(sender_has_pending_ack=True),
    )
    assert ok is False and "pending" in reason


def test_pump_interlock_refuses_when_sender_disconnected() -> None:
    ok, reason = may_send_water(
        _valid_arrived_decision(),
        _valid_interlock_state(sender_connected=False),
    )
    assert ok is False and "disconnected" in reason


def test_electrical_room_scenario_w_never_reaches_transport(tmp_path: Path) -> None:
    scenario = get_scenario("electrical_room_fire")
    cfg = copy.deepcopy(scenario.config)
    cfg["controller"]["tick_interval_s"] = 0.0
    cfg["controller"]["settle_time_s"] = 0.0
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(c.row, c.col) for c in scenario.fires],
        robot_cell=(scenario.robot_pose.cell.row, scenario.robot_pose.cell.col),
        robot_heading=scenario.robot_pose.heading.value,
    )
    final = ctrl.run(max_ticks=10)
    assert final["action_state"] == "SAFETY_HOLD"
    assert "W" not in mock.received_commands
    assert world.pump_on is False


# ---------------------------------------------------------------------------
# 4. X sent on EVERY exit path from spraying + X timeout retry
# ---------------------------------------------------------------------------


def test_x_sent_on_ack_timeout_while_entering_or_during_spraying(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    # Drop ack for command #0 ("W") -> W times out, pump_may_be_on is True -> controller MUST send "X"!
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        faults=MockFaults(drop_ack_for={0}),
    )
    state = ctrl.step()
    assert state["action_state"] == "COMMUNICATION_ERROR"
    assert "X" in mock.received_commands


def test_x_attempted_on_disconnect_while_spraying(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=5,
    )
    assert ctrl.step()["action_state"] == "SPRAYING"
    mock.close()
    s_disc = ctrl.step()
    assert s_disc["action_state"] == "COMMUNICATION_ERROR"
    assert s_disc["error_code"] == "BT_DISCONNECTED"


def test_x_sent_on_async_obstacle_while_spraying(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=5,
    )
    assert ctrl.step()["action_state"] == "SPRAYING"
    assert world.pump_on is True

    mock.inject_inbound_bytes(b"O")
    s_obs = ctrl.step()
    assert s_obs["action_state"] == "OBSTACLE_BLOCKED"
    assert mock.received_commands[-1] == "X"
    assert world.pump_on is False


def test_x_sent_when_entering_safety_hold_with_pump_on(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=5,
    )
    assert ctrl.step()["action_state"] == "SPRAYING"
    # Higher-priority electrical fire (water_allowed=False) suddenly ignites at [0, 4]:
    world.add_fire((0, 4))
    s_hold = ctrl.step()
    assert s_hold["action_state"] == "SAFETY_HOLD"
    assert mock.received_commands[-1] == "X"
    assert world.pump_on is False


def test_x_sent_on_spray_timeout_watchdog_and_latched_until_reset_hold(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, max_spray_s=5.0)
    ctrl, world, mock, clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=99,
    )
    assert ctrl.step()["action_state"] == "SPRAYING"
    clock.sleep(6.0)  # > max_spray_s (5.0s)

    s_timeout = ctrl.step()
    assert s_timeout["action_state"] == "SAFETY_HOLD"
    assert s_timeout["error_code"] == "SPRAY_TIMEOUT"
    assert mock.received_commands[-1] == "X"
    assert world.pump_on is False

    # Remains latched in SAFETY_HOLD until operator calls reset_hold():
    s_still = ctrl.step()
    assert s_still["action_state"] == "SAFETY_HOLD"
    assert s_still["error_code"] == "SPRAY_TIMEOUT"

    ctrl.reset_hold()
    s_resumed = ctrl.step()
    assert s_resumed["action_state"] == "SPRAYING"


def test_x_and_s_sent_on_shutdown_idempotently(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(cfg, tmp_path, fires=[])
    ctrl.step()
    ctrl.shutdown()
    ctrl.shutdown()  # Idempotent second call
    assert mock.received_commands == ["X", "S"]
    assert ctrl.sender.is_connected() is False


def test_x_and_s_sent_on_keyboard_interrupt_in_run(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    def interrupting_vision() -> dict[str, Any]:
        raise KeyboardInterrupt("simulated Ctrl-C")

    ctrl = RobotController(
        cfg,
        sender,
        interrupting_vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    with pytest.raises(KeyboardInterrupt):
        ctrl.run(max_ticks=3)
    assert mock.received_commands == ["X", "S"]
    assert sender.is_connected() is False


def test_x_and_s_sent_on_unexpected_exception_in_step(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    def crashing_planner(*_a: Any, **_kw: Any) -> dict[str, Any]:
        raise RuntimeError("unexpected planner replacement crash")

    vision = StepSequenceProvider(
        [
            {
                "status": "SAFE",
                "fire_cells": [],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            }
        ]
    )
    ctrl = RobotController(
        cfg,
        sender,
        vision,
        planner=crashing_planner,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=_make_writer(tmp_path),
    )
    with pytest.raises(RuntimeError, match="unexpected planner replacement crash"):
        ctrl.run(max_ticks=2)
    assert mock.received_commands == ["X", "S"]
    assert sender.is_connected() is False


def test_x_timeout_keeps_pump_on_true_and_retries_x_each_tick_until_acked(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    # cmd #0 = "W" (acked K), cmd #1 = first "X" (dropped -> TIMEOUT!), cmd #2 = second "X" (acked K!):
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        spray_ticks=2,
        faults=MockFaults(drop_ack_for={1}),
    )
    assert ctrl.step()["action_state"] == "SPRAYING"

    # Tick 2: fire clears, first "X" times out -> pump_on MUST stay True!
    s_retry = ctrl.step()
    assert s_retry["pump_on"] is True
    assert any("PUMP_OFF_ACK_TIMEOUT" in w for w in s_retry["warnings"])
    assert mock.received_commands == ["W", "X"]

    # Tick 3: controller automatically retries "X", which now gets K -> pump_on becomes False!
    s_acked = ctrl.step()
    assert mock.received_commands == ["W", "X", "X"]
    assert s_acked["pump_on"] is False


# ---------------------------------------------------------------------------
# 5. Obstacle replanning, TTL expiry, max_obstacle_replans, timeout resync, reconnect
# ---------------------------------------------------------------------------


def test_obstacle_replan_routes_around_blocked_cell_and_clears_obstacle_detected(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, max_replans=3, ttl_ticks=10)
    ctrl, world, _mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        hidden_obstacles=[(4, 0)],
    )
    s1 = ctrl.step()
    assert s1["action_state"] == "OBSTACLE_BLOCKED"
    assert s1["obstacle_detected"] is True

    # Next tick replans around [4, 0] via row 5 -> sends "R" -> obstacle_detected clears!
    s2 = ctrl.step()
    assert s2["action_state"] == "NAVIGATING"
    assert s2["obstacle_detected"] is False
    assert [4, 0] not in s2["path"]

    final = ctrl.run(max_ticks=40)
    assert final["action_state"] == "IDLE"
    assert world.fires == []
    assert world.violations == []


def test_blocked_cell_ttl_expires_after_configured_ticks(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, ttl_ticks=1)
    # Inject a one-time transient obstacle at step 0 (no permanent hidden_obstacle in world):
    ctrl, _world, _mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(obstacle_at_step=0),
    )
    # Tick 1 hits O at [4, 0] (TTL=1):
    assert ctrl.step()["action_state"] == "OBSTACLE_BLOCKED"

    # Tick 2 replans with [4, 0] blocked (turns "R" at [5, 0]), and TTL=1 expires at end of Tick 2:
    s2 = ctrl.step()
    assert [4, 0] not in s2["path"]

    # Tick 3: [4, 0] TTL has expired! From (5, 0, E), route up col 0 via [4, 0] is available again:
    s3 = ctrl.step()
    assert [4, 0] in s3["path"]


def test_obstacle_at_step_fault_keeps_world_pose_and_clears_blocked_if_occupied(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, max_replans=3, ttl_ticks=10)
    ctrl, world, _mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(obstacle_at_step=0),
    )
    # Step 0 injects O: world pose must stay at (5, 0) instead of advancing onto blocked (4, 0):
    s1 = ctrl.step()
    assert s1["action_state"] == "OBSTACLE_BLOCKED"
    assert world.robot_cell.as_list() == [5, 0]

    # Even if a cell was marked blocked and the robot is later observed on it,
    # controller clears that cell from blocked_cells_ttl so planning never gets stuck:
    ctrl._blocked_cells_ttl[world.robot_cell] = 5
    s2 = ctrl.step()
    assert s2["action_state"] == "NAVIGATING"


def test_safety_branches_auto_reconnect_failure_and_mid_stop_disconnects(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    # 1. auto_reconnect=True when connect() fails -> stays COMMUNICATION_ERROR:
    cfg_rec = _make_cfg(walled_6x6_config, auto_reconnect=True)
    ctrl_rec, _w1, mock_rec, _c1, _wr1 = _build_sim_stack(
        cfg_rec,
        tmp_path / "rec_fail",
        fires=[(2, 3)],
    )
    mock_rec.close()

    def failing_connect() -> None:
        raise BluetoothConnectionError("reconnect failed")

    ctrl_rec.sender.connect = failing_connect  # type: ignore[method-assign]
    s_rec = ctrl_rec.step()
    assert s_rec["action_state"] == "COMMUNICATION_ERROR"
    assert s_rec["error_code"] == "BT_DISCONNECTED"

    # 2. Latched SAFETY_HOLD with pump_may_be_on -> sends X; disconnect during X -> COMMUNICATION_ERROR:
    cfg_hold = _make_cfg(walled_6x6_config)
    ctrl_hold, _w2, _mock_hold, _c2, _wr2 = _build_sim_stack(
        cfg_hold,
        tmp_path / "hold_disc",
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
        faults=MockFaults(disconnect_after=1),
    )
    ctrl_hold._hold_latched = True
    ctrl_hold._pump_may_be_on = True
    s_hold = ctrl_hold.step()
    assert s_hold["action_state"] == "COMMUNICATION_ERROR"
    assert s_hold["error_code"] == "BT_DISCONNECTED"

    # 3. Disconnect during S on ACK_TIMEOUT -> transitions to BT_DISCONNECTED:
    cfg_to = _make_cfg(walled_6x6_config)
    ctrl_to, _w3, _mock_to, _c3, _wr3 = _build_sim_stack(
        cfg_to,
        tmp_path / "timeout_disc",
        fires=[(2, 3)],
        faults=MockFaults(drop_ack_for={0}, disconnect_after=1),
    )
    s_to = ctrl_to.step()
    assert s_to["action_state"] == "COMMUNICATION_ERROR"
    assert s_to["error_code"] == "BT_DISCONNECTED"


def test_max_obstacle_replans_latches_blocked_until_reset_obstacle_block(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, max_replans=1)
    # Both exits from [5, 0] ([4, 0] North and [5, 1] East) have hidden obstacles!
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        hidden_obstacles=[(4, 0), (5, 1)],
    )
    # Obstacle #1 at [4, 0]:
    assert ctrl.step()["action_state"] == "OBSTACLE_BLOCKED"
    # Replan #1 turns "R" (K), then steps "F" into [5, 1] -> Obstacle #2!
    assert ctrl.step()["action_state"] == "NAVIGATING"
    s_latched = ctrl.step()
    assert s_latched["action_state"] == "OBSTACLE_BLOCKED"
    assert s_latched["error_code"] == "OBSTACLE"
    assert "S" in mock.received_commands

    # Stays latched with no further movement commands until reset_obstacle_block():
    cmds_before = list(mock.received_commands)
    s_hold = ctrl.step()
    assert s_hold["action_state"] == "OBSTACLE_BLOCKED"
    assert s_hold["error_code"] == "OBSTACLE"
    assert mock.received_commands == cmds_before

    ctrl.reset_obstacle_block()
    assert ctrl.state is ActionState.IDLE


def test_timeout_recovery_requires_resync_frames_stable_pose_before_resuming(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, resync_frames=2)
    ctrl, _world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(drop_ack_for={0}),
    )
    # Tick 1: "F" times out -> COMMUNICATION_ERROR, sender.uncertain is True:
    s1 = ctrl.step()
    assert s1["action_state"] == "COMMUNICATION_ERROR"
    assert ctrl.sender.uncertain is True

    # Tick 2: stable frame 1/2 -> still COMMUNICATION_ERROR, uncertain still True:
    s2 = ctrl.step()
    assert s2["action_state"] == "COMMUNICATION_ERROR"
    assert ctrl.sender.uncertain is True

    # Tick 3: stable frame 2/2 -> clear_uncertain() called and NAVIGATING resumes!
    s3 = ctrl.step()
    assert ctrl.sender.uncertain is False
    assert s3["action_state"] == "NAVIGATING"
    assert mock.received_commands == ["F", "S", "F"]


def test_disconnect_stays_communication_error_when_auto_reconnect_false(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg_no_rec = _make_cfg(walled_6x6_config, auto_reconnect=False)
    ctrl_no, _w1, mock_no, _c1, _wr1 = _build_sim_stack(
        cfg_no_rec,
        tmp_path,
        fires=[(2, 3)],
    )
    mock_no.close()
    s_disc = ctrl_no.step()
    assert s_disc["action_state"] == "COMMUNICATION_ERROR"
    assert s_disc["error_code"] == "BT_DISCONNECTED"
    assert ctrl_no.sender.is_connected() is False


def test_auto_reconnect_true_reconnects_and_stays_uncertain_until_resync(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg_rec = _make_cfg(walled_6x6_config, auto_reconnect=True, resync_frames=2)
    ctrl_rec, _w2, mock_rec, _c2, _wr2 = _build_sim_stack(
        cfg_rec,
        tmp_path,
        fires=[(2, 3)],
    )
    mock_rec.close()
    # Reconnects on this tick and enters frame 1/2 of resync (COMMUNICATION_ERROR):
    r1 = ctrl_rec.step()
    assert ctrl_rec.sender.is_connected() is True
    assert r1["action_state"] == "COMMUNICATION_ERROR"

    # Frame 2/2 of stable pose -> clears uncertain and resumes NAVIGATING!
    r2 = ctrl_rec.step()
    assert r2["action_state"] == "NAVIGATING"


def test_controller_end_to_end_when_swx_are_not_in_ack_commands(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    cfg["bluetooth"]["ack_commands"] = ["F", "L", "R"]
    # Firmware never sends K for W (cmd #6) or X (cmd #7): drop_ack_for={6, 7}!
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(drop_ack_for={6, 7}),
    )
    final = ctrl.run(max_ticks=30)
    assert final["action_state"] == "IDLE"
    assert world.fires == []
    assert world.pump_on is False
    assert world.violations == []
    assert mock.received_commands[-1] == "X"


def test_state_file_written_every_tick_with_all_schema_keys_and_strict_json(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config)
    ctrl, _world, _mock, _clock, writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading="E",
    )
    for _ in range(3):
        returned = ctrl.step()
        on_disk = json.loads(writer.state_path.read_text(encoding="utf-8"))
        mirror_disk = json.loads(writer.mirror_path.read_text(encoding="utf-8"))  # type: ignore[union-attr]
        assert list(on_disk.keys()) == list(DECISION_KEYS)
        assert on_disk == mirror_disk == returned


def test_controller_s5_withholds_second_movement_until_k_arrives(
    walled_6x6_config: dict[str, Any],
    tmp_path: Path,
) -> None:
    cfg = _make_cfg(walled_6x6_config, resync_frames=2)
    # Delay ack for command #0 ("F") beyond F's 6s timeout (8.5s > 6.0s):
    ctrl, world, mock, _clock, _writer = _build_sim_stack(
        cfg,
        tmp_path,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading="N",
        faults=MockFaults(ack_delay_s=8.5),
    )
    # Tick 1: sends F (1 movement byte), K is withheld beyond timeout -> COMMUNICATION_ERROR + S.
    s1 = ctrl.step()
    assert s1["action_state"] == "COMMUNICATION_ERROR"
    assert [c for c in mock.received_commands if c in ("F", "L", "R")] == ["F"]

    # Tick 2: still holding (resync 1/2), no second movement byte sent!
    s2 = ctrl.step()
    assert s2["action_state"] == "COMMUNICATION_ERROR"
    assert [c for c in mock.received_commands if c in ("F", "L", "R")] == ["F"]

    # Now restore normal ack speed, deliver delayed K, and complete resync -> next movement sent!
    mock._faults.ack_delay_s = 0.0
    mock.inject_inbound_bytes(b"K")
    s3 = ctrl.step()
    assert s3["action_state"] == "NAVIGATING"
    assert len([c for c in mock.received_commands if c in ("F", "L", "R")]) == 2
    assert world.violations == []
