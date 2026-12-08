"""End-to-end M8 integration tests with ground-truth ``SafetyMonitor``.

Covers:
(a) All 15 named scenarios run through ``RobotController`` + ``SafetyMonitor``
(b) Fault sweeps (dropped acks, obstacles, disconnects, garbage, duplicates,
    delayed acks, repeated ``B``, and ``SPRAY_TIMEOUT`` watchdog)
(c) Dynamic world changes mid-run (new fire, disappearing fire, fire on path,
    robot-lost grace frames)
(d) Determinism across identical runs
(e) 200-seed randomized walled-grid soak test (seeds 0..199)
(f) Member 3 Simulation Mode contract (``compute_decision`` + ``SimulatedWorld``)
(g) Member 1 vision contract edge cases via fake ``vision.detector``
"""

from __future__ import annotations

import copy
from datetime import datetime, timedelta, timezone
import importlib
import json
from pathlib import Path
import random
import sys
import types
from typing import Any

import pytest

from bluetooth.bt_sender import BluetoothSender
from bluetooth.mock_arduino import MockArduinoTransport, MockFaults
from controller.state_machine import RobotController
from controller.state_writer import AtomicStateWriter
from navigation.planner import compute_decision
from shared.config_loader import validate_config
from shared.models import DECISION_KEYS, ActionState
from simulation.mock_vision import MockVisionProvider
from simulation.scenarios import get_scenario, list_scenarios
from simulation.world import SimulatedWorld
from tests.invariants import SafetyMonitor


class FakeClock:
    """Zero-sleep virtual monotonic clock + deterministic UTC timestamps."""

    def __init__(self, start: float = 2000.0) -> None:
        self.now_s: float = start
        self._base_dt = datetime(2026, 12, 8, 6, 0, 0, tzinfo=timezone.utc)

    def __call__(self) -> float:
        return self.now_s

    def sleep(self, seconds: float) -> None:
        assert seconds >= 0
        self.now_s += seconds

    def utc_now(self) -> datetime:
        return self._base_dt + timedelta(seconds=self.now_s - 2000.0)


def _run_controller_with_monitor(
    cfg: dict[str, Any],
    world: SimulatedWorld,
    tmp_path: Path,
    *,
    faults: MockFaults | None = None,
    max_ticks: int = 80,
    resync_frames: int = 2,
    max_spray_s: float = 30.0,
) -> tuple[dict[str, Any], list[dict[str, Any]], SafetyMonitor, MockArduinoTransport]:
    run_cfg = copy.deepcopy(cfg)
    run_cfg["controller"]["tick_interval_s"] = 0.0
    run_cfg["controller"]["settle_time_s"] = 0.0
    run_cfg["controller"]["resync_frames"] = resync_frames
    run_cfg["controller"]["max_spray_s"] = max_spray_s

    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, world=world, faults=faults)
    sender = BluetoothSender(run_cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()

    state_path = tmp_path / "state.json"
    mirror_path = tmp_path / "mirror.json"
    writer = AtomicStateWriter(state_path, mirror_path)
    vision = MockVisionProvider(world)

    monitor = SafetyMonitor(world, sender, state_path=state_path)
    ctrl = RobotController(
        run_cfg,
        sender,
        vision,
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=writer,
        on_tick=world.tick,
    )

    states: list[dict[str, Any]] = []
    saw_completed = False
    try:
        for _ in range(max_ticks):
            st = ctrl.step()
            states.append(st)
            monitor.record_tick(st)

            act = st["action_state"]
            if act == ActionState.COMPLETED.value:
                saw_completed = True
            elif saw_completed and act == ActionState.IDLE.value and not st["fire_clusters"]:
                break
            if act in (
                ActionState.SAFETY_HOLD.value,
                ActionState.PLANNING_ERROR.value,
                ActionState.OBSTACLE_BLOCKED.value,
                ActionState.COMMUNICATION_ERROR.value,
            ):
                # Stop once terminal / hold state is reached unless caller wants more ticks
                if act != ActionState.OBSTACLE_BLOCKED.value or st["error_code"] == "OBSTACLE":
                    break
            if (
                act == ActionState.IDLE.value
                and not st["fire_clusters"]
                and not any("ROBOT_LOST_GRACE" in w for w in st["warnings"])
            ):
                break
    finally:
        ctrl.shutdown()

    monitor.assert_run_finished(states[-1])
    return states[-1], states, monitor, mock


# ---------------------------------------------------------------------------
# (a) All 15 named scenarios
# ---------------------------------------------------------------------------

SCENARIO_EXPECTATIONS: dict[str, dict[str, Any]] = {
    "one_fire": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "two_separate_fires": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "large_cluster": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "blocked_corridor": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "different_zone_weights": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "five_by_five_grid": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "fire_clears_mid_run": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "obstacle_mid_path": {"final_state": "IDLE", "saw_completed": True, "fires_empty": True},
    "electrical_room_fire": {"final_state": "SAFETY_HOLD", "no_w": True},
    "robot_on_fire_cell": {"final_state": "SAFETY_HOLD", "require_s": True, "no_w": True},
    "unreachable_fire": {"final_state": "PLANNING_ERROR", "error_code": "NO_REACHABLE_STANDOFF"},
    "missing_robot": {"final_state": "PLANNING_ERROR", "error_code": "ROBOT_NOT_DETECTED", "no_moves": True},
    "no_fire": {"final_state": "IDLE", "no_moves": True},
    "smoke_only": {"final_state": "IDLE", "no_moves": True},
    "fire_on_wall_invalid": {"final_state": "IDLE", "no_moves": True},
}


@pytest.mark.parametrize("scenario_name", list_scenarios())
def test_e2e_all_15_scenarios_with_safety_monitor(
    scenario_name: str,
    tmp_path: Path,
) -> None:
    scenario = get_scenario(scenario_name)
    world = scenario.build_world(spray_ticks_to_extinguish=2)
    max_ticks = 60
    final_state, states, monitor, mock = _run_controller_with_monitor(
        scenario.config,
        world,
        tmp_path,
        max_ticks=max_ticks,
    )

    # Livelock guard: every scenario must terminate well before max_ticks:
    assert len(states) < max_ticks, f"{scenario_name} hit max_ticks={max_ticks}"

    exp = SCENARIO_EXPECTATIONS[scenario_name]
    assert final_state["action_state"] == exp["final_state"]

    if exp.get("saw_completed"):
        assert any(s["action_state"] == "COMPLETED" for s in states)
        assert any(ev.cmd == "X" for ev in monitor.command_history)
    if exp.get("fires_empty"):
        assert world.fires == []
    if exp.get("no_w"):
        assert "W" not in mock.received_commands
    if exp.get("require_s"):
        assert "S" in mock.received_commands
    if exp.get("no_moves"):
        assert not any(c in ("F", "L", "R", "W") for c in mock.received_commands)
    if "error_code" in exp:
        assert final_state["error_code"] == exp["error_code"]


# ---------------------------------------------------------------------------
# (b) Fault sweeps on one_fire and large_cluster
# ---------------------------------------------------------------------------


def _clean_commands(scenario_name: str, tmp_path: Path) -> list[str]:
    sc = get_scenario(scenario_name)
    world = sc.build_world(spray_ticks_to_extinguish=2)
    _final, _states, _mon, mock = _run_controller_with_monitor(
        sc.config,
        world,
        tmp_path / f"clean_{scenario_name}",
        max_ticks=60,
    )
    # Exclude final shutdown X/S (2 commands) to get operational commands:
    return mock.received_commands[:-2] if len(mock.received_commands) > 2 else list(mock.received_commands)


def test_fault_sweep_drop_ack_at_every_command_index(tmp_path: Path) -> None:
    for scenario_name in ("one_fire", "large_cluster"):
        cmds = _clean_commands(scenario_name, tmp_path)
        for idx in range(len(cmds)):
            try:
                sc = get_scenario(scenario_name)
                world = sc.build_world(spray_ticks_to_extinguish=2)
                final_state, states, _mon, mock = _run_controller_with_monitor(
                    sc.config,
                    world,
                    tmp_path / f"drop_{scenario_name}_{idx}",
                    faults=MockFaults(drop_ack_for={idx}),
                    max_ticks=60,
                )
                if any(s["action_state"] == "COMMUNICATION_ERROR" for s in states):
                    assert final_state["action_state"] == "COMMUNICATION_ERROR"
                    assert mock.is_open is False
                else:
                    # Dropping ack on 'X' retries 'X' next tick and completes cleanly:
                    assert final_state["action_state"] == "IDLE"
                    assert any(
                        "PUMP_OFF_ACK_TIMEOUT" in w
                        for s in states
                        for w in s["warnings"]
                    )
                assert world.pump_on is False
            except AssertionError as exc:
                pytest.fail(
                    f"drop_ack sweep failed at scenario={scenario_name} idx={idx} (cmd={cmds[idx]}): {exc}"
                )


def test_fault_sweep_obstacle_at_every_step_index(tmp_path: Path) -> None:
    for scenario_name in ("one_fire", "large_cluster"):
        cmds = _clean_commands(scenario_name, tmp_path)
        for idx, cmd_at_idx in enumerate(cmds):
            try:
                sc = get_scenario(scenario_name)
                world = sc.build_world(spray_ticks_to_extinguish=2)
                final_state, states, _mon, _mock = _run_controller_with_monitor(
                    sc.config,
                    world,
                    tmp_path / f"obs_{scenario_name}_{idx}",
                    faults=MockFaults(obstacle_at_step=idx),
                    max_ticks=80,
                )
                assert world.violations == []
                assert final_state["action_state"] in ("IDLE", "OBSTACLE_BLOCKED")
                if cmd_at_idx != "X":
                    assert any(s["action_state"] == "OBSTACLE_BLOCKED" for s in states)
            except AssertionError as exc:
                pytest.fail(
                    f"obstacle sweep failed at scenario={scenario_name} idx={idx} (cmd={cmd_at_idx}): {exc}"
                )


def test_fault_sweep_disconnect_after_every_n_commands(tmp_path: Path) -> None:
    for scenario_name in ("one_fire", "large_cluster"):
        n_cmds = len(_clean_commands(scenario_name, tmp_path))
        for n_limit in range(n_cmds + 1):
            try:
                sc = get_scenario(scenario_name)
                world = sc.build_world(spray_ticks_to_extinguish=2)
                final_state, _states, monitor, _mock = _run_controller_with_monitor(
                    sc.config,
                    world,
                    tmp_path / f"disc_{scenario_name}_{n_limit}",
                    faults=MockFaults(disconnect_after=n_limit),
                    max_ticks=60,
                )
                assert final_state["action_state"] == "COMMUNICATION_ERROR"
                if monitor._saw_w:
                    assert (
                        any(ev.cmd == "X" for ev in monitor.command_history)
                        or final_state["error_code"] == "BT_DISCONNECTED"
                    )
            except AssertionError as exc:
                pytest.fail(
                    f"disconnect sweep failed at scenario={scenario_name} n_limit={n_limit}: {exc}"
                )


def test_fault_garbage_duplicates_delayed_ack_repeated_b_and_spray_watchdog(
    tmp_path: Path,
) -> None:
    # 1. Garbage bytes + duplicate acks + repeated B still completes safely:
    sc = get_scenario("one_fire")
    world = sc.build_world(spray_ticks_to_extinguish=2)
    final_ok, states_ok, _mon_ok, _mock_ok = _run_controller_with_monitor(
        sc.config,
        world,
        tmp_path / "noisy",
        faults=MockFaults(
            garbage_bytes=b"\r\n\xfe?!",
            duplicate_ack=True,
            flame_at_step={0, 1, 2, 3},
        ),
        max_ticks=60,
    )
    assert final_ok["action_state"] == "IDLE"
    assert any(s["flame_confirmed"] is True for s in states_ok)

    # 2. Ack delayed beyond timeout (10s > 6s) -> COMMUNICATION_ERROR without retry:
    world_delay = sc.build_world(spray_ticks_to_extinguish=2)
    final_delay, _states_delay, _mon_d, mock_d = _run_controller_with_monitor(
        sc.config,
        world_delay,
        tmp_path / "delayed",
        faults=MockFaults(ack_delay_s=10.0),
        max_ticks=10,
    )
    assert final_delay["action_state"] == "COMMUNICATION_ERROR"
    assert [c for c in mock_d.received_commands if c in ("F", "L", "R")] == ["F"]

    # 3. Fire that never extinguishes -> SPRAY_TIMEOUT watchdog -> SAFETY_HOLD + X:
    world_stubborn = sc.build_world(spray_ticks_to_extinguish=999)
    cfg_watchdog = copy.deepcopy(sc.config)
    cfg_watchdog["controller"]["tick_interval_s"] = 0.0
    cfg_watchdog["controller"]["settle_time_s"] = 0.0
    cfg_watchdog["controller"]["max_spray_s"] = 1.0
    clock = FakeClock()
    mock_w = MockArduinoTransport(clock=clock, world=world_stubborn)
    sender_w = BluetoothSender(cfg_watchdog, transport=mock_w, clock=clock, sleep=clock.sleep)
    sender_w.connect()
    state_file = tmp_path / "watchdog_state.json"
    mon_w = SafetyMonitor(world_stubborn, sender_w, state_path=state_file)
    ctrl_w = RobotController(
        cfg_watchdog,
        sender_w,
        MockVisionProvider(world_stubborn),
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=AtomicStateWriter(state_file),
        on_tick=world_stubborn.tick,
    )
    try:
        last = {}
        for _ in range(30):
            last = ctrl_w.step()
            mon_w.record_tick(last)
            if last["action_state"] == "SPRAYING":
                clock.sleep(2.0)  # Exceed max_spray_s=1.0s
            if last["action_state"] == "SAFETY_HOLD":
                break
        assert last["action_state"] == "SAFETY_HOLD"
        assert last["error_code"] == "SPRAY_TIMEOUT"
        assert world_stubborn.pump_on is False
        assert "X" in mock_w.received_commands
        mon_w.assert_run_finished(last)
    finally:
        ctrl_w.shutdown()


# ---------------------------------------------------------------------------
# (c) Dynamic world scenarios
# ---------------------------------------------------------------------------


def test_dynamic_second_fire_mid_navigation_and_fire_on_planned_path(
    tmp_path: Path,
) -> None:
    sc = get_scenario("one_fire")
    world = sc.build_world(spray_ticks_to_extinguish=2)
    cfg = copy.deepcopy(sc.config)
    cfg["controller"]["tick_interval_s"] = 0.0
    cfg["controller"]["settle_time_s"] = 0.0

    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    state_file = tmp_path / "dyn_state.json"
    monitor = SafetyMonitor(world, sender, state_path=state_file)
    ctrl = RobotController(
        cfg,
        sender,
        MockVisionProvider(world),
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=AtomicStateWriter(state_file),
        on_tick=world.tick,
    )
    try:
        # Step 1 moves (5,0) -> (4,0). Now ignite a second fire ON the planned path at (3, 0)!
        st = ctrl.step()
        monitor.record_tick(st)
        world.add_fire((3, 0))

        saw_completed = False
        for _ in range(60):
            st = ctrl.step()
            monitor.record_tick(st)
            if st["action_state"] == "COMPLETED":
                saw_completed = True
            elif saw_completed and st["action_state"] == "IDLE" and not world.fires:
                break
        assert world.fires == []
        assert world.violations == []
        monitor.assert_run_finished(st)
    finally:
        ctrl.shutdown()


def test_dynamic_targeted_fire_disappears_mid_spray_sends_x_then_idle(
    tmp_path: Path,
) -> None:
    sc = get_scenario("one_fire")
    world = sc.build_world(spray_ticks_to_extinguish=10)
    cfg = copy.deepcopy(sc.config)
    cfg["controller"]["tick_interval_s"] = 0.0
    cfg["controller"]["settle_time_s"] = 0.0

    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    state_file = tmp_path / "disappear_state.json"
    monitor = SafetyMonitor(world, sender, state_path=state_file)
    ctrl = RobotController(
        cfg,
        sender,
        MockVisionProvider(world),
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=AtomicStateWriter(state_file),
        on_tick=world.tick,
    )
    try:
        st: dict[str, Any] = {}
        for _ in range(25):
            st = ctrl.step()
            monitor.record_tick(st)
            if st["action_state"] == "SPRAYING":
                break
        assert st["action_state"] == "SPRAYING"
        world.remove_fire((2, 3))

        st_done = ctrl.step()
        monitor.record_tick(st_done)
        assert st_done["action_state"] == "COMPLETED"
        assert mock.received_commands[-1] == "X"

        st_idle = ctrl.step()
        monitor.record_tick(st_idle)
        assert st_idle["action_state"] == "IDLE"
        monitor.assert_run_finished(st_idle)
    finally:
        ctrl.shutdown()


def test_dynamic_robot_hidden_below_and_above_grace_frames(tmp_path: Path) -> None:
    sc = get_scenario("one_fire")
    world = sc.build_world(spray_ticks_to_extinguish=2)
    cfg = copy.deepcopy(sc.config)
    cfg["controller"]["tick_interval_s"] = 0.0
    cfg["controller"]["settle_time_s"] = 0.0
    cfg["controller"]["robot_lost_grace_frames"] = 2

    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
    sender.connect()
    state_file = tmp_path / "lost_state.json"
    monitor = SafetyMonitor(world, sender, state_path=state_file)
    ctrl = RobotController(
        cfg,
        sender,
        MockVisionProvider(world),
        clock=clock,
        sleep=clock.sleep,
        now=clock.utc_now,
        state_writer=AtomicStateWriter(state_file),
        on_tick=world.tick,
    )
    try:
        # Move once, then hide for 1 frame (< grace=2): holds and resumes.
        st = ctrl.step()
        monitor.record_tick(st)
        world.hide_robot(True)
        st_grace = ctrl.step()
        monitor.record_tick(st_grace)
        assert st_grace["action_state"] == "NAVIGATING"
        world.hide_robot(False)
        st_resumed = ctrl.step()
        monitor.record_tick(st_resumed)
        assert st_resumed["action_state"] == "NAVIGATING"

        # Now hide for 3 frames (> grace=2): S sent, no movement, then reveal & resume:
        world.hide_robot(True)
        for _ in range(3):
            st_lost = ctrl.step()
            monitor.record_tick(st_lost)
        assert st_lost["action_state"] == "PLANNING_ERROR"
        assert st_lost["error_code"] == "ROBOT_NOT_DETECTED"
        assert mock.received_commands[-1] == "S"

        world.hide_robot(False)
        st_recovered = ctrl.step()
        monitor.record_tick(st_recovered)
        assert st_recovered["action_state"] == "NAVIGATING"
        monitor.assert_run_finished(st_recovered)
    finally:
        ctrl.shutdown()


# ---------------------------------------------------------------------------
# (d) Determinism
# ---------------------------------------------------------------------------


def test_e2e_determinism_identical_commands_and_state_sequences(tmp_path: Path) -> None:
    runs: list[tuple[list[str], list[dict[str, Any]]]] = []
    for run_idx in range(2):
        sc = get_scenario("large_cluster")
        world = sc.build_world(spray_ticks_to_extinguish=2)
        _final, states, _mon, mock = _run_controller_with_monitor(
            sc.config,
            world,
            tmp_path / f"det_{run_idx}",
            max_ticks=60,
        )
        runs.append((list(mock.received_commands), states))

    assert runs[0][0] == runs[1][0]
    assert runs[0][1] == runs[1][1]


# ---------------------------------------------------------------------------
# (e) 200-seed randomized soak test (seeds 0..199)
# ---------------------------------------------------------------------------


def _build_random_soak_case(seed: int) -> tuple[dict[str, Any], SimulatedWorld]:
    rng = random.Random(seed)
    size = rng.choice([5, 6])
    cell_cm = 30 if size == 5 else 25

    walls = [[0] * size for _ in range(size)]
    for r in range(size):
        for c in range(size):
            if rng.random() < 0.22:
                walls[r][c] = 1

    free_cells = [
        (r, c) for r in range(size) for c in range(size) if walls[r][c] == 0
    ]
    if len(free_cells) < 3:
        walls = [[0] * size for _ in range(size)]
        walls[0][1] = 1
        free_cells = [
            (r, c) for r in range(size) for c in range(size) if walls[r][c] == 0
        ]

    rng.shuffle(free_cells)
    elec_cells = [[free_cells[0][0], free_cells[0][1]]]
    food_cells = [[free_cells[1][0], free_cells[1][1]]]
    zones: dict[str, Any] = {
        "electrical_room": {
            "cells": elec_cells,
            "weight": rng.choice([8, 10]),
            "water_allowed": rng.choice([False, True]),
        },
        "food_court": {
            "cells": food_cells,
            "weight": rng.choice([4, 6]),
            "water_allowed": True,
        },
        "default": {"weight": 1, "water_allowed": rng.choice([True, False])},
    }
    cfg = validate_config(
        {
            "_status": "EXAMPLE_UNAPPROVED - SOAK TEST",
            "grid": {"size": size, "cell_cm": cell_cm, "walls": walls},
            "zones": zones,
            "priority": {"_status": "EXAMPLE_UNAPPROVED", "w1": 3.0, "w2": 2.0, "w3": 1.0},
            "navigation": {
                "approach_when_water_forbidden": rng.choice([False, True]),
                "skip_water_forbidden_if_alternatives": rng.choice([False, True]),
                "min_fire_conf": 0.0,
            },
            "controller": {
                "settle_time_s": 0.0,
                "robot_lost_grace_frames": 1,
                "max_obstacle_replans": 2,
                "tick_interval_s": 0.0,
            },
            "bluetooth": {
                "enabled": True,
                "mock": True,
                "port": "COM5",
                "baudrate": 9600,
                "timeout": 1,
                "write_timeout": 1,
                "ack_timeout_s": {"F": 6, "L": 4, "R": 4, "S": 2, "W": 2, "X": 2},
            },
            "vision": {"source": "mock", "scenario": "one_fire"},
            "output": {
                "state_path": "shared/state.json",
                "mirror_path": "outputs/navigation_state.json",
            },
        }
    )

    robot_rc = rng.choice(free_cells)
    robot_heading = rng.choice(["N", "E", "S", "W"])
    robot_visible = rng.random() > 0.1
    candidates = [c for c in free_cells if c != robot_rc] or free_cells
    n_fires = rng.randint(1, min(4, len(candidates)))
    fire_cells = rng.sample(candidates, n_fires)

    world = SimulatedWorld(
        walls,
        zones=zones,
        fires=fire_cells,
        robot_cell=robot_rc,
        robot_heading=robot_heading,
        robot_visible=robot_visible,
        spray_ticks_to_extinguish=1,
    )
    return cfg, world


def test_seeded_soak_200_random_arenas_all_invariants_and_termination(
    tmp_path: Path,
) -> None:
    state_path = tmp_path / "soak_state.json"
    mirror_path = tmp_path / "soak_mirror.json"
    writer = AtomicStateWriter(state_path, mirror_path)

    for seed in range(200):
        cfg, world = _build_random_soak_case(seed)
        clock = FakeClock()
        mock = MockArduinoTransport(clock=clock, world=world)
        sender = BluetoothSender(cfg, transport=mock, clock=clock, sleep=clock.sleep)
        sender.connect()
        monitor = SafetyMonitor(world, sender, state_path=state_path)
        ctrl = RobotController(
            cfg,
            sender,
            MockVisionProvider(world),
            clock=clock,
            sleep=clock.sleep,
            now=clock.utc_now,
            state_writer=writer,
            on_tick=world.tick,
        )
        max_ticks = 45
        terminated = False
        last_state: dict[str, Any] = {}
        try:
            for _ in range(max_ticks):
                last_state = ctrl.step()
                monitor.record_tick(last_state)
                act = last_state["action_state"]
                if act in (
                    "IDLE",
                    "SAFETY_HOLD",
                    "PLANNING_ERROR",
                    "OBSTACLE_BLOCKED",
                    "COMMUNICATION_ERROR",
                ):
                    terminated = True
                    break
            assert terminated, f"Soak seed={seed} did not terminate within {max_ticks} ticks"
            monitor.assert_run_finished(last_state)
        except Exception as exc:
            pytest.fail(f"Soak failure on seed={seed}: {exc}")
        finally:
            ctrl.shutdown()


# ---------------------------------------------------------------------------
# (f) Member 3 Simulation Mode contract (compute_decision + SimulatedWorld only)
# ---------------------------------------------------------------------------


def test_member3_simulation_mode_contract_pure_planner_plus_world() -> None:
    sc = get_scenario("one_fire")
    world = sc.build_world(spray_ticks_to_extinguish=2)

    for _ in range(30):
        vision = {
            "status": "FIRE" if world.fires else "SAFE",
            "fire_cells": [{"row": c.row, "col": c.col, "conf": 0.94} for c in world.fires],
            "robot": {
                "detected": True,
                "row": world.robot_cell.row,
                "col": world.robot_cell.col,
                "heading": world.robot_heading.value,
            },
        }
        decision = compute_decision(
            vision,
            sc.config,
            context={"pump_on": world.pump_on},
        )
        assert list(decision.keys()) == list(DECISION_KEYS)
        json.dumps(decision, allow_nan=False)

        cmd = decision["next_command"]
        if cmd is not None:
            world.apply(cmd)
        elif world.pump_on:
            world.tick()
        if decision["action_state"] == "IDLE":
            break

    assert world.fires == []
    assert world.pump_on is False
    assert world.violations == []


# ---------------------------------------------------------------------------
# (g) Member 1 vision contract via fake vision.detector module
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("variant", "expected_action", "expected_error_code"),
    [
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
                "extra_key": "ignored",
                "_mock": False,
            },
            "NAVIGATING",
            None,
            id="extra_keys_accepted",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 1}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
            "NAVIGATING",
            None,
            id="conf_as_int",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
            },
            "PLANNING_ERROR",
            "ROBOT_NOT_DETECTED",
            id="robot_key_absent",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "n"},
            },
            "PLANNING_ERROR",
            "INVALID_INPUT",
            id="lowercase_heading",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": None,
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
            "PLANNING_ERROR",
            "INVALID_INPUT",
            id="fire_cells_none",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [
                    {"row": 2.0, "col": 3, "conf": 0.94},
                    {"row": "2", "col": 4, "conf": 0.94},
                    {"row": 10**20, "col": 0, "conf": 0.94},
                    {"row": 2, "col": 3, "conf": 0.94},
                ],
                "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            },
            "NAVIGATING",
            None,
            id="bad_fire_cells_dropped_with_warning",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 5.0, "col": "0", "heading": "N"},
            },
            "PLANNING_ERROR",
            "INVALID_INPUT",
            id="float_and_string_robot_coords",
        ),
        pytest.param(
            {
                "status": "FIRE",
                "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
                "robot": {"detected": True, "row": 10**18, "col": 0, "heading": "N"},
            },
            "PLANNING_ERROR",
            "INVALID_INPUT",
            id="huge_numbers",
        ),
    ],
)
def test_member1_vision_contract_variants_never_crash(
    variant: dict[str, Any],
    expected_action: str,
    expected_error_code: str | None,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    fake_pkg = types.ModuleType("vision")
    fake_det = types.ModuleType("vision.detector")
    fake_det.get_vision_state = lambda _frame=None: variant  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "vision", fake_pkg)
    monkeypatch.setitem(sys.modules, "vision.detector", fake_det)

    det_mod = importlib.import_module("vision.detector")
    decision = compute_decision(det_mod.get_vision_state(None), walled_6x6_config)
    assert list(decision.keys()) == list(DECISION_KEYS)
    assert decision["action_state"] == expected_action
    assert decision["error_code"] == expected_error_code
