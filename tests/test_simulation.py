"""Unit, scenario, mini-closed-loop, and import-isolation tests for M6 (`simulation/`).

No hardware and no real ``time.sleep`` are used. All scenario maps are hand-made
walled mock grids labeled ``EXAMPLE_UNAPPROVED``.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
from typing import Any

import pytest

from bluetooth.bt_sender import AckResult, BluetoothSender
from bluetooth.mock_arduino import MockArduinoTransport, WorldHook
from navigation.planner import compute_decision
from shared.config_loader import validate_config
from shared.models import Cell, Heading
from simulation.mock_vision import (
    DEFAULT_MOCK_FIRE_CONF,
    MockVisionProvider,
    StepSequenceProvider,
)
from simulation.scenarios import get_scenario, list_scenarios
from simulation.world import SimulatedWorld

ROOT = Path(__file__).resolve().parents[1]

REQUIRED_SCENARIOS = {
    "one_fire",
    "two_separate_fires",
    "large_cluster",
    "electrical_room_fire",
    "blocked_corridor",
    "unreachable_fire",
    "missing_robot",
    "no_fire",
    "different_zone_weights",
}
EXTRA_SCENARIOS = {
    "smoke_only",
    "fire_on_wall_invalid",
    "robot_on_fire_cell",
    "fire_clears_mid_run",
    "obstacle_mid_path",
    "five_by_five_grid",
}


class FakeClock:
    """Zero-sleep virtual monotonic clock."""

    def __init__(self) -> None:
        self.now: float = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


# ---------------------------------------------------------------------------
# 1. SimulatedWorld tests
# ---------------------------------------------------------------------------


def test_world_implements_world_hook_and_moves_in_all_four_headings(
    walled_6x6_matrix: list[list[int]],
) -> None:
    # Cell (2, 3) on walled_6x6_matrix has free neighbors in all 4 directions:
    # N=(1,3), E=(2,4), S=(3,3), W=(2,2).
    cases = [
        (Heading.N, Cell(1, 3)),
        (Heading.E, Cell(2, 4)),
        (Heading.S, Cell(3, 3)),
        (Heading.W, Cell(2, 2)),
    ]
    for heading, expected_dest in cases:
        world = SimulatedWorld(
            walled_6x6_matrix,
            robot_cell=(2, 3),
            robot_heading=heading,
        )
        assert isinstance(world, WorldHook)
        assert world.apply("F") == "OK"
        assert world.robot_cell == expected_dest
        assert world.robot_heading is heading


def test_world_lr_rotation_and_s_noop(walled_6x6_matrix: list[list[int]]) -> None:
    world = SimulatedWorld(
        walled_6x6_matrix,
        robot_cell=(5, 0),
        robot_heading=Heading.N,
    )
    assert world.apply("R") == "OK" and world.robot_heading is Heading.E
    assert world.apply("R") == "OK" and world.robot_heading is Heading.S
    assert world.apply("L") == "OK" and world.robot_heading is Heading.E
    assert world.apply("L") == "OK" and world.robot_heading is Heading.N
    assert world.apply("S") == "OK"
    assert world.robot_cell == Cell(5, 0)
    assert world.robot_heading is Heading.N


def test_world_f_into_wall_oob_and_hidden_obstacle_returns_obstacle_unchanged(
    walled_6x6_matrix: list[list[int]],
) -> None:
    # 1. Wall: (0, 1) facing E -> (0, 2) is a wall!
    w_wall = SimulatedWorld(
        walled_6x6_matrix,
        robot_cell=(0, 1),
        robot_heading=Heading.E,
    )
    assert w_wall.apply("F") == "OBSTACLE"
    assert w_wall.robot_cell == Cell(0, 1)

    # 2. Out of bounds: (0, 0) facing N -> (-1, 0) is OOB!
    w_oob = SimulatedWorld(
        walled_6x6_matrix,
        robot_cell=(0, 0),
        robot_heading=Heading.N,
    )
    assert w_oob.apply("F") == "OBSTACLE"
    assert w_oob.robot_cell == Cell(0, 0)

    # 3. Hidden obstacle: (5, 0) facing N with hidden obstacle at free cell (4, 0):
    w_hidden = SimulatedWorld(
        walled_6x6_matrix,
        robot_cell=(5, 0),
        robot_heading=Heading.N,
        hidden_obstacles=[(4, 0)],
    )
    assert w_hidden.apply("F") == "OBSTACLE"
    assert w_hidden.robot_cell == Cell(5, 0)


def test_world_f_into_fire_recorded_in_violations_and_flame_ahead(
    walled_6x6_matrix: list[list[int]],
) -> None:
    world = SimulatedWorld(
        walled_6x6_matrix,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading=Heading.E,
    )
    assert world.flame_ahead() is True
    assert world.violations == []

    # Turning away makes flame_ahead False; turning back makes it True:
    world.apply("L")
    assert world.flame_ahead() is False
    world.apply("R")
    assert world.flame_ahead() is True

    # Stepping onto fire is physically allowed in world to detect bad planners, recorded in violations:
    assert world.apply("F") == "OK"
    assert world.robot_cell == Cell(2, 3)
    assert len(world.violations) == 1
    assert world.violations[0]["type"] == "ENTERED_FIRE_CELL"
    assert world.violations[0]["cell"] == [2, 3]


def test_world_spray_extinguishes_after_exact_n_ticks_wasted_spray_and_x_stops(
    walled_6x6_matrix: list[list[int]],
) -> None:
    world = SimulatedWorld(
        walled_6x6_matrix,
        fires=[(2, 3)],
        robot_cell=(2, 2),
        robot_heading=Heading.E,
        spray_ticks_to_extinguish=3,
    )
    # Tick 1 (via W): fire still active
    assert world.apply("W") == "OK"
    assert world.pump_on is True
    assert world.fires == [Cell(2, 3)]

    # Tick 2 (via world.tick()): fire STILL active (2 < 3)
    world.tick()
    assert world.fires == [Cell(2, 3)]

    # X stops spraying: subsequent tick() calls must NOT advance spray!
    assert world.apply("X") == "OK"
    assert world.pump_on is False
    world.tick()
    world.tick()
    assert world.fires == [Cell(2, 3)]

    # Resume spraying with W (tick 3 of 3) -> fire extinguished!
    assert world.apply("W") == "OK"
    assert world.fires == []
    assert world.flame_ahead() is False
    assert world.wasted_spray == []

    # Another tick while pump is STILL on with fire already gone -> recorded in wasted_spray!
    world.tick()
    assert len(world.wasted_spray) == 1
    assert world.apply("X") == "OK"


def test_world_snapshots_are_isolated_copies_and_helpers_work(
    walled_6x6_matrix: list[list[int]],
) -> None:
    world = SimulatedWorld(
        walled_6x6_matrix,
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading=Heading.N,
    )
    snap = world.snapshot()
    snap["fires"].append([9, 9])
    snap["pose"]["row"] = 99
    snap["history"].append({"cmd": "FAKE"})

    assert world.fires == [Cell(2, 3)]
    assert world.robot_cell == Cell(5, 0)
    assert world.history == []

    world.add_fire((0, 4))
    assert world.fires == [Cell(0, 4), Cell(2, 3)]
    world.remove_fire((2, 3))
    assert world.fires == [Cell(0, 4)]

    world.hide_robot(True)
    assert world.robot_visible is False
    world.hide_robot(False)
    assert world.robot_visible is True


# ---------------------------------------------------------------------------
# 2. MockVisionProvider & StepSequenceProvider tests
# ---------------------------------------------------------------------------


def test_mock_vision_provider_shapes_deep_copy_pose_tracking_and_planner_compat(
    walled_6x6_config: dict[str, Any],
) -> None:
    world = SimulatedWorld(
        walled_6x6_config["grid"]["walls"],
        zones=walled_6x6_config["zones"],
        fires=[(2, 3)],
        robot_cell=(5, 0),
        robot_heading=Heading.N,
    )
    provider = MockVisionProvider(world)

    frame_1 = provider()
    assert frame_1 == {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": DEFAULT_MOCK_FIRE_CONF}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
        "_mock": True,
    }

    # compute_decision ignores "_mock" and returns strict JSON-serializable output:
    decision = compute_decision(frame_1, walled_6x6_config)
    assert decision["action_state"] == "NAVIGATING"
    assert isinstance(json.dumps(decision, allow_nan=False), str)

    # Mutating returned dict never mutates world or subsequent frames:
    frame_1["fire_cells"].clear()
    frame_1["robot"]["row"] = 999
    assert provider()["fire_cells"] == [
        {"row": 2, "col": 3, "conf": DEFAULT_MOCK_FIRE_CONF}
    ]

    # Moving the world updates vision immediately:
    world.apply("F")
    world.apply("R")
    frame_moved = provider()
    assert frame_moved["robot"] == {
        "detected": True,
        "row": 4,
        "col": 0,
        "heading": "E",
    }

    # Robot hidden -> {"detected": False}:
    world.hide_robot(True)
    assert provider()["robot"] == {"detected": False}
    world.hide_robot(False)

    # Clearing fires -> status SAFE:
    world.remove_fire((2, 3))
    frame_safe = provider()
    assert frame_safe["status"] == "SAFE"
    assert frame_safe["fire_cells"] == []


def test_step_sequence_provider_advances_repeats_last_and_deep_copies() -> None:
    seq = StepSequenceProvider(
        [
            {
                "status": "FIRE",
                "fire_cells": [{"row": 1, "col": 1, "conf": 0.9}],
                "robot": {"detected": True, "row": 4, "col": 0, "heading": "N"},
            },
            {
                "status": "SAFE",
                "fire_cells": [],
                "robot": {"detected": True, "row": 3, "col": 0, "heading": "N"},
            },
        ]
    )
    first = seq()
    assert first["status"] == "FIRE"
    assert first["_mock"] is True
    first["status"] = "MUTATED"

    second = seq()
    assert second["status"] == "SAFE"
    second["robot"]["row"] = -99

    # Repeats the final state cleanly without carrying mutations:
    third = seq()
    fourth = seq()
    assert third == fourth
    assert third["status"] == "SAFE"
    assert third["robot"]["row"] == 3


# ---------------------------------------------------------------------------
# 3. Scenarios tests
# ---------------------------------------------------------------------------


def test_scenario_registry_contains_all_required_and_extra_scenarios() -> None:
    names = set(list_scenarios())
    assert REQUIRED_SCENARIOS.issubset(names)
    assert EXTRA_SCENARIOS.issubset(names)

    with pytest.raises(ValueError, match="one_fire"):
        get_scenario("not_a_real_scenario")


@pytest.mark.parametrize("scenario_name", list_scenarios())
def test_every_scenario_validates_config_has_walls_and_matches_expected_decision(
    scenario_name: str,
) -> None:
    scenario = get_scenario(scenario_name)
    assert scenario.name == scenario_name
    assert scenario.description.startswith("MOCK DATA:")
    assert "EXAMPLE_UNAPPROVED" in scenario.config["_status"]

    # Config must pass shared.config_loader.validate_config:
    validated = validate_config(scenario.config)
    walls = validated["grid"]["walls"]

    # Must NOT be an all-free matrix — every scenario uses a hand-made walled grid!
    assert any(cell == 1 for row in walls for cell in row)

    if scenario_name == "five_by_five_grid":
        assert validated["grid"]["size"] == 5
        assert validated["grid"]["cell_cm"] == 30
    else:
        assert validated["grid"]["size"] == 6
        assert validated["grid"]["cell_cm"] == 25

    provider = MockVisionProvider(scenario)
    first_vision = provider()
    assert first_vision["_mock"] is True

    decision = compute_decision(first_vision, scenario.config)
    exp = scenario.expected
    assert decision["action_state"] == exp.action_state
    assert decision["selected_fire_zone"] == exp.selected_fire_zone
    assert decision["water_allowed"] == exp.water_allowed
    is_movement = decision["next_command"] in {"F", "L", "R"}
    assert is_movement is exp.expects_movement_command


# ---------------------------------------------------------------------------
# 4. Mini closed-loop tests (test-local helper only; real controller is M7)
# ---------------------------------------------------------------------------


def _run_mini_closed_loop(
    scenario_name: str,
    *,
    max_steps: int = 80,
) -> tuple[SimulatedWorld, MockVisionProvider, MockArduinoTransport, BluetoothSender, AckResult | None]:
    scenario = get_scenario(scenario_name)
    world = scenario.build_world(spray_ticks_to_extinguish=2)
    vision_provider = MockVisionProvider(world)
    clock = FakeClock()
    mock_arduino = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(
        scenario.config,
        transport=mock_arduino,
        clock=clock,
        sleep=clock.sleep,
    )

    last_ack: AckResult | None = None
    with sender:
        for _ in range(max_steps):
            vision = vision_provider()
            decision = compute_decision(
                vision,
                scenario.config,
                context={"pump_on": world.pump_on},
            )
            state = decision["action_state"]

            if state in {"IDLE", "SAFETY_HOLD", "PLANNING_ERROR"}:
                if world.pump_on:
                    sender.send_command("X")
                    last_ack = sender.wait_for_ack()
                    sender.set_pump_permitted(False)
                break

            if state == "COMPLETED":
                assert decision["next_command"] == "X"
                sender.send_command("X")
                last_ack = sender.wait_for_ack()
                sender.set_pump_permitted(False)
                break

            if state == "ARRIVED":
                assert decision["water_allowed"] is True
                assert world.flame_ahead() is True
                sender.set_pump_permitted(True)
                sender.send_command("W")
                last_ack = sender.wait_for_ack()
                assert last_ack is AckResult.K
                while world.flame_ahead():
                    world.tick()
                # Turn pump off immediately once the fire cell directly ahead clears
                # so the robot never moves or idles with water running:
                sender.send_command("X")
                last_ack = sender.wait_for_ack()
                sender.set_pump_permitted(False)
                continue

            if state == "NAVIGATING":
                assert world.pump_on is False
                sender.set_pump_permitted(False)
                cmd = decision["next_command"]
                assert cmd in {"F", "L", "R"}
                sender.send_command(cmd)
                last_ack = sender.wait_for_ack()
                if last_ack is AckResult.O:
                    # Stop issuing movement on obstacle detection!
                    break

    return world, vision_provider, mock_arduino, sender, last_ack


@pytest.mark.parametrize(
    "scenario_name",
    ["one_fire", "large_cluster", "blocked_corridor"],
)
def test_mini_closed_loop_extinguishes_fire_safely_and_ends_safe(
    scenario_name: str,
) -> None:
    world, vision_provider, mock_arduino, _sender, _last_ack = _run_mini_closed_loop(
        scenario_name
    )
    assert world.violations == []
    assert world.wasted_spray == []
    assert world.pump_on is False
    assert mock_arduino.received_commands[-1] == "X"
    final_vision = vision_provider()
    assert final_vision["status"] == "SAFE"
    assert final_vision["fire_cells"] == []


def test_mini_closed_loop_obstacle_mid_path_receives_o_and_halts_movement() -> None:
    world, _vision_provider, mock_arduino, sender, last_ack = _run_mini_closed_loop(
        "obstacle_mid_path"
    )
    assert last_ack is AckResult.O
    assert sender.last_ack is AckResult.O
    assert world.violations == []
    assert mock_arduino.received_commands == ["F"]
    assert world.robot_cell == Cell(5, 0)


def test_mini_closed_loop_electrical_room_fire_never_sends_w() -> None:
    world, vision_provider, mock_arduino, _sender, _last_ack = _run_mini_closed_loop(
        "electrical_room_fire"
    )
    assert "W" not in mock_arduino.received_commands
    assert world.pump_on is False
    assert world.violations == []
    assert vision_provider()["status"] == "FIRE"


# ---------------------------------------------------------------------------
# 5. Production import-isolation check (Ground Rule 5)
# ---------------------------------------------------------------------------


def test_production_packages_never_import_simulation() -> None:
    production_dirs = ("navigation", "bluetooth", "shared", "controller")
    offenders: list[str] = []

    for pkg in production_dirs:
        pkg_dir = ROOT / pkg
        for py_file in sorted(pkg_dir.rglob("*.py")):
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        if alias.name == "simulation" or alias.name.startswith(
                            "simulation."
                        ):
                            offenders.append(f"{py_file.relative_to(ROOT)}:{node.lineno} -> {alias.name}")
                elif isinstance(node, ast.ImportFrom) and node.module is not None:
                    if node.module == "simulation" or node.module.startswith(
                        "simulation."
                    ):
                        offenders.append(
                            f"{py_file.relative_to(ROOT)}:{node.lineno} -> from {node.module}"
                        )

    assert offenders == [], f"Production modules must never import simulation: {offenders}"
