"""Unit, purity, fuzz, and contract tests for ``navigation/planner.py`` (M4).

All tests use inline vision dicts + hand-made walled 5x5 and 6x6 configs from
``conftest.py`` (never relying on the all-free shipped example config).
"""

from __future__ import annotations

import builtins
import copy
import json
import random
import time
from typing import Any

import pytest

from navigation import compute_decision as exported_compute_decision
from navigation import planner as planner_mod
from navigation.command_translator import TranslationError
from navigation.grid import Grid
from navigation.planner import compute_decision
from shared.models import Cell, DECISION_KEYS, SCHEMA_VERSION

PLANNER_ACTION_STATES: frozenset[str] = frozenset(
    {
        "IDLE",
        "NAVIGATING",
        "ARRIVED",
        "SPRAYING",
        "SAFETY_HOLD",
        "COMPLETED",
        "PLANNING_ERROR",
    }
)


def _assert_decision_contract(
    decision: dict[str, Any],
    *,
    grid: Grid | None = None,
    valid_fire_cells: set[Cell] | None = None,
) -> None:
    assert isinstance(decision, dict)
    assert list(decision.keys()) == list(DECISION_KEYS)
    assert decision["schema_version"] == SCHEMA_VERSION
    assert decision["action_state"] in PLANNER_ACTION_STATES
    assert decision["obstacle_detected"] is False
    # Must serialize cleanly as strict JSON (no NaN/Infinity or custom objects).
    encoded = json.dumps(decision, allow_nan=False)
    assert isinstance(encoded, str)

    if decision["action_state"] == "NAVIGATING":
        assert len(decision["commands_queue"]) >= 1
        assert decision["commands_queue"][0] == decision["next_command"]
        assert set(decision["commands_queue"]).issubset({"F", "L", "R"})

    if decision["water_allowed"] is False:
        assert decision["next_command"] != "W"
        assert "W" not in decision["commands_queue"]

    if grid is not None and decision["path"]:
        for raw_cell in decision["path"]:
            cell = Cell(raw_cell[0], raw_cell[1])
            assert grid.in_bounds(cell)
            assert grid.is_free(cell)
            assert not grid.is_wall(cell)
            if valid_fire_cells is not None:
                assert cell not in valid_fire_cells


def test_package_re_exports_compute_decision() -> None:
    assert exported_compute_decision is compute_decision


def test_compute_decision_with_default_config_none_and_safe_fire_cells_none() -> None:
    d_default = compute_decision(
        {
            "status": "SAFE",
            "fire_cells": None,
            "robot": {"detected": True, "row": 0, "col": 0, "heading": "N"},
        }
    )
    _assert_decision_contract(d_default)
    assert d_default["action_state"] == "IDLE"


def test_one_fire_scenario(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    vision = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    decision = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(
        decision,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(2, 3)},
    )
    assert decision["action_state"] == "NAVIGATING"
    assert decision["selected_fire_zone"] == "food_court"
    assert decision["selected_fire_cluster"]["id"] == 0
    assert decision["selected_fire_cluster"]["cells"] == [[2, 3]]
    assert decision["selected_fire_cluster"]["size"] == 1
    assert decision["selected_fire_cluster"]["zone"] == "food_court"
    assert decision["target_standoff_cell"] == [2, 2]
    assert decision["path"] == [[5, 0], [4, 0], [3, 0], [2, 0], [2, 1], [2, 2]]
    assert decision["commands_queue"] == ["F", "F", "F", "R", "F", "F"]
    assert decision["next_command"] == "F"
    assert decision["water_allowed"] is True
    assert decision["priority_score"] == 3.0 * 6.0 + 2.0 * 1 - 1.0 * 5


def test_two_separate_fires_different_zone_weights(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # Default-zone fire right next to robot at (4, 0) vs main_exit fire (weight=8) at (5, 3).
    vision = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 4, "col": 0, "conf": 0.90},
            {"row": 5, "col": 3, "conf": 0.92},
        ],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    decision = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(
        decision,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(4, 0), Cell(5, 3)},
    )
    assert decision["action_state"] == "NAVIGATING"
    assert decision["selected_fire_zone"] == "main_exit"
    assert decision["target_standoff_cell"] == [5, 2]
    assert len(decision["fire_clusters"]) == 2
    assert all(c["priority_score"] is not None for c in decision["fire_clusters"])


def test_large_cluster_scenario(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # 4-cell food_court cluster vs 1-cell main_exit fire:
    # food_court: 3*6 + 2*4 - dist(5) = 21.0; main_exit at (5,3): 3*8 + 2*1 - dist(2) = 24.0?
    # Let's compare 4-cell food_court (score 21.0) vs 1-cell default fire at (4,0) (score 5.0),
    # or robot at (2, 0): food_court dist=2 -> 3*6 + 2*4 - 2 = 24.0 vs main_exit dist=5 -> 3*8 + 2*1 - 5 = 21.0!
    vision = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 2, "col": 3, "conf": 0.95},
            {"row": 2, "col": 4, "conf": 0.91},
            {"row": 3, "col": 3, "conf": 0.89},
            {"row": 3, "col": 4, "conf": 0.93},
            {"row": 5, "col": 3, "conf": 0.96},
        ],
        "robot": {"detected": True, "row": 2, "col": 0, "heading": "E"},
    }
    decision = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(
        decision,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(2, 3), Cell(2, 4), Cell(3, 3), Cell(3, 4), Cell(5, 3)},
    )
    assert decision["selected_fire_zone"] == "food_court"
    assert decision["selected_fire_cluster"]["size"] == 4
    assert decision["priority_score"] == 24.0


def test_electrical_room_fire_safety_hold_never_sends_w(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    vision = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 0, "col": 4, "conf": 0.97},
            {"row": 0, "col": 5, "conf": 0.95},
        ],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    # Stationary robot -> SAFETY_HOLD, next_command None, path/target still shown for display.
    d_idle = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(
        d_idle,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(0, 4), Cell(0, 5)},
    )
    assert d_idle["action_state"] == "SAFETY_HOLD"
    assert d_idle["selected_fire_zone"] == "electrical_room"
    assert d_idle["water_allowed"] is False
    assert d_idle["target_standoff_cell"] is not None
    assert len(d_idle["path"]) >= 2
    assert d_idle["next_command"] is None
    assert d_idle["commands_queue"] == []

    # Moving robot -> next_command "S"
    d_moving = compute_decision(vision, walled_6x6_config, context={"moving": True})
    _assert_decision_contract(d_moving, grid=walled_6x6_grid)
    assert d_moving["action_state"] == "SAFETY_HOLD"
    assert d_moving["next_command"] == "S"
    assert d_moving["commands_queue"] == []

    # Pump accidentally on -> next_command "X"
    d_pump = compute_decision(vision, walled_6x6_config, context={"pump_on": True})
    _assert_decision_contract(d_pump, grid=walled_6x6_grid)
    assert d_pump["action_state"] == "SAFETY_HOLD"
    assert d_pump["next_command"] == "X"
    assert d_pump["commands_queue"] == []


def test_blocked_corridor_forces_reroute(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # Robot at (0, 1) trying to reach food_court fire at (2, 4):
    # Direct East/South-East cells (0, 2), (1, 1), (1, 2) are walls, forcing route down col 0!
    vision = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 4, "conf": 0.92}],
        "robot": {"detected": True, "row": 0, "col": 1, "heading": "E"},
    }
    decision = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(
        decision,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(2, 4)},
    )
    assert decision["action_state"] == "NAVIGATING"
    assert decision["target_standoff_cell"] == [2, 3]
    assert decision["path"] == [
        [0, 1],
        [0, 0],
        [1, 0],
        [2, 0],
        [2, 1],
        [2, 2],
        [2, 3],
    ]


def test_unreachable_fire_enclosed_by_walls(
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg = copy.deepcopy(walled_6x6_config)
    # Enclose top-right corner (0, 5) with walls at (0, 4) and (1, 5); update electrical_room cells.
    cfg["grid"]["walls"][0][4] = 1
    cfg["grid"]["walls"][1][5] = 1
    cfg["zones"]["electrical_room"]["cells"] = [[0, 5]]

    vision = {
        "status": "FIRE",
        "fire_cells": [{"row": 0, "col": 5, "conf": 0.98}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    decision = compute_decision(vision, cfg)
    _assert_decision_contract(decision)
    assert decision["action_state"] == "PLANNING_ERROR"
    assert decision["error_code"] == "NO_REACHABLE_STANDOFF"
    assert decision["water_allowed"] is None
    assert decision["selected_fire_cluster"] is None
    assert decision["target_standoff_cell"] is None
    assert decision["path"] == []
    assert len(decision["unreachable_clusters"]) == 1
    assert decision["unreachable_clusters"][0]["reason"] == "NO_REACHABLE_STANDOFF"


def test_top_priority_unreachable_picks_next_reachable_and_lists_unreachable(
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg = copy.deepcopy(walled_6x6_config)
    cfg["grid"]["walls"][0][4] = 1
    cfg["grid"]["walls"][1][5] = 1
    cfg["zones"]["electrical_room"]["cells"] = [[0, 5]]

    vision = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 0, "col": 5, "conf": 0.99},  # enclosed electrical_room (w=10)
            {"row": 2, "col": 3, "conf": 0.90},  # reachable food_court (w=6)
        ],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    decision = compute_decision(vision, cfg)
    _assert_decision_contract(decision)
    assert decision["action_state"] == "NAVIGATING"
    assert decision["selected_fire_zone"] == "food_court"
    assert len(decision["unreachable_clusters"]) == 1
    assert decision["unreachable_clusters"][0]["cells"] == [[0, 5]]


def test_missing_robot_and_robot_key_absent(
    walled_6x6_config: dict[str, Any],
) -> None:
    # 1. robot.detected == False, stationary vs moving:
    v_missing = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
        "robot": {"detected": False},
    }
    d_still = compute_decision(v_missing, walled_6x6_config)
    _assert_decision_contract(d_still)
    assert d_still["action_state"] == "PLANNING_ERROR"
    assert d_still["error_code"] == "ROBOT_NOT_DETECTED"
    assert d_still["next_command"] is None
    assert d_still["robot_position"] is None
    assert d_still["robot_heading"] is None

    d_moving = compute_decision(
        v_missing,
        walled_6x6_config,
        context={"moving": True},
    )
    _assert_decision_contract(d_moving)
    assert d_moving["action_state"] == "PLANNING_ERROR"
    assert d_moving["error_code"] == "ROBOT_NOT_DETECTED"
    assert d_moving["next_command"] == "S"

    # 2. 'robot' key absent completely:
    v_absent = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
    }
    d_absent = compute_decision(v_absent, walled_6x6_config)
    _assert_decision_contract(d_absent)
    assert d_absent["action_state"] == "PLANNING_ERROR"
    assert d_absent["error_code"] == "ROBOT_NOT_DETECTED"
    assert d_absent["robot_position"] is None


def test_safe_smoke_and_fire_with_empty_fire_cells(
    walled_6x6_config: dict[str, Any],
) -> None:
    robot = {"detected": True, "row": 5, "col": 0, "heading": "N"}

    d_safe = compute_decision(
        {"status": "SAFE", "fire_cells": [], "robot": robot},
        walled_6x6_config,
    )
    _assert_decision_contract(d_safe)
    assert d_safe["action_state"] == "IDLE"
    assert d_safe["next_command"] is None
    assert d_safe["water_allowed"] is None
    assert d_safe["robot_position"] == [5, 0]
    assert d_safe["warnings"] == []

    d_smoke = compute_decision(
        {"status": "SMOKE", "fire_cells": [], "robot": robot},
        walled_6x6_config,
    )
    _assert_decision_contract(d_smoke)
    assert d_smoke["action_state"] == "IDLE"
    assert d_smoke["next_command"] is None
    assert any("SMOKE_ONLY" in w for w in d_smoke["warnings"])

    d_empty_fire = compute_decision(
        {"status": "FIRE", "fire_cells": [], "robot": robot},
        walled_6x6_config,
    )
    _assert_decision_contract(d_empty_fire)
    assert d_empty_fire["action_state"] == "IDLE"
    assert d_empty_fire["next_command"] is None
    assert any("NO_VALID_FIRE_CELLS" in w for w in d_empty_fire["warnings"])


def test_arrival_spraying_wrong_heading_fire_cleared_and_blocked_cells(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # 1. Arrived at standoff (2, 2) AND facing fire (2, 3) [East] -> ARRIVED + "W"
    v_arrived = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": True, "row": 2, "col": 2, "heading": "E"},
    }
    d_arrived = compute_decision(v_arrived, walled_6x6_config)
    _assert_decision_contract(d_arrived, grid=walled_6x6_grid)
    assert d_arrived["action_state"] == "ARRIVED"
    assert d_arrived["next_command"] == "W"
    assert d_arrived["commands_queue"] == []
    assert d_arrived["path"] == [[2, 2]]

    # 2. At standoff (2, 2) but wrong heading ("N") -> NAVIGATING with turn "R" first!
    v_wrong_heading = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": True, "row": 2, "col": 2, "heading": "N"},
    }
    d_turn = compute_decision(v_wrong_heading, walled_6x6_config)
    _assert_decision_contract(d_turn, grid=walled_6x6_grid)
    assert d_turn["action_state"] == "NAVIGATING"
    assert d_turn["next_command"] == "R"
    assert d_turn["commands_queue"] == ["R"]

    # 3. context.pump_on=True while arrived & facing fire -> SPRAYING + next_command None
    d_spraying = compute_decision(
        v_arrived,
        walled_6x6_config,
        context={"pump_on": True, "flame_confirmed": True, "last_ack": "K"},
    )
    _assert_decision_contract(d_spraying, grid=walled_6x6_grid)
    assert d_spraying["action_state"] == "SPRAYING"
    assert d_spraying["next_command"] is None
    assert d_spraying["pump_on"] is True
    assert d_spraying["flame_confirmed"] is True
    assert d_spraying["last_ack"] == "K"

    # 4. Fire cleared while pump_on=True -> COMPLETED + "X"
    v_cleared = {
        "status": "SAFE",
        "fire_cells": [],
        "robot": {"detected": True, "row": 2, "col": 2, "heading": "E"},
    }
    d_completed = compute_decision(
        v_cleared,
        walled_6x6_config,
        context={"pump_on": True, "timestamp": "2026-12-07T06:00:00Z"},
    )
    _assert_decision_contract(d_completed)
    assert d_completed["action_state"] == "COMPLETED"
    assert d_completed["next_command"] == "X"
    assert d_completed["timestamp"] == "2026-12-07T06:00:00Z"

    # 5. context.blocked_cells forces a reroute around (2, 1):
    v_route = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": True, "row": 2, "col": 0, "heading": "E"},
    }
    d_normal = compute_decision(v_route, walled_6x6_config)
    assert d_normal["path"] == [[2, 0], [2, 1], [2, 2]]

    d_rerouted = compute_decision(
        v_route,
        walled_6x6_config,
        context={"blocked_cells": [[2, 1]]},
    )
    _assert_decision_contract(
        d_rerouted,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(2, 3)},
    )
    assert [2, 1] not in d_rerouted["path"]
    assert len(d_rerouted["path"]) > len(d_normal["path"])


def test_approach_when_water_forbidden_and_skip_water_forbidden_flags(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # 1. approach_when_water_forbidden = True:
    cfg_approach = copy.deepcopy(walled_6x6_config)
    cfg_approach["navigation"]["approach_when_water_forbidden"] = True

    # Far from electrical fire (0, 4) -> NAVIGATING with F/L/R (NEVER W), water_allowed False
    v_far = {
        "status": "FIRE",
        "fire_cells": [{"row": 0, "col": 4, "conf": 0.96}],
        "robot": {"detected": True, "row": 2, "col": 3, "heading": "N"},
    }
    d_nav = compute_decision(v_far, cfg_approach)
    _assert_decision_contract(d_nav, grid=walled_6x6_grid)
    assert d_nav["action_state"] == "NAVIGATING"
    assert d_nav["water_allowed"] is False

    # Already at standoff (0, 3) AND facing electrical fire (0, 4) [East] ->
    # stays in SAFETY_HOLD (NOT ARRIVED!) with next_command None!
    v_at_elec = {
        "status": "FIRE",
        "fire_cells": [{"row": 0, "col": 4, "conf": 0.96}],
        "robot": {"detected": True, "row": 0, "col": 3, "heading": "E"},
    }
    d_hold = compute_decision(v_at_elec, cfg_approach)
    _assert_decision_contract(d_hold, grid=walled_6x6_grid)
    assert d_hold["action_state"] == "SAFETY_HOLD"
    assert d_hold["next_command"] is None
    assert d_hold["water_allowed"] is False

    # 2. skip_water_forbidden_if_alternatives = False vs True:
    v_two = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 0, "col": 4, "conf": 0.96},  # electrical_room
            {"row": 2, "col": 3, "conf": 0.91},  # food_court
        ],
        "robot": {"detected": True, "row": 1, "col": 3, "heading": "N"},
    }
    d_skip_off = compute_decision(v_two, walled_6x6_config)
    _assert_decision_contract(d_skip_off, grid=walled_6x6_grid)
    assert d_skip_off["selected_fire_zone"] == "electrical_room"
    assert d_skip_off["action_state"] == "SAFETY_HOLD"

    cfg_skip_on = copy.deepcopy(walled_6x6_config)
    cfg_skip_on["navigation"]["skip_water_forbidden_if_alternatives"] = True
    d_skip_on = compute_decision(v_two, cfg_skip_on)
    _assert_decision_contract(d_skip_on, grid=walled_6x6_grid)
    assert d_skip_on["selected_fire_zone"] == "food_court"
    assert d_skip_on["water_allowed"] is True
    assert len(d_skip_on["fire_clusters"]) == 2


@pytest.mark.parametrize(
    "bad_vision",
    [
        None,
        "FIRE",
        [1, 2, 3],
        42,
        {},
        {"status": "UNKNOWN", "robot": {"detected": False}},
        {"status": 123, "robot": {"detected": False}},
        {"status": "FIRE", "robot": {"detected": False}},  # missing fire_cells
        {"status": "FIRE", "fire_cells": "not_a_list", "robot": {"detected": False}},
        {"status": "SAFE", "fire_cells": "not_a_list", "robot": {"detected": False}},
        {"status": "FIRE", "fire_cells": [], "robot": "not_a_dict"},
        {"status": "FIRE", "fire_cells": [], "robot": None},
        {"status": "FIRE", "fire_cells": [], "robot": {"row": 0, "col": 0}},
        {"status": "FIRE", "fire_cells": [], "robot": {"detected": "yes"}},
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": "5", "col": 0, "heading": "N"},
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": True, "col": 0, "heading": "N"},
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": 5, "col": 0, "heading": "NE"},
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": -1, "col": 0, "heading": "N"},
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": 6, "col": 0, "heading": "N"},
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.9}],
            "robot": {"detected": True, "row": 0, "col": 2, "heading": "N"},  # wall!
        },
    ],
)
def test_invalid_inputs_return_planning_error_invalid_input(
    bad_vision: Any,
    walled_6x6_config: dict[str, Any],
) -> None:
    decision = compute_decision(bad_vision, walled_6x6_config)
    _assert_decision_contract(decision)
    assert decision["action_state"] == "PLANNING_ERROR"
    assert decision["error_code"] == "INVALID_INPUT"
    assert decision["error_message"]
    assert decision["next_command"] is None


def test_fire_on_wall_oob_duplicates_and_robot_on_fire_cell(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    # 1. Fire on wall (0, 2), OOB (-1, 4), and duplicate (2, 3) alongside valid (2, 3):
    v_mixed = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 0, "col": 2, "conf": 0.99},  # wall
            {"row": -1, "col": 4, "conf": 0.99},  # OOB
            {"row": 2, "col": 3, "conf": 0.93},
            {"row": 2, "col": 3, "conf": 0.88},  # duplicate
        ],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    d_mixed = compute_decision(v_mixed, walled_6x6_config)
    _assert_decision_contract(
        d_mixed,
        grid=walled_6x6_grid,
        valid_fire_cells={Cell(2, 3)},
    )
    assert d_mixed["action_state"] == "NAVIGATING"
    assert d_mixed["selected_fire_cluster"]["size"] == 1
    assert any("FIRE_ON_WALL" in w for w in d_mixed["warnings"])
    assert any("FIRE_OUT_OF_BOUNDS" in w for w in d_mixed["warnings"])

    # 2. Robot standing directly on a valid fire cell -> SAFETY_HOLD + "S" + ROBOT_IN_FIRE_CELL
    v_on_fire = {
        "status": "FIRE",
        "fire_cells": [{"row": 5, "col": 0, "conf": 0.95}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    d_on_fire = compute_decision(v_on_fire, walled_6x6_config)
    _assert_decision_contract(d_on_fire)
    assert d_on_fire["action_state"] == "SAFETY_HOLD"
    assert d_on_fire["error_code"] == "ROBOT_IN_FIRE_CELL"
    assert d_on_fire["next_command"] == "S"
    assert d_on_fire["water_allowed"] is False


def test_bad_config_and_translation_internal_error_handling(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    vision = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    d_bad_cfg = compute_decision(vision, {"grid": "broken"})
    _assert_decision_contract(d_bad_cfg)
    assert d_bad_cfg["action_state"] == "PLANNING_ERROR"
    assert d_bad_cfg["error_code"] == "CONFIG_ERROR"

    def boom_translate(*args: Any, **kwargs: Any) -> Any:
        raise TranslationError("synthetic translator failure")

    monkeypatch.setattr(planner_mod, "translate_path", boom_translate)
    d_trans_err = compute_decision(vision, walled_6x6_config)
    _assert_decision_contract(d_trans_err)
    assert d_trans_err["action_state"] == "PLANNING_ERROR"
    assert d_trans_err["error_code"] == "INTERNAL_ERROR"


def test_pump_off_command_x_on_every_planning_error_code(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    valid_vision = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }

    # 1. ROBOT_NOT_DETECTED (pump_on False vs True, including moving=True priority)
    v_no_robot = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 3, "conf": 0.95}],
        "robot": {"detected": False},
    }
    d_rn_off = compute_decision(v_no_robot, walled_6x6_config, {"pump_on": False})
    d_rn_on = compute_decision(
        v_no_robot,
        walled_6x6_config,
        {"pump_on": True, "moving": True},
    )
    assert d_rn_off["error_code"] == "ROBOT_NOT_DETECTED"
    assert d_rn_off["next_command"] is None
    assert d_rn_on["error_code"] == "ROBOT_NOT_DETECTED"
    assert d_rn_on["next_command"] == "X"

    # 2. INVALID_INPUT (pump_on False vs True)
    d_inv_off = compute_decision({"status": "BAD"}, walled_6x6_config, {"pump_on": False})
    d_inv_on = compute_decision({"status": "BAD"}, walled_6x6_config, {"pump_on": True})
    assert d_inv_off["error_code"] == "INVALID_INPUT"
    assert d_inv_off["next_command"] is None
    assert d_inv_on["error_code"] == "INVALID_INPUT"
    assert d_inv_on["next_command"] == "X"

    # 3. NO_REACHABLE_STANDOFF (pump_on False vs True, including moving=True)
    cfg_enclosed = copy.deepcopy(walled_6x6_config)
    cfg_enclosed["grid"]["walls"][0][4] = 1
    cfg_enclosed["grid"]["walls"][1][5] = 1
    cfg_enclosed["zones"]["electrical_room"]["cells"] = [[0, 5]]
    v_enclosed = {
        "status": "FIRE",
        "fire_cells": [{"row": 0, "col": 5, "conf": 0.98}],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    d_nrs_off = compute_decision(v_enclosed, cfg_enclosed, {"pump_on": False})
    d_nrs_on = compute_decision(
        v_enclosed,
        cfg_enclosed,
        {"pump_on": True, "moving": True},
    )
    assert d_nrs_off["error_code"] == "NO_REACHABLE_STANDOFF"
    assert d_nrs_off["next_command"] is None
    assert d_nrs_on["error_code"] == "NO_REACHABLE_STANDOFF"
    assert d_nrs_on["next_command"] == "X"

    # 4. CONFIG_ERROR (pump_on False vs True)
    d_cfg_off = compute_decision(valid_vision, {"grid": "bad"}, {"pump_on": False})
    d_cfg_on = compute_decision(valid_vision, {"grid": "bad"}, {"pump_on": True})
    assert d_cfg_off["error_code"] == "CONFIG_ERROR"
    assert d_cfg_off["next_command"] is None
    assert d_cfg_on["error_code"] == "CONFIG_ERROR"
    assert d_cfg_on["next_command"] == "X"

    # 5. INTERNAL_ERROR (pump_on False vs True, both TranslationError and unexpected Exception)
    def boom_translate(*_a: Any, **_kw: Any) -> Any:
        raise TranslationError("synthetic translation error")

    monkeypatch.setattr(planner_mod, "translate_path", boom_translate)
    d_int_off = compute_decision(valid_vision, walled_6x6_config, {"pump_on": False})
    d_int_on = compute_decision(valid_vision, walled_6x6_config, {"pump_on": True})
    assert d_int_off["error_code"] == "INTERNAL_ERROR"
    assert d_int_off["next_command"] is None
    assert d_int_on["error_code"] == "INTERNAL_ERROR"
    assert d_int_on["next_command"] == "X"

    def boom_runtime(*_a: Any, **_kw: Any) -> Any:
        raise RuntimeError("unexpected bug")

    monkeypatch.setattr(planner_mod, "cluster_fires", boom_runtime)
    d_crash_off = compute_decision(valid_vision, walled_6x6_config, {"pump_on": False})
    d_crash_on = compute_decision(valid_vision, walled_6x6_config, {"pump_on": True})
    assert d_crash_off["error_code"] == "INTERNAL_ERROR"
    assert d_crash_off["next_command"] is None
    assert d_crash_on["error_code"] == "INTERNAL_ERROR"
    assert d_crash_on["next_command"] == "X"


def test_all_four_headings_and_5x5_and_6x6_configs(
    walled_5x5_config: dict[str, Any],
    walled_5x5_grid: Grid,
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    expected_first_cmd = {"N": "F", "E": "L", "S": "R", "W": "R"}
    for heading, expected_cmd in expected_first_cmd.items():
        vision_6 = {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.91}],
            "robot": {"detected": True, "row": 5, "col": 0, "heading": heading},
        }
        d6 = compute_decision(vision_6, walled_6x6_config)
        _assert_decision_contract(
            d6,
            grid=walled_6x6_grid,
            valid_fire_cells={Cell(2, 3)},
        )
        assert d6["action_state"] == "NAVIGATING"
        assert d6["next_command"] == expected_cmd

    vision_5 = {
        "status": "FIRE",
        "fire_cells": [{"row": 2, "col": 2, "conf": 0.92}],
        "robot": {"detected": True, "row": 4, "col": 0, "heading": "N"},
    }
    d5 = compute_decision(vision_5, walled_5x5_config)
    _assert_decision_contract(
        d5,
        grid=walled_5x5_grid,
        valid_fire_cells={Cell(2, 2)},
    )
    assert d5["action_state"] == "NAVIGATING"
    assert d5["selected_fire_zone"] == "food_court"
    assert d5["target_standoff_cell"] == [2, 1]


def test_purity_no_input_mutation_100x_determinism_and_no_io_or_sleep(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    vision = {
        "status": "FIRE",
        "fire_cells": [
            {"row": 2, "col": 3, "conf": 0.94},
            {"row": 0, "col": 4, "conf": 0.88},
        ],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    ctx = {
        "pump_on": False,
        "moving": False,
        "flame_confirmed": False,
        "blocked_cells": [[3, 0]],
        "last_ack": "K",
        "timestamp": "2026-12-07T05:55:00Z",
    }

    vision_before = copy.deepcopy(vision)
    config_before = copy.deepcopy(walled_6x6_config)
    ctx_before = copy.deepcopy(ctx)

    def forbidden_sleep(*_a: Any, **_kw: Any) -> None:
        raise AssertionError("time.sleep must never be called in compute_decision")

    def forbidden_open(*_a: Any, **_kw: Any) -> Any:
        raise AssertionError("builtins.open must never be called when config is provided")

    monkeypatch.setattr(time, "sleep", forbidden_sleep)
    monkeypatch.setattr(builtins, "open", forbidden_open)

    baseline = compute_decision(vision, walled_6x6_config, ctx)
    _assert_decision_contract(baseline)

    for _ in range(100):
        assert compute_decision(vision, walled_6x6_config, ctx) == baseline

    assert vision == vision_before
    assert walled_6x6_config == config_before
    assert ctx == ctx_before


def _random_garbage_value(rng: random.Random, depth: int = 0) -> Any:
    if depth >= 3:
        return rng.choice(
            [
                None,
                True,
                False,
                0,
                -999,
                10**40,
                3.14,
                float("nan"),
                float("inf"),
                "FIRE",
                "SAFE",
                "SMOKE",
                "N",
                "garbage",
                object(),
            ]
        )
    kind = rng.randint(0, 7)
    if kind == 0:
        return rng.choice([None, True, False, -1, 0, 5, 10**50, float("-inf"), "bad"])
    if kind == 1:
        return [_random_garbage_value(rng, depth + 1) for _ in range(rng.randint(0, 5))]
    if kind == 2:
        keys = ["status", "fire_cells", "robot", "detected", "row", "col", "heading", "conf", "junk"]
        return {
            rng.choice(keys): _random_garbage_value(rng, depth + 1)
            for _ in range(rng.randint(0, 6))
        }
    if kind == 3:
        return {
            "status": rng.choice(["SAFE", "SMOKE", "FIRE", "BAD", None, 99]),
            "fire_cells": _random_garbage_value(rng, depth + 1),
            "robot": _random_garbage_value(rng, depth + 1),
        }
    if kind == 4:
        return {
            "status": "FIRE",
            "fire_cells": [
                {
                    "row": rng.choice([-5, 0, 2, 5, 999, True, "2", None]),
                    "col": rng.choice([-1, 0, 3, 6, 10**20, False, None]),
                    "conf": rng.choice([-0.5, 0.0, 0.9, 2.0, float("nan"), "hi"]),
                }
                for _ in range(rng.randint(0, 6))
            ],
            "robot": {
                "detected": rng.choice([True, False, None, 1, "true"]),
                "row": rng.choice([-1, 0, 2, 5, 6, True, "x"]),
                "col": rng.choice([-1, 0, 2, 5, 6, False, None]),
                "heading": rng.choice(["N", "E", "S", "W", "UP", 0, None]),
            },
        }
    if kind == 5:
        return (1, 2, 3)
    if kind == 6:
        return {"nested_set": {1, 2, 3}}
    return object()


def test_fuzz_250_random_garbage_vision_states_never_raises(
    walled_6x6_config: dict[str, Any],
) -> None:
    rng = random.Random(20261207)
    for _ in range(250):
        garbage_vision = _random_garbage_value(rng)
        garbage_ctx = (
            None
            if rng.random() < 0.5
            else _random_garbage_value(rng)
        )
        decision = compute_decision(garbage_vision, walled_6x6_config, garbage_ctx)
        _assert_decision_contract(decision)


def test_property_sweep_across_all_scenarios_poses_and_flags(
    walled_6x6_config: dict[str, Any],
    walled_6x6_grid: Grid,
) -> None:
    fire_sets: list[tuple[str, list[dict[str, Any]]]] = [
        ("SAFE", []),
        ("SMOKE", []),
        ("FIRE", []),
        ("FIRE", [{"row": 2, "col": 3, "conf": 0.95}]),
        (
            "FIRE",
            [
                {"row": 0, "col": 4, "conf": 0.97},
                {"row": 0, "col": 5, "conf": 0.95},
            ],
        ),
        (
            "FIRE",
            [
                {"row": 0, "col": 4, "conf": 0.97},
                {"row": 2, "col": 3, "conf": 0.91},
                {"row": 5, "col": 3, "conf": 0.89},
            ],
        ),
    ]
    sample_poses = [(0, 0), (0, 3), (2, 2), (5, 0), (5, 5)]

    for status, fire_cells in fire_sets:
        valid_fires = {Cell(item["row"], item["col"]) for item in fire_cells}
        for approach_flag in (False, True):
            for skip_flag in (False, True):
                cfg = copy.deepcopy(walled_6x6_config)
                cfg["navigation"]["approach_when_water_forbidden"] = approach_flag
                cfg["navigation"]["skip_water_forbidden_if_alternatives"] = skip_flag
                for row, col in sample_poses:
                    for heading in ("N", "E", "S", "W"):
                        for pump_on in (False, True):
                            vision = {
                                "status": status,
                                "fire_cells": fire_cells,
                                "robot": {
                                    "detected": True,
                                    "row": row,
                                    "col": col,
                                    "heading": heading,
                                },
                            }
                            decision = compute_decision(
                                vision,
                                cfg,
                                context={"pump_on": pump_on},
                            )
                            _assert_decision_contract(
                                decision,
                                grid=walled_6x6_grid,
                                valid_fire_cells=valid_fires,
                            )
