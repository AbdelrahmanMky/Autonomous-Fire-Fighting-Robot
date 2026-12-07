"""Named mock simulation scenarios for standalone testing and Simulation Mode (M6).

Every scenario in this module is **MOCK DATA** built on hand-made walled grids
(never the shipped all-free example config) with ``"_status": "EXAMPLE_UNAPPROVED"``
and a description starting with ``"MOCK DATA:"``. None of these maps, zones, or
weights represent official mall data.
"""

from __future__ import annotations

from collections.abc import Callable
import copy
from dataclasses import dataclass
from typing import Any

from navigation.command_translator import RobotPose
from shared.config_loader import validate_config
from shared.models import Cell, Heading
from simulation.world import DEFAULT_SPRAY_TICKS_TO_EXTINGUISH, SimulatedWorld


@dataclass(frozen=True)
class ExpectedFirstDecision:
    """Documented expected output of ``compute_decision`` on a scenario's first frame."""

    action_state: str
    selected_fire_zone: str | None
    water_allowed: bool | None
    expects_movement_command: bool


@dataclass(frozen=True)
class Scenario:
    """Self-contained mock scenario definition for unit, CLI, and E2E testing."""

    name: str
    description: str
    config: dict[str, Any]
    fires: tuple[Cell, ...]
    robot_pose: RobotPose
    expected: ExpectedFirstDecision
    robot_visible: bool = True
    hidden_obstacles: tuple[Cell, ...] = ()
    smoke: bool = False
    step_sequence: tuple[dict[str, Any], ...] | None = None

    def build_world(
        self,
        *,
        spray_ticks_to_extinguish: int = DEFAULT_SPRAY_TICKS_TO_EXTINGUISH,
    ) -> SimulatedWorld:
        """Instantiate a fresh ``SimulatedWorld`` from this scenario's definition.

        Inputs:
            spray_ticks_to_extinguish: spray ticks needed per fire cell (default 2).
        Outputs:
            Configured ``SimulatedWorld`` ready for ``MockVisionProvider`` and
            ``MockArduinoTransport``.
        Failure behavior:
            Propagates ``ValueError`` if ``spray_ticks_to_extinguish <= 0``.
        """
        return SimulatedWorld(
            self.config["grid"]["walls"],
            zones=self.config["zones"],
            fires=self.fires,
            robot_cell=self.robot_pose.cell,
            robot_heading=self.robot_pose.heading,
            robot_visible=self.robot_visible,
            hidden_obstacles=self.hidden_obstacles,
            spray_ticks_to_extinguish=spray_ticks_to_extinguish,
            smoke=self.smoke,
        )


def _base_walled_6x6_config(
    *,
    walls_override: list[list[int]] | None = None,
    zones_override: dict[str, dict[str, Any]] | None = None,
) -> dict[str, Any]:
    walls = (
        copy.deepcopy(walls_override)
        if walls_override is not None
        else [
            [0, 0, 1, 0, 0, 0],
            [0, 1, 1, 0, 0, 0],
            [0, 0, 0, 0, 0, 1],
            [0, 1, 0, 0, 0, 0],
            [0, 1, 0, 1, 1, 0],
            [0, 0, 0, 0, 0, 0],
        ]
    )
    zones = (
        copy.deepcopy(zones_override)
        if zones_override is not None
        else {
            "electrical_room": {
                "cells": [[0, 4], [0, 5], [1, 4], [1, 5]],
                "weight": 10,
                "water_allowed": False,
            },
            "food_court": {
                "cells": [[2, 3], [2, 4], [3, 3], [3, 4]],
                "weight": 6,
                "water_allowed": True,
            },
            "main_exit": {
                "cells": [[5, 2], [5, 3]],
                "weight": 8,
                "water_allowed": True,
            },
            "default": {
                "weight": 1,
                "water_allowed": True,
            },
        }
    )
    raw = {
        "_status": "EXAMPLE_UNAPPROVED - MOCK SCENARIO DATA",
        "grid": {
            "size": 6,
            "cell_cm": 25,
            "walls": walls,
        },
        "zones": zones,
        "priority": {
            "_status": "EXAMPLE_UNAPPROVED",
            "w1": 3.0,
            "w2": 2.0,
            "w3": 1.0,
        },
        "navigation": {
            "approach_when_water_forbidden": False,
            "skip_water_forbidden_if_alternatives": False,
            "min_fire_conf": 0.0,
        },
        "controller": {
            "settle_time_s": 0.5,
            "robot_lost_grace_frames": 3,
            "max_obstacle_replans": 3,
            "tick_interval_s": 0.5,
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
    return validate_config(raw)


def _base_walled_5x5_config() -> dict[str, Any]:
    raw = {
        "_status": "EXAMPLE_UNAPPROVED - MOCK 5X5 SCENARIO DATA",
        "grid": {
            "size": 5,
            "cell_cm": 30,
            "walls": [
                [0, 1, 0, 0, 0],
                [0, 1, 0, 0, 1],
                [0, 0, 0, 0, 0],
                [1, 0, 1, 0, 0],
                [0, 0, 0, 0, 0],
            ],
        },
        "zones": {
            "electrical_room": {
                "cells": [[0, 3], [0, 4]],
                "weight": 10,
                "water_allowed": False,
            },
            "food_court": {
                "cells": [[2, 2], [2, 3]],
                "weight": 6,
                "water_allowed": True,
            },
            "main_exit": {
                "cells": [[4, 1], [4, 2]],
                "weight": 8,
                "water_allowed": True,
            },
            "default": {
                "weight": 1,
                "water_allowed": True,
            },
        },
        "priority": {
            "_status": "EXAMPLE_UNAPPROVED",
            "w1": 3.0,
            "w2": 2.0,
            "w3": 1.0,
        },
        "navigation": {
            "approach_when_water_forbidden": False,
            "skip_water_forbidden_if_alternatives": False,
            "min_fire_conf": 0.0,
        },
        "controller": {
            "settle_time_s": 0.5,
            "robot_lost_grace_frames": 3,
            "max_obstacle_replans": 3,
            "tick_interval_s": 0.5,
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
        "vision": {"source": "mock", "scenario": "five_by_five_grid"},
        "output": {
            "state_path": "shared/state.json",
            "mirror_path": "outputs/navigation_state.json",
        },
    }
    return validate_config(raw)


def _scenario_one_fire() -> Scenario:
    return Scenario(
        name="one_fire",
        description="MOCK DATA: single food-court fire at [2, 3] on a walled 6x6 grid.",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_two_separate_fires() -> Scenario:
    return Scenario(
        name="two_separate_fires",
        description="MOCK DATA: two separate fires ([4, 0] default vs [2, 3] food_court); higher-priority food_court wins.",
        config=_base_walled_6x6_config(),
        fires=(Cell(4, 0), Cell(2, 3)),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_large_cluster() -> Scenario:
    return Scenario(
        name="large_cluster",
        description="MOCK DATA: 3-cell connected L-shaped fire cluster in food_court ([2,3], [2,4], [3,3]).",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3), Cell(2, 4), Cell(3, 3)),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_electrical_room_fire() -> Scenario:
    return Scenario(
        name="electrical_room_fire",
        description="MOCK DATA: fire in electrical_room ([0, 4], [0, 5]) where water_allowed is false -> SAFETY_HOLD, never W.",
        config=_base_walled_6x6_config(),
        fires=(Cell(0, 4), Cell(0, 5)),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="SAFETY_HOLD",
            selected_fire_zone="electrical_room",
            water_allowed=False,
            expects_movement_command=False,
        ),
    )


def _scenario_blocked_corridor() -> Scenario:
    return Scenario(
        name="blocked_corridor",
        description="MOCK DATA: robot at [0, 1] blocked eastward by walls at [0, 2], [1, 1], [1, 2]; reroutes via column 0.",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 4),),
        robot_pose=RobotPose(Cell(0, 1), Heading.E),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_unreachable_fire() -> Scenario:
    walls = [
        [0, 0, 1, 0, 1, 0],
        [0, 1, 1, 0, 1, 1],
        [0, 0, 0, 0, 0, 1],
        [0, 1, 0, 0, 0, 0],
        [0, 1, 0, 1, 1, 0],
        [0, 0, 0, 0, 0, 0],
    ]
    zones = {
        "electrical_room": {
            "cells": [[0, 5]],
            "weight": 10,
            "water_allowed": False,
        },
        "food_court": {
            "cells": [[2, 3], [2, 4], [3, 3], [3, 4]],
            "weight": 6,
            "water_allowed": True,
        },
        "main_exit": {
            "cells": [[5, 2], [5, 3]],
            "weight": 8,
            "water_allowed": True,
        },
        "default": {"weight": 1, "water_allowed": True},
    }
    return Scenario(
        name="unreachable_fire",
        description="MOCK DATA: fire at [0, 5] completely enclosed by walls -> PLANNING_ERROR (NO_REACHABLE_STANDOFF).",
        config=_base_walled_6x6_config(walls_override=walls, zones_override=zones),
        fires=(Cell(0, 5),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="PLANNING_ERROR",
            selected_fire_zone=None,
            water_allowed=None,
            expects_movement_command=False,
        ),
    )


def _scenario_missing_robot() -> Scenario:
    return Scenario(
        name="missing_robot",
        description="MOCK DATA: active fire with ArUco robot marker not detected -> PLANNING_ERROR (ROBOT_NOT_DETECTED).",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        robot_visible=False,
        expected=ExpectedFirstDecision(
            action_state="PLANNING_ERROR",
            selected_fire_zone=None,
            water_allowed=None,
            expects_movement_command=False,
        ),
    )


def _scenario_no_fire() -> Scenario:
    return Scenario(
        name="no_fire",
        description="MOCK DATA: arena is SAFE with zero active fire cells -> IDLE.",
        config=_base_walled_6x6_config(),
        fires=(),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="IDLE",
            selected_fire_zone=None,
            water_allowed=None,
            expects_movement_command=False,
        ),
    )


def _scenario_different_zone_weights() -> Scenario:
    return Scenario(
        name="different_zone_weights",
        description="MOCK DATA: fires in food_court ([2, 3], w=6) and main_exit ([5, 3], w=8); higher-weight main_exit wins.",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3), Cell(5, 3)),
        robot_pose=RobotPose(Cell(3, 0), Heading.E),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="main_exit",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_smoke_only() -> Scenario:
    return Scenario(
        name="smoke_only",
        description="MOCK DATA: SMOKE status without confirmed fire cells -> IDLE with SMOKE_ONLY warning.",
        config=_base_walled_6x6_config(),
        fires=(),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        smoke=True,
        expected=ExpectedFirstDecision(
            action_state="IDLE",
            selected_fire_zone=None,
            water_allowed=None,
            expects_movement_command=False,
        ),
    )


def _scenario_fire_on_wall_invalid() -> Scenario:
    return Scenario(
        name="fire_on_wall_invalid",
        description="MOCK DATA: reported fire cell at [0, 2] lies on a wall; dropped with warning -> IDLE.",
        config=_base_walled_6x6_config(),
        fires=(Cell(0, 2),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="IDLE",
            selected_fire_zone=None,
            water_allowed=None,
            expects_movement_command=False,
        ),
    )


def _scenario_robot_on_fire_cell() -> Scenario:
    return Scenario(
        name="robot_on_fire_cell",
        description="MOCK DATA: robot pose [5, 0] coincides with an active fire cell -> emergency SAFETY_HOLD + S.",
        config=_base_walled_6x6_config(),
        fires=(Cell(5, 0),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="SAFETY_HOLD",
            selected_fire_zone=None,
            water_allowed=False,
            expects_movement_command=False,
        ),
    )


def _scenario_fire_clears_mid_run() -> Scenario:
    sequence = (
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
            "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
            "_mock": True,
        },
        {
            "status": "FIRE",
            "fire_cells": [{"row": 2, "col": 3, "conf": 0.94}],
            "robot": {"detected": True, "row": 4, "col": 0, "heading": "N"},
            "_mock": True,
        },
        {
            "status": "SAFE",
            "fire_cells": [],
            "robot": {"detected": True, "row": 3, "col": 0, "heading": "N"},
            "_mock": True,
        },
    )
    return Scenario(
        name="fire_clears_mid_run",
        description="MOCK DATA: fire at [2, 3] initially dispatches NAVIGATING, then extinguishes mid-approach.",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
        step_sequence=sequence,
    )


def _scenario_obstacle_mid_path() -> Scenario:
    return Scenario(
        name="obstacle_mid_path",
        description="MOCK DATA: hidden physical obstacle at [4, 0] blocks the robot's initial forward corridor step.",
        config=_base_walled_6x6_config(),
        fires=(Cell(2, 3),),
        robot_pose=RobotPose(Cell(5, 0), Heading.N),
        hidden_obstacles=(Cell(4, 0),),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


def _scenario_five_by_five_grid() -> Scenario:
    return Scenario(
        name="five_by_five_grid",
        description="MOCK DATA: 5x5 (30 cm cells) walled arena with food_court fire at [2, 2].",
        config=_base_walled_5x5_config(),
        fires=(Cell(2, 2),),
        robot_pose=RobotPose(Cell(4, 0), Heading.N),
        expected=ExpectedFirstDecision(
            action_state="NAVIGATING",
            selected_fire_zone="food_court",
            water_allowed=True,
            expects_movement_command=True,
        ),
    )


_SCENARIO_BUILDERS: dict[str, Callable[[], Scenario]] = {
    "one_fire": _scenario_one_fire,
    "two_separate_fires": _scenario_two_separate_fires,
    "large_cluster": _scenario_large_cluster,
    "electrical_room_fire": _scenario_electrical_room_fire,
    "blocked_corridor": _scenario_blocked_corridor,
    "unreachable_fire": _scenario_unreachable_fire,
    "missing_robot": _scenario_missing_robot,
    "no_fire": _scenario_no_fire,
    "different_zone_weights": _scenario_different_zone_weights,
    "smoke_only": _scenario_smoke_only,
    "fire_on_wall_invalid": _scenario_fire_on_wall_invalid,
    "robot_on_fire_cell": _scenario_robot_on_fire_cell,
    "fire_clears_mid_run": _scenario_fire_clears_mid_run,
    "obstacle_mid_path": _scenario_obstacle_mid_path,
    "five_by_five_grid": _scenario_five_by_five_grid,
}


def list_scenarios() -> list[str]:
    """Return all registered mock scenario names in canonical order.

    Inputs: none.
    Outputs: new list of scenario name strings.
    Failure behavior: none.
    """
    return list(_SCENARIO_BUILDERS.keys())


def get_scenario(name: str) -> Scenario:
    """Build and return a fresh ``Scenario`` by name.

    Inputs:
        name: registered scenario identifier (see ``list_scenarios()``).
    Outputs:
        Fresh ``Scenario`` instance with an isolated validated config.
    Failure behavior:
        ``ValueError`` naming ``name`` and listing every valid scenario name.
    """
    if not isinstance(name, str) or name not in _SCENARIO_BUILDERS:
        valid = ", ".join(list_scenarios())
        raise ValueError(
            f"Unknown scenario {name!r}. Valid scenarios are: {valid}"
        )
    return _SCENARIO_BUILDERS[name]()
