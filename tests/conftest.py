"""Shared test fixtures: shipped example config plus hand-made walled test grids.

Note: ``shared/config.json`` is all free cells (``0``) and labeled
``EXAMPLE_UNAPPROVED``, so M1+ tests rely on the hand-made walled 5x5 and 6x6
fixtures defined below rather than assuming walls in the example file.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from navigation.grid import Grid
from shared.config_loader import load_config

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def config_path() -> Path:
    """Path to the shipped example config.

    The file is labeled EXAMPLE_UNAPPROVED. This fixture does not check
    hardware and does not invent a different map.
    """
    return ROOT / "shared" / "config.json"


@pytest.fixture
def example_config() -> dict[str, Any]:
    """Validated example config.

    Failure behavior: ``ConfigError`` if the shipped file no longer validates.
    """
    return load_config()


@pytest.fixture
def example_walls(example_config: dict[str, Any]) -> list[list[int]]:
    """Wall matrix from the example config (0 free, 1 wall)."""
    return example_config["grid"]["walls"]


@pytest.fixture
def walled_6x6_matrix() -> list[list[int]]:
    """Hand-made 6x6 matrix with internal and border walls (MOCK test data)."""
    return [
        [0, 0, 1, 0, 0, 0],
        [0, 1, 1, 0, 0, 0],
        [0, 0, 0, 0, 0, 1],
        [0, 1, 0, 0, 0, 0],
        [0, 1, 0, 1, 1, 0],
        [0, 0, 0, 0, 0, 0],
    ]


@pytest.fixture
def walled_6x6_zones() -> dict[str, dict[str, Any]]:
    """Test-only zones for ``walled_6x6_matrix`` (electrical touches food_court)."""
    return {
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


@pytest.fixture
def walled_6x6_grid(
    walled_6x6_matrix: list[list[int]],
    walled_6x6_zones: dict[str, dict[str, Any]],
) -> Grid:
    """6x6 ``Grid`` built from plain matrix + zones with real walls."""
    return Grid.from_matrix(walled_6x6_matrix, zones=walled_6x6_zones)


@pytest.fixture
def walled_5x5_matrix() -> list[list[int]]:
    """Hand-made 5x5 matrix with walls (MOCK test data)."""
    return [
        [0, 1, 0, 0, 0],
        [0, 1, 0, 0, 1],
        [0, 0, 0, 0, 0],
        [1, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
    ]


@pytest.fixture
def walled_5x5_zones() -> dict[str, dict[str, Any]]:
    """Test-only zones for ``walled_5x5_matrix``."""
    return {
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
    }


@pytest.fixture
def walled_5x5_grid(
    walled_5x5_matrix: list[list[int]],
    walled_5x5_zones: dict[str, dict[str, Any]],
) -> Grid:
    """5x5 ``Grid`` built from plain matrix + zones with real walls."""
    return Grid.from_matrix(walled_5x5_matrix, zones=walled_5x5_zones)


@pytest.fixture
def walled_6x6_config(
    walled_6x6_matrix: list[list[int]],
    walled_6x6_zones: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    """Complete planner config using the hand-made walled 6x6 grid (MOCK test data)."""
    return {
        "_status": "EXAMPLE_UNAPPROVED - MOCK TEST FIXTURE",
        "grid": {
            "size": 6,
            "cell_cm": 25,
            "walls": walled_6x6_matrix,
        },
        "zones": walled_6x6_zones,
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


@pytest.fixture
def walled_5x5_config(
    walled_5x5_matrix: list[list[int]],
    walled_5x5_zones: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    """Complete planner config using the hand-made walled 5x5 grid (MOCK test data)."""
    return {
        "_status": "EXAMPLE_UNAPPROVED - MOCK TEST FIXTURE",
        "grid": {
            "size": 5,
            "cell_cm": 30,
            "walls": walled_5x5_matrix,
        },
        "zones": walled_5x5_zones,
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
