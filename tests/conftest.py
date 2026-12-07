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
