"""Unit tests for ``navigation/grid.py`` (M1)."""

from __future__ import annotations

from typing import Any

import pytest

from navigation.grid import (
    NEIGHBOR_HEADINGS,
    Grid,
    direction_between,
    turn_left,
    turn_right,
)
from shared.models import Cell, Heading, ZoneInfo


def test_build_from_plain_5x5_and_6x6_matrices(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    assert walled_5x5_grid.size == 5
    assert walled_5x5_grid.rows == 5
    assert walled_5x5_grid.cols == 5
    assert walled_5x5_grid.cell_cm == 30

    assert walled_6x6_grid.size == 6
    assert walled_6x6_grid.rows == 6
    assert walled_6x6_grid.cols == 6
    assert walled_6x6_grid.cell_cm == 25


def test_build_from_config_6x6_and_5x5(
    example_config: dict[str, Any],
    walled_5x5_matrix: list[list[int]],
    walled_5x5_zones: dict[str, dict[str, Any]],
) -> None:
    grid_default = Grid.from_config()
    assert grid_default.size == 6
    assert grid_default.cell_cm == 25
    assert grid_default.zone_name((0, 4)) == "electrical_room"
    assert grid_default.zone_for_cell((0, 4)).water_allowed is False

    cfg_5x5 = {
        **example_config,
        "grid": {"size": 5, "cell_cm": 30, "walls": walled_5x5_matrix},
        "zones": walled_5x5_zones,
    }
    grid_5x5 = Grid.from_config(cfg_5x5)
    assert grid_5x5.size == 5
    assert grid_5x5.cell_cm == 30
    assert grid_5x5.is_wall((0, 1)) is True
    assert grid_5x5.is_free((0, 0)) is True
    assert grid_5x5.zone_name((4, 1)) == "main_exit"


def test_plain_matrix_without_zones_defaults_all_cells(
    walled_6x6_matrix: list[list[int]],
) -> None:
    grid = Grid(walled_6x6_matrix)
    assert grid.zone_name((0, 0)) == "default"
    assert grid.zone_for_cell((5, 5)) == ZoneInfo(
        name="default",
        weight=1.0,
        water_allowed=True,
    )


def test_matrix_is_copied_immutably(walled_5x5_matrix: list[list[int]]) -> None:
    grid = Grid.from_matrix(walled_5x5_matrix)
    walled_5x5_matrix[0][0] = 1
    assert grid.is_free((0, 0)) is True
    assert grid.walls[0][0] == 0


def test_in_bounds_corners_and_out_of_bounds(walled_6x6_grid: Grid) -> None:
    for corner in ((0, 0), (0, 5), (5, 0), (5, 5)):
        assert walled_6x6_grid.in_bounds(corner) is True
        assert walled_6x6_grid.in_bounds(Cell(*corner)) is True

    for oob in ((-1, 0), (0, -1), (6, 0), (0, 6), (-2, -3), (6, 6)):
        assert walled_6x6_grid.in_bounds(oob) is False
        assert walled_6x6_grid.is_free(oob) is False
        assert walled_6x6_grid.is_wall(oob) is False


def test_is_free_and_is_wall_on_walled_grid(walled_6x6_grid: Grid) -> None:
    assert walled_6x6_grid.is_free(Cell(0, 0)) is True
    assert walled_6x6_grid.is_wall(Cell(0, 0)) is False

    assert walled_6x6_grid.is_wall(Cell(0, 2)) is True
    assert walled_6x6_grid.is_free(Cell(0, 2)) is False

    assert walled_6x6_grid.is_wall([4, 3]) is True
    assert walled_6x6_grid.is_free([4, 3]) is False


def test_neighbors_fixed_order_nesw_and_wall_filtering(walled_6x6_grid: Grid) -> None:
    assert NEIGHBOR_HEADINGS == (Heading.N, Heading.E, Heading.S, Heading.W)

    # Cell (2, 3) has all 4 orthogonal neighbors free: N=(1,3), E=(2,4), S=(3,3), W=(2,2).
    assert walled_6x6_grid.neighbors(Cell(2, 3)) == [
        Cell(1, 3),
        Cell(2, 4),
        Cell(3, 3),
        Cell(2, 2),
    ]

    # Cell (2, 1): N=(1,1) is wall, E=(2,2) free, S=(3,1) is wall, W=(2,0) free.
    assert walled_6x6_grid.neighbors((2, 1)) == [Cell(2, 2), Cell(2, 0)]
    assert walled_6x6_grid.neighbors((2, 1), free_only=False) == [
        Cell(1, 1),
        Cell(2, 2),
        Cell(3, 1),
        Cell(2, 0),
    ]

    # North-West corner (0, 0): N and W are out of bounds; E=(0,1) and S=(1,0) are free.
    assert walled_6x6_grid.neighbors((0, 0)) == [Cell(0, 1), Cell(1, 0)]

    with pytest.raises(ValueError, match="out-of-bounds"):
        walled_6x6_grid.neighbors((-1, 0))


def test_step_follows_playbook_coordinates() -> None:
    origin = Cell(2, 3)
    assert Grid.step(origin, Heading.N) == Cell(1, 3)
    assert Grid.step(origin, Heading.E) == Cell(2, 4)
    assert Grid.step(origin, Heading.S) == Cell(3, 3)
    assert Grid.step(origin, Heading.W) == Cell(2, 2)

    # String headings also work, and stepping off top-left is unclipped for bounds checks.
    assert Grid.step([0, 0], "N") == Cell(-1, 0)
    assert Grid.step([0, 0], "W") == Cell(0, -1)


def test_turn_left_and_turn_right_all_headings() -> None:
    assert Grid.turn_right(Heading.N) is Heading.E
    assert Grid.turn_right(Heading.E) is Heading.S
    assert Grid.turn_right(Heading.S) is Heading.W
    assert Grid.turn_right(Heading.W) is Heading.N

    assert Grid.turn_left(Heading.N) is Heading.W
    assert Grid.turn_left(Heading.W) is Heading.S
    assert Grid.turn_left(Heading.S) is Heading.E
    assert Grid.turn_left(Heading.E) is Heading.N

    assert turn_left("N") is Heading.W
    assert turn_right("S") is Heading.W

    with pytest.raises(ValueError, match="Invalid heading"):
        Grid.turn_left("NE")


def test_direction_between_orthogonal_and_invalid_pairs() -> None:
    center = Cell(2, 2)
    assert Grid.direction_between(center, Cell(1, 2)) is Heading.N
    assert Grid.direction_between(center, Cell(2, 3)) is Heading.E
    assert Grid.direction_between(center, Cell(3, 2)) is Heading.S
    assert Grid.direction_between(center, Cell(2, 1)) is Heading.W
    assert direction_between([2, 2], [1, 2]) is Heading.N

    # Same cell, diagonal, and 2-step cells must raise ValueError.
    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        Grid.direction_between(center, center)
    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        Grid.direction_between(center, Cell(3, 3))
    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        Grid.direction_between(center, Cell(4, 2))


def test_zone_lookup_named_and_default(walled_6x6_grid: Grid) -> None:
    elec = walled_6x6_grid.zone_for_cell((0, 4))
    assert elec == ZoneInfo(name="electrical_room", weight=10.0, water_allowed=False)
    assert walled_6x6_grid.zone_name((0, 4)) == "electrical_room"
    assert walled_6x6_grid.zone_info("electrical_room") == elec

    food = walled_6x6_grid.zone_for_cell((2, 3))
    assert food == ZoneInfo(name="food_court", weight=6.0, water_allowed=True)

    unassigned = walled_6x6_grid.zone_for_cell((5, 0))
    assert unassigned == ZoneInfo(name="default", weight=1.0, water_allowed=True)

    with pytest.raises(ValueError, match="out-of-bounds"):
        walled_6x6_grid.zone_for_cell((6, 0))
    with pytest.raises(KeyError, match="Unknown zone"):
        walled_6x6_grid.zone_info("nonexistent_zone")


def test_invalid_matrices_and_zones_raise_clear_errors() -> None:
    with pytest.raises(ValueError, match="empty"):
        Grid.from_matrix([])
    with pytest.raises(ValueError, match="square"):
        Grid.from_matrix([[0, 0], [0]])
    with pytest.raises(ValueError, match="0 \\(free\\) or 1 \\(wall\\)"):
        Grid.from_matrix([[0, 2], [0, 0]])
    with pytest.raises(ValueError, match="0 \\(free\\) or 1 \\(wall\\)"):
        Grid.from_matrix([[True, 0], [0, 0]])  # type: ignore[list-item]
    with pytest.raises(TypeError, match="strict integers"):
        Grid.from_matrix([[0, 0], [0, 0]]).in_bounds((True, 0))
    with pytest.raises(ValueError, match="lies on a wall"):
        Grid.from_matrix(
            [[0, 1], [0, 0]],
            zones={
                "bad": {"cells": [[0, 1]], "weight": 5, "water_allowed": True},
                "default": {"weight": 1, "water_allowed": True},
            },
        )
    with pytest.raises(ValueError, match="must be 5 or 6"):
        Grid.from_config(
            {
                "grid": {"size": 4, "cell_cm": 25, "walls": [[0] * 4 for _ in range(4)]},
                "zones": {"default": {"weight": 1, "water_allowed": True}},
            }
        )
