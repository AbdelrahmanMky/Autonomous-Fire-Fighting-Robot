"""Unit and property-style tests for ``navigation/pathfinding.py`` (M2).

All tests use hand-made walled 5x5 and 6x6 grids rather than the all-free
example config. Each scenario has a dedicated test function.
"""

from __future__ import annotations

import pytest

from navigation.grid import Grid, direction_between
from navigation.pathfinding import bfs_distance_map, bfs_path, path_turn_count
from shared.models import Cell, Heading


def test_bfs_straight_line_on_walled_grid(walled_6x6_grid: Grid) -> None:
    # Column 0 is completely free from (5, 0) up to (0, 0).
    path = bfs_path(walled_6x6_grid, (5, 0), (0, 0))
    assert path == [
        Cell(5, 0),
        Cell(4, 0),
        Cell(3, 0),
        Cell(2, 0),
        Cell(1, 0),
        Cell(0, 0),
    ]


def test_bfs_around_walls(walled_6x6_grid: Grid) -> None:
    # (0, 1) to (0, 3): direct E step (0, 2) and (1, 2) are walls!
    path = bfs_path(walled_6x6_grid, (0, 1), (0, 3))
    assert path is not None
    assert path[0] == Cell(0, 1)
    assert path[-1] == Cell(0, 3)
    assert len(path) == 9
    assert all(walled_6x6_grid.is_free(cell) for cell in path)


def test_bfs_shortest_among_multiple_routes() -> None:
    matrix = [
        [0, 0, 0, 0, 0, 0],
        [0, 1, 1, 1, 1, 0],
        [0, 0, 0, 1, 0, 0],
        [1, 1, 0, 1, 0, 1],
        [0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    path = bfs_path(grid, (0, 0), (4, 2))
    assert path == [
        Cell(0, 0),
        Cell(1, 0),
        Cell(2, 0),
        Cell(2, 1),
        Cell(2, 2),
        Cell(3, 2),
        Cell(4, 2),
    ]


def test_bfs_start_equals_goal(walled_6x6_grid: Grid) -> None:
    assert bfs_path(walled_6x6_grid, (2, 2), (2, 2)) == [Cell(2, 2)]
    dist = bfs_distance_map(walled_6x6_grid, (2, 2))
    assert dist[Cell(2, 2)] == 0


def test_bfs_unreachable_enclosed_cell() -> None:
    matrix = [
        [0, 0, 0, 1, 0],
        [0, 1, 0, 1, 1],
        [0, 0, 0, 0, 0],
        [0, 1, 1, 1, 0],
        [0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    assert bfs_path(grid, (0, 0), (0, 4)) is None
    dist = bfs_distance_map(grid, (0, 0))
    assert Cell(0, 4) not in dist


def test_bfs_start_on_wall(walled_6x6_grid: Grid) -> None:
    # (0, 2) is a wall cell on walled_6x6_grid.
    assert walled_6x6_grid.is_wall((0, 2))
    assert bfs_distance_map(walled_6x6_grid, (0, 2)) == {}
    assert bfs_path(walled_6x6_grid, (0, 2), (0, 0)) is None
    assert bfs_path(walled_6x6_grid, (0, 2), (0, 2)) is None


def test_bfs_start_on_fire(walled_6x6_grid: Grid) -> None:
    fires = [Cell(2, 3), Cell(3, 3)]
    assert bfs_distance_map(walled_6x6_grid, (2, 3), fires) == {}
    assert bfs_path(walled_6x6_grid, (2, 3), (0, 0), fires) is None
    assert bfs_path(walled_6x6_grid, (2, 3), (2, 3), fires) is None


def test_bfs_start_out_of_bounds(walled_6x6_grid: Grid) -> None:
    assert bfs_distance_map(walled_6x6_grid, (-1, 0)) == {}
    assert bfs_distance_map(walled_6x6_grid, (0, -1)) == {}
    assert bfs_distance_map(walled_6x6_grid, (6, 2)) == {}
    assert bfs_distance_map(walled_6x6_grid, (2, 6)) == {}
    assert bfs_path(walled_6x6_grid, (-1, 0), (0, 0)) is None
    assert bfs_path(walled_6x6_grid, (0, 6), (0, 0)) is None


def test_bfs_goal_on_fire(walled_6x6_grid: Grid) -> None:
    fires = [Cell(2, 3)]
    assert bfs_path(walled_6x6_grid, (0, 0), (2, 3), fires) is None
    dist = bfs_distance_map(walled_6x6_grid, (0, 0), fires)
    assert Cell(2, 3) not in dist


def test_bfs_goal_on_wall_or_out_of_bounds(walled_6x6_grid: Grid) -> None:
    assert bfs_path(walled_6x6_grid, (0, 0), (0, 2)) is None
    assert bfs_path(walled_6x6_grid, (0, 0), (6, 0)) is None
    assert bfs_path(walled_6x6_grid, (0, 0), (-1, 0)) is None


def test_fire_cells_blocking_corridor_forces_reroute(walled_6x6_grid: Grid) -> None:
    direct = bfs_path(walled_6x6_grid, (2, 0), (2, 4), blocked=[])
    assert direct == [
        Cell(2, 0),
        Cell(2, 1),
        Cell(2, 2),
        Cell(2, 3),
        Cell(2, 4),
    ]

    rerouted = bfs_path(walled_6x6_grid, (2, 0), (2, 4), blocked=[(2, 2)])
    assert rerouted is not None
    assert Cell(2, 2) not in rerouted
    assert len(rerouted) > len(direct)
    assert rerouted[0] == Cell(2, 0)
    assert rerouted[-1] == Cell(2, 4)


def test_bfs_on_5x5_grid(walled_5x5_grid: Grid) -> None:
    path_5x5 = bfs_path(walled_5x5_grid, (0, 0), (0, 4))
    assert path_5x5 == [
        Cell(0, 0),
        Cell(1, 0),
        Cell(2, 0),
        Cell(2, 1),
        Cell(2, 2),
        Cell(1, 2),
        Cell(0, 2),
        Cell(0, 3),
        Cell(0, 4),
    ]
    assert bfs_path(walled_5x5_grid, (0, 0), (5, 0)) is None


def test_bfs_on_6x6_grid_and_boundaries(walled_6x6_grid: Grid) -> None:
    # Traverse from South-West corner (5, 0) to North-East corner (0, 5) along arena borders.
    path_6x6 = bfs_path(walled_6x6_grid, (5, 0), (0, 5))
    assert path_6x6 is not None
    assert path_6x6[0] == Cell(5, 0)
    assert path_6x6[-1] == Cell(0, 5)
    assert bfs_path(walled_6x6_grid, (5, 0), (6, 0)) is None


def test_proof_of_shortest_path_matches_distance_map(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    scenarios = [
        (walled_5x5_grid, Cell(4, 0), [Cell(2, 2)]),
        (walled_5x5_grid, Cell(0, 2), [Cell(2, 3), Cell(4, 1)]),
        (walled_6x6_grid, Cell(5, 0), [Cell(2, 3), Cell(0, 5)]),
        (walled_6x6_grid, Cell(0, 0), [Cell(3, 4), Cell(5, 2)]),
    ]
    for grid, start, fires in scenarios:
        dist_map = bfs_distance_map(grid, start, fires)
        for r in range(grid.size):
            for c in range(grid.size):
                target = Cell(r, c)
                path = bfs_path(grid, start, target, fires)
                if target in dist_map:
                    assert path is not None
                    assert len(path) - 1 == dist_map[target]
                    assert path[0] == start
                    assert path[-1] == target
                else:
                    assert path is None


def test_bfs_determinism_100_runs(walled_6x6_grid: Grid) -> None:
    fires = [Cell(2, 4), Cell(3, 3)]
    baseline_map = bfs_distance_map(walled_6x6_grid, (5, 0), fires)
    baseline_path = bfs_path(walled_6x6_grid, (5, 0), (1, 5), fires)
    assert baseline_path is not None

    for _ in range(100):
        assert bfs_distance_map(walled_6x6_grid, (5, 0), fires) == baseline_map
        assert bfs_path(walled_6x6_grid, (5, 0), (1, 5), fires) == baseline_path


def test_path_turn_count_all_four_headings() -> None:
    for h in Heading:
        assert path_turn_count([], h) == 0
        assert path_turn_count([Cell(2, 2)], h) == 0

    north_step = [Cell(2, 2), Cell(1, 2)]
    assert path_turn_count(north_step, Heading.N) == 0
    assert path_turn_count(north_step, Heading.E) == 1
    assert path_turn_count(north_step, Heading.W) == 1
    assert path_turn_count(north_step, Heading.S) == 2


def test_path_turn_count_straight_90_and_180_cases() -> None:
    east_line = [Cell(2, 0), Cell(2, 1), Cell(2, 2), Cell(2, 3)]
    assert path_turn_count(east_line, "E") == 0  # straight
    assert path_turn_count(east_line, "N") == 1  # single 90° turn
    assert path_turn_count(east_line, "S") == 1  # single 90° turn
    assert path_turn_count(east_line, "W") == 2  # 180° turn counts as 2

    l_path = [Cell(2, 0), Cell(1, 0), Cell(1, 1)]
    assert path_turn_count(l_path, Heading.N) == 1
    assert path_turn_count(l_path, Heading.S) == 3

    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        path_turn_count([Cell(0, 0), Cell(0, 2)], Heading.E)


def test_bfs_safety_invariant_s1_paths_never_touch_walls_fires_or_oob(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    test_cases = [
        (walled_5x5_grid, {Cell(2, 2), Cell(0, 4)}),
        (walled_6x6_grid, {Cell(2, 3), Cell(2, 4), Cell(0, 5), Cell(5, 2)}),
    ]
    for grid, fires in test_cases:
        for sr in range(grid.size):
            for sc in range(grid.size):
                start = Cell(sr, sc)
                for gr in range(grid.size):
                    for gc in range(grid.size):
                        goal = Cell(gr, gc)
                        path = bfs_path(grid, start, goal, fires)
                        if path is None:
                            continue
                        for cell in path:
                            assert grid.in_bounds(cell)
                            assert grid.is_free(cell)
                            assert not grid.is_wall(cell)
                            assert cell not in fires
                        for a, b in zip(path, path[1:]):
                            assert direction_between(a, b) in Heading
