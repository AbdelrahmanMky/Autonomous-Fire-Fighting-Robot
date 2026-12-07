"""Unit and safety tests for standoff selection and priority scoring (M2).

All tests use hand-made walled 5x5 and 6x6 grids rather than relying on the
all-free example config. Every scenario and tie-breaker is asserted in its own
dedicated test function.
"""

from __future__ import annotations

from typing import Any

import pytest

from navigation import priority as priority_mod
from navigation.clustering import cluster_fires
from navigation.grid import Grid, direction_between
from navigation.pathfinding import bfs_distance_map
from navigation.priority import (
    NO_REACHABLE_STANDOFF_REASON,
    PriorityConfigError,
    load_priority_weights,
    select_target,
)
from shared.config_loader import ConfigError
from shared.models import Cell, FireCluster, Heading


def _cfg(
    *,
    w1: float = 3.0,
    w2: float = 2.0,
    w3: float = 1.0,
    skip_water_forbidden: bool = False,
) -> dict[str, Any]:
    return {
        "priority": {"_status": "EXAMPLE_UNAPPROVED", "w1": w1, "w2": w2, "w3": w3},
        "navigation": {
            "approach_when_water_forbidden": False,
            "skip_water_forbidden_if_alternatives": skip_water_forbidden,
            "min_fire_conf": 0.0,
        },
    }


def test_standoff_nearest_candidate_chosen(walled_6x6_grid: Grid) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3)])
    result = select_target(clusters, walled_6x6_grid, (0, 3), Heading.S, _cfg())

    assert result.selected is not None
    assert result.selected.standoff_cell == Cell(1, 3)
    assert result.selected.distance == 1
    assert result.selected.path == [Cell(0, 3), Cell(1, 3)]


def test_standoff_tie_break_fewer_turns() -> None:
    matrix = [
        [0, 0, 0, 0, 1],
        [0, 0, 0, 0, 1],
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    clusters, _ = cluster_fires(grid, [(1, 2)])

    # Candidates (1, 1) and (2, 2) both have BFS distance 1 from (2, 1):
    # Facing E -> (2, 2) takes 0 turns vs 1 turn for (1, 1).
    res_east = select_target(clusters, grid, (2, 1), Heading.E, _cfg())
    assert res_east.selected is not None
    assert res_east.selected.distance == 1
    assert res_east.selected.turns == 0
    assert res_east.selected.standoff_cell == Cell(2, 2)

    # Facing N -> (1, 1) takes 0 turns vs 1 turn for (2, 2).
    res_north = select_target(clusters, grid, (2, 1), Heading.N, _cfg())
    assert res_north.selected is not None
    assert res_north.selected.distance == 1
    assert res_north.selected.turns == 0
    assert res_north.selected.standoff_cell == Cell(1, 1)


def test_standoff_tie_break_smaller_row() -> None:
    # Vertical fire [(1,2),(2,2),(3,2)] with wall at (2,1). Robot at (2,0) facing E.
    # Candidates (1,1) and (3,1) tie on distance=2 AND turns=2 -> smaller row (1 < 3) wins.
    matrix = [
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    clusters, _ = cluster_fires(grid, [(1, 2), (2, 2), (3, 2)])
    res = select_target(clusters, grid, (2, 0), Heading.E, _cfg())
    assert res.selected is not None
    assert res.selected.distance == 2
    assert res.selected.turns == 2
    assert res.selected.standoff_cell == Cell(1, 1)


def test_standoff_tie_break_smaller_col() -> None:
    # Horizontal fire [(2,1),(2,2),(2,3)] with wall at (1,2). Robot at (0,2) facing S.
    # Candidates (1,1) and (1,3) tie on distance=2, turns=2, AND row=1 -> smaller col (1 < 3) wins.
    matrix = [
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    clusters, _ = cluster_fires(grid, [(2, 1), (2, 2), (2, 3)])
    res = select_target(clusters, grid, (0, 2), Heading.S, _cfg())
    assert res.selected is not None
    assert res.selected.distance == 2
    assert res.selected.turns == 2
    assert res.selected.standoff_cell == Cell(1, 1)


def test_standoff_candidate_blocked_by_walls() -> None:
    # (0, 3) is free and 4-adjacent to fire (1, 3), so it is in candidate_standoff_cells,
    # but walls at (0, 2), (1, 2), (0, 4) plus fire at (1, 3) make (0, 3) unreachable.
    matrix = [
        [0, 0, 1, 0, 1],
        [0, 1, 1, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid = Grid.from_matrix(matrix)
    clusters, _ = cluster_fires(grid, [(1, 3)])
    assert Cell(0, 3) in clusters[0].candidate_standoff_cells

    res = select_target(clusters, grid, (4, 0), Heading.N, _cfg())
    assert res.selected is not None
    assert res.selected.standoff_cell != Cell(0, 3)
    assert res.selected.standoff_cell == Cell(2, 3)


def test_standoff_robot_already_on_standoff_cell_distance_zero(
    walled_6x6_grid: Grid,
) -> None:
    # Fire at (2, 3) on walled_6x6_grid; robot is ALREADY standing on adjacent cell (1, 3).
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3)])
    assert Cell(1, 3) in clusters[0].candidate_standoff_cells

    res = select_target(clusters, walled_6x6_grid, (1, 3), Heading.S, _cfg())
    assert res.selected is not None
    assert res.selected.standoff_cell == Cell(1, 3)
    assert res.selected.distance == 0
    assert res.selected.turns == 0
    assert res.selected.path == [Cell(1, 3)]


def test_single_bfs_distance_map_computed_across_multiple_clusters(
    walled_6x6_grid: Grid,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    call_count = 0
    real_bfs = priority_mod.bfs_distance_map

    def counted_bfs(*args: Any, **kwargs: Any) -> dict[Cell, int]:
        nonlocal call_count
        call_count += 1
        return real_bfs(*args, **kwargs)

    monkeypatch.setattr(priority_mod, "bfs_distance_map", counted_bfs)

    clusters, _ = cluster_fires(walled_6x6_grid, [(0, 4), (2, 3), (5, 2)])
    assert len(clusters) == 3
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, _cfg())
    assert result.selected is not None
    assert call_count == 1


def test_select_target_on_5x5_grid(walled_5x5_grid: Grid) -> None:
    # 5x5 walled grid: food_court fire (w=6, size=2) at (2,2),(2,3) and default fire (w=1, size=1) at (4,4).
    clusters, warnings = cluster_fires(walled_5x5_grid, [(2, 2), (2, 3), (4, 4)])
    assert warnings == []
    assert len(clusters) == 2

    res = select_target(clusters, walled_5x5_grid, (4, 0), Heading.N, _cfg())
    assert res.selected is not None
    assert res.selected.cluster.zone == "food_court"
    assert res.selected.standoff_cell == Cell(2, 1)
    assert res.selected.distance == 3
    assert res.selected.score == 3.0 * 6.0 + 2.0 * 2 - 1.0 * 3


def test_select_target_on_6x6_grid(walled_6x6_grid: Grid) -> None:
    # 6x6 walled grid: food_court fire (w=6, size=2) at (2,3),(2,4); robot at (2,0) facing E.
    clusters, warnings = cluster_fires(walled_6x6_grid, [(2, 3), (2, 4)])
    assert warnings == []
    result = select_target(clusters, walled_6x6_grid, (2, 0), Heading.E, _cfg())

    assert result.selected is not None
    assert result.selected.cluster.id == 0
    assert result.selected.standoff_cell == Cell(2, 2)
    assert result.selected.distance == 2
    assert result.selected.score == 20.0
    assert len(result.ranked) == 1
    assert result.unreachable_clusters == []


def test_robot_enclosed_by_walls_and_fire_distance_map_only_self() -> None:
    # Case 1: Robot at (2, 2) enclosed on all 4 sides by walls; fire at (0, 0).
    # Distance map contains ONLY the robot's own cell {(2, 2): 0}, target is unreachable, no exception.
    walled_box = [
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 1, 0, 1, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid_box = Grid.from_matrix(walled_box)
    clusters_box, _ = cluster_fires(grid_box, [(0, 0)])
    assert bfs_distance_map(grid_box, (2, 2), [Cell(0, 0)]) == {Cell(2, 2): 0}

    res_box = select_target(clusters_box, grid_box, (2, 2), Heading.E, _cfg())
    assert res_box.selected is None
    assert res_box.ranked == []
    assert len(res_box.unreachable_clusters) == 1
    assert res_box.unreachable_clusters[0].reason == NO_REACHABLE_STANDOFF_REASON

    # Case 2: Robot at (2, 2) enclosed by 3 walls + fire at (2, 3):
    # Distance map still contains ONLY {(2, 2): 0}; distant cluster (0, 0) is unreachable,
    # while adjacent fire (2, 3) has (2, 2) itself as a distance-0 standoff.
    walls_plus_fire = [
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 1, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid_wpf = Grid.from_matrix(walls_plus_fire)
    clusters_wpf, _ = cluster_fires(grid_wpf, [(0, 0), (2, 3)])
    all_fires = {cell for cl in clusters_wpf for cell in cl.cells}
    assert bfs_distance_map(grid_wpf, (2, 2), all_fires) == {Cell(2, 2): 0}

    res_wpf = select_target(clusters_wpf, grid_wpf, (2, 2), Heading.E, _cfg())
    assert len(res_wpf.unreachable_clusters) == 1
    assert res_wpf.unreachable_clusters[0].cluster.cells == [Cell(0, 0)]
    assert res_wpf.selected is not None
    assert res_wpf.selected.cluster.cells == [Cell(2, 3)]
    assert res_wpf.selected.distance == 0


def test_priority_zone_weight_beats_distance(walled_6x6_grid: Grid) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(4, 0), (5, 3)])
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, _cfg())
    assert result.selected is not None
    assert result.selected.cluster.zone == "main_exit"
    assert [item.cluster.zone for item in result.ranked] == ["main_exit", "default"]


def test_priority_size_beats_distance(walled_6x6_grid: Grid) -> None:
    clusters, _ = cluster_fires(
        walled_6x6_grid,
        [(4, 0), (5, 4), (5, 5), (4, 5), (3, 5)],
    )
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, _cfg())
    assert result.selected is not None
    assert result.selected.cluster.size == 4
    assert result.selected.score == 8.0


def test_priority_distance_beats_zone_and_size_when_dominant(
    walled_6x6_grid: Grid,
) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(4, 0), (2, 3), (2, 4)])
    cfg = _cfg(w1=1.0, w2=1.0, w3=5.0)
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, cfg)
    assert result.selected is not None
    assert result.selected.cluster.cells == [Cell(4, 0)]


def _symmetric_tie_break_grid() -> Grid:
    matrix = [
        [0, 0, 0, 0, 0, 0],
        [0, 0, 1, 1, 0, 0],
        [0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0],
        [0, 0, 1, 1, 0, 0],
        [0, 0, 0, 0, 0, 0],
    ]
    zones = {
        "zone_w3": {"cells": [[0, 5]], "weight": 3, "water_allowed": True},
        "zone_w2": {"cells": [[5, 4], [5, 5]], "weight": 2, "water_allowed": True},
        "default": {"weight": 1, "water_allowed": True},
    }
    return Grid.from_matrix(matrix, zones=zones)


def test_priority_tie_break_smaller_distance() -> None:
    grid = _symmetric_tie_break_grid()
    clusters, _ = cluster_fires(grid, [(2, 0), (0, 5)])
    res = select_target(
        clusters,
        grid,
        (2, 1),
        Heading.N,
        _cfg(w1=2.5, w2=1.0, w3=1.0),
    )
    assert res.ranked[0].score == res.ranked[1].score == 3.5
    assert res.selected is not None
    assert res.selected.distance == 0
    assert res.selected.cluster.cells == [Cell(2, 0)]


def test_priority_tie_break_larger_size() -> None:
    grid = _symmetric_tie_break_grid()
    clusters, _ = cluster_fires(grid, [(0, 5), (5, 4), (5, 5)])
    res = select_target(
        clusters,
        grid,
        (2, 2),
        Heading.N,
        _cfg(w1=1.0, w2=1.0, w3=1.0),
    )
    assert res.ranked[0].score == res.ranked[1].score == 0.0
    assert res.ranked[0].distance == res.ranked[1].distance == 4
    assert res.selected is not None
    assert res.selected.cluster.size == 2


def test_priority_tie_break_higher_zone_weight() -> None:
    grid = _symmetric_tie_break_grid()
    clusters, _ = cluster_fires(grid, [(5, 0), (0, 5)])
    res = select_target(
        clusters,
        grid,
        (2, 2),
        Heading.N,
        _cfg(w1=0.0, w2=2.0, w3=1.0),
    )
    assert res.ranked[0].score == res.ranked[1].score == -2.0
    assert res.ranked[0].distance == res.ranked[1].distance == 4
    assert res.ranked[0].cluster.size == res.ranked[1].cluster.size == 1
    assert res.selected is not None
    assert res.selected.cluster.cells == [Cell(0, 5)]


def test_priority_tie_break_smallest_first_cell_and_100x_determinism() -> None:
    grid = _symmetric_tie_break_grid()
    clusters, _ = cluster_fires(grid, [(5, 1), (0, 0)])
    baseline = select_target(clusters, grid, (2, 2), Heading.N, _cfg())

    assert baseline.ranked[0].score == baseline.ranked[1].score
    assert baseline.ranked[0].distance == baseline.ranked[1].distance == 3
    assert baseline.selected is not None
    assert baseline.selected.cluster.cells == [Cell(0, 0)]

    for _ in range(100):
        assert select_target(clusters, grid, (2, 2), Heading.N, _cfg()) == baseline


def _enclosed_corner_grid() -> Grid:
    matrix = [
        [0, 0, 0, 1, 0],
        [0, 0, 0, 1, 1],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    zones = {
        "electrical_room": {"cells": [[0, 4]], "weight": 10, "water_allowed": False},
        "food_court": {"cells": [[2, 2]], "weight": 6, "water_allowed": True},
        "default": {"weight": 1, "water_allowed": True},
    }
    return Grid.from_matrix(matrix, zones=zones)


def test_unreachable_cluster_excluded_from_selection_but_listed() -> None:
    grid = _enclosed_corner_grid()
    clusters, _ = cluster_fires(grid, [(0, 4), (2, 2)])
    res = select_target(clusters, grid, (4, 0), Heading.N, _cfg())

    assert res.selected is not None
    assert res.selected.cluster.zone == "food_court"
    assert len(res.ranked) == 1
    assert len(res.unreachable_clusters) == 1
    assert res.unreachable_clusters[0].cluster.cells == [Cell(0, 4)]
    assert res.unreachable_clusters[0].reason == NO_REACHABLE_STANDOFF_REASON


def test_all_clusters_unreachable_returns_none_selected() -> None:
    grid = _enclosed_corner_grid()
    only_enclosed, _ = cluster_fires(grid, [(0, 4)])
    res = select_target(only_enclosed, grid, (4, 0), Heading.N, _cfg())

    assert res.selected is None
    assert res.ranked == []
    assert len(res.unreachable_clusters) == 1
    assert res.unreachable_clusters[0].reason == "NO_REACHABLE_STANDOFF"


def test_empty_cluster_list_returns_none_and_never_raises(
    walled_6x6_grid: Grid,
) -> None:
    res = select_target([], walled_6x6_grid, (5, 0), Heading.N, _cfg())
    assert res.selected is None
    assert res.ranked == []
    assert res.unreachable_clusters == []
    assert res.warnings == []


def test_skip_water_forbidden_flag_off_selects_top_priority(
    walled_6x6_grid: Grid,
) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(0, 4), (2, 3)])
    res_off = select_target(
        clusters,
        walled_6x6_grid,
        (0, 3),
        Heading.S,
        _cfg(skip_water_forbidden=False),
    )
    assert res_off.selected is not None
    assert res_off.selected.cluster.zone == "electrical_room"
    assert res_off.selected.water_allowed is False
    assert len(res_off.ranked) == 2


def test_skip_water_forbidden_flag_on_skips_to_water_allowed_alternative(
    walled_6x6_grid: Grid,
) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(0, 4), (2, 3)])
    res_on = select_target(
        clusters,
        walled_6x6_grid,
        (0, 3),
        Heading.S,
        _cfg(skip_water_forbidden=True),
    )
    assert res_on.selected is not None
    assert res_on.selected.cluster.zone == "food_court"
    assert res_on.selected.water_allowed is True
    assert [item.cluster.zone for item in res_on.ranked] == [
        "electrical_room",
        "food_court",
    ]
    assert any("SKIPPED_WATER_FORBIDDEN" in w for w in res_on.warnings)


def test_skip_water_forbidden_flag_on_keeps_water_forbidden_when_no_alternative(
    walled_6x6_grid: Grid,
) -> None:
    only_elec, _ = cluster_fires(walled_6x6_grid, [(0, 4)])
    res_only_elec = select_target(
        only_elec,
        walled_6x6_grid,
        (0, 3),
        Heading.S,
        _cfg(skip_water_forbidden=True),
    )
    assert res_only_elec.selected is not None
    assert res_only_elec.selected.cluster.zone == "electrical_room"


def test_bad_or_missing_priority_weights_raise_clear_error(
    walled_6x6_grid: Grid,
) -> None:
    with pytest.raises((PriorityConfigError, ConfigError), match="priority"):
        load_priority_weights({})
    with pytest.raises(PriorityConfigError, match=r"priority\.w2"):
        load_priority_weights({"priority": {"w1": 1.0, "w3": 1.0}})
    with pytest.raises(PriorityConfigError, match=r"priority\.w1"):
        load_priority_weights({"priority": {"w1": True, "w2": 2.0, "w3": 1.0}})
    with pytest.raises(PriorityConfigError, match=r"priority\.w3"):
        load_priority_weights({"priority": {"w1": 1.0, "w2": 2.0, "w3": "bad"}})
    with pytest.raises(PriorityConfigError, match=r"priority\.w1"):
        load_priority_weights({"priority": {"w1": float("nan"), "w2": 2.0, "w3": 1.0}})
    with pytest.raises(
        PriorityConfigError,
        match="skip_water_forbidden_if_alternatives",
    ):
        select_target(
            [],
            walled_6x6_grid,
            (0, 0),
            Heading.N,
            {
                "priority": {"w1": 3.0, "w2": 2.0, "w3": 1.0},
                "navigation": {"skip_water_forbidden_if_alternatives": "yes"},
            },
        )


def test_float_rounding_prevents_noise_in_tie_break(walled_6x6_grid: Grid) -> None:
    c1 = FireCluster(
        id=0,
        cells=[Cell(5, 2)],
        size=1,
        zone="default",
        water_allowed=True,
        candidate_standoff_cells=[Cell(5, 1)],
    )
    c0 = FireCluster(
        id=1,
        cells=[Cell(2, 0)],
        size=1,
        zone="default",
        water_allowed=True,
        candidate_standoff_cells=[Cell(3, 0)],
    )
    res = select_target(
        [c1, c0],
        walled_6x6_grid,
        (4, 0),
        Heading.N,
        _cfg(w1=0.1, w2=0.2, w3=0.0),
    )
    assert res.selected is not None
    assert res.selected.score == 0.3
    assert res.selected.cluster == c0


def test_priority_safety_invariant_s1_across_scenarios(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    scenarios = [
        (walled_5x5_grid, [(0, 3), (0, 4), (2, 2), (4, 2)]),
        (walled_6x6_grid, [(0, 4), (1, 4), (2, 3), (2, 4), (5, 3)]),
        (walled_6x6_grid, [(0, 0), (0, 1), (3, 3), (3, 4), (5, 5)]),
    ]
    for grid, raw_fires in scenarios:
        clusters, _ = cluster_fires(grid, raw_fires)
        all_fire_cells = {c for cluster in clusters for c in cluster.cells}

        for r in range(grid.size):
            for c in range(grid.size):
                robot = Cell(r, c)
                for heading in Heading:
                    for skip_flag in (False, True):
                        res = select_target(
                            clusters,
                            grid,
                            robot,
                            heading,
                            _cfg(skip_water_forbidden=skip_flag),
                        )
                        for item in res.ranked:
                            assert item.standoff_cell not in all_fire_cells
                            assert grid.is_free(item.standoff_cell)
                            assert item.path[0] == robot
                            assert item.path[-1] == item.standoff_cell
                            assert len(item.path) - 1 == item.distance
                            for step_cell in item.path:
                                assert grid.in_bounds(step_cell)
                                assert grid.is_free(step_cell)
                                assert not grid.is_wall(step_cell)
                                assert step_cell not in all_fire_cells
                            for prev_c, next_c in zip(item.path, item.path[1:]):
                                assert direction_between(prev_c, next_c) in Heading
