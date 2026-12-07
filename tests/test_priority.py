"""Unit and safety tests for standoff selection and priority scoring (M2).

All tests use hand-made walled 5x5 and 6x6 grids rather than relying on the
all-free example config.
"""

from __future__ import annotations

from typing import Any

import pytest

from navigation.clustering import cluster_fires
from navigation.grid import Grid, direction_between
from navigation import priority as priority_mod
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
    # Fire at (2, 3); robot at (0, 3) facing S -> nearest standoff is (1, 3) at dist 1.
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3)])
    result = select_target(clusters, walled_6x6_grid, (0, 3), Heading.S, _cfg())

    assert result.selected is not None
    assert result.selected.standoff_cell == Cell(1, 3)
    assert result.selected.distance == 1
    assert result.selected.path == [Cell(0, 3), Cell(1, 3)]


def test_standoff_tie_breaks_turns_then_row_then_col() -> None:
    # 1. Turn-count tie-break:
    # Fire at (1, 2) on a 5x5 walled grid. Robot at (2, 1).
    # Candidate standoffs (1, 1) and (2, 2) BOTH have BFS distance = 1:
    # - Facing E: (2, 2) requires 0 turns; (1, 1) requires 1 turn -> (2, 2) wins (even though row 2 > row 1)!
    # - Facing N: (1, 1) requires 0 turns; (2, 2) requires 1 turn -> (1, 1) wins!
    matrix_turns = [
        [0, 0, 0, 0, 1],
        [0, 0, 0, 0, 1],
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid_turns = Grid.from_matrix(matrix_turns)
    clusters_turns, _ = cluster_fires(grid_turns, [(1, 2)])

    res_east = select_target(clusters_turns, grid_turns, (2, 1), Heading.E, _cfg())
    assert res_east.selected is not None
    assert res_east.selected.standoff_cell == Cell(2, 2)
    assert res_east.selected.turns == 0

    res_north = select_target(clusters_turns, grid_turns, (2, 1), Heading.N, _cfg())
    assert res_north.selected is not None
    assert res_north.selected.standoff_cell == Cell(1, 1)
    assert res_north.selected.turns == 0

    # 2. Row tie-break (equal distance AND equal turns -> smaller row wins):
    # Vertical fire [(1,2),(2,2),(3,2)] with wall at (2,1). Robot at (2,0) facing E.
    # Candidates (1,1) and (3,1) both have dist=2 and turns=2 -> (1,1) wins (row 1 < row 3).
    matrix_row = [
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid_row = Grid.from_matrix(matrix_row)
    clusters_row, _ = cluster_fires(grid_row, [(1, 2), (2, 2), (3, 2)])
    res_row = select_target(clusters_row, grid_row, (2, 0), Heading.E, _cfg())
    assert res_row.selected is not None
    assert res_row.selected.distance == 2
    assert res_row.selected.turns == 2
    assert res_row.selected.standoff_cell == Cell(1, 1)

    # 3. Col tie-break (equal distance, equal turns, AND equal row -> smaller col wins):
    # Horizontal fire [(2,1),(2,2),(2,3)] with wall at (1,2). Robot at (0,2) facing S.
    # Candidates (1,1) and (1,3) both have dist=2, turns=2, row=1 -> (1,1) wins (col 1 < col 3).
    matrix_col = [
        [0, 0, 0, 0, 0],
        [0, 0, 1, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    grid_col = Grid.from_matrix(matrix_col)
    clusters_col, _ = cluster_fires(grid_col, [(2, 1), (2, 2), (2, 3)])
    res_col = select_target(clusters_col, grid_col, (0, 2), Heading.S, _cfg())
    assert res_col.selected is not None
    assert res_col.selected.distance == 2
    assert res_col.selected.turns == 2
    assert res_col.selected.standoff_cell == Cell(1, 1)


def test_standoff_candidate_blocked_by_walls_and_robot_already_on_standoff(
    walled_6x6_grid: Grid,
) -> None:
    # Enclosed standoff test: free cell (0, 1) is adjacent to fire (0, 0),
    # if we wall off (1, 0), only (0, 1) is adjacent; if we instead wall off
    # access to one side, unreachable candidate is discarded in favor of reachable one.
    matrix = [
        [0, 0, 1, 0, 0],
        [0, 1, 1, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    # Fire at (1, 3): candidates are (0,3), (1,4), (2,3).
    # Now isolate (0, 3) by putting a wall at (0, 4) and fire at (1, 3) -> (0, 3) is trapped!
    matrix[0][4] = 1
    grid = Grid.from_matrix(matrix)
    clusters, _ = cluster_fires(grid, [(1, 3)])
    assert Cell(0, 3) in clusters[0].candidate_standoff_cells

    res = select_target(clusters, grid, (4, 0), Heading.N, _cfg())
    assert res.selected is not None
    assert res.selected.standoff_cell != Cell(0, 3)
    assert res.selected.standoff_cell == Cell(2, 3)

    # Robot ALREADY on a standoff cell -> distance == 0, path == [robot_cell]!
    res_on_standoff = select_target(
        clusters,
        walled_6x6_grid,
        (2, 3),
        Heading.N,
        _cfg(),
    )
    assert res_on_standoff.selected is not None
    assert res_on_standoff.selected.distance == 0
    assert res_on_standoff.selected.path == [Cell(2, 3)]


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


def test_priority_single_cluster_score_calculation(walled_6x6_grid: Grid) -> None:
    # Fire of size 2 in food_court (weight=6) at (2,3),(2,4); robot at (2,0) facing E.
    # Nearest standoff is (2, 2) at distance 2.
    # Score = 3.0*6 + 2.0*2 - 1.0*2 = 18 + 4 - 2 = 20.0
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3), (2, 4)])
    result = select_target(clusters, walled_6x6_grid, (2, 0), Heading.E, _cfg())
    assert result.selected is not None
    assert result.selected.cluster.id == 0
    assert result.selected.standoff_cell == Cell(2, 2)
    assert result.selected.distance == 2
    assert result.selected.score == 20.0
    assert len(result.ranked) == 1
    assert result.unreachable_clusters == []


def test_priority_zone_weight_beats_distance(walled_6x6_grid: Grid) -> None:
    # Robot at (5, 0) facing N:
    # - Near default-zone fire at (4, 0) (zone=default, w=1, size=1, standoff=(5,0), dist=0):
    #   score = 3*1 + 2*1 - 1*0 = 5.0
    # - Farther main_exit fire at (5, 3) (zone=main_exit, w=8, size=1, standoff=(5,2), dist=2):
    #   score = 3*8 + 2*1 - 1*2 = 24.0 -> main_exit wins!
    clusters, _ = cluster_fires(walled_6x6_grid, [(4, 0), (5, 3)])
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, _cfg())
    assert result.selected is not None
    assert result.selected.cluster.zone == "main_exit"
    assert [item.cluster.zone for item in result.ranked] == ["main_exit", "default"]


def test_priority_size_beats_distance(walled_6x6_grid: Grid) -> None:
    # Both fires in default zone (weight=1), w1=3, w2=2, w3=1.
    # Robot at (5, 0) facing N:
    # - Cluster A: 1 cell at (4, 0) -> standoff (5, 0), dist=0 -> score = 3 + 2 - 0 = 5.0
    # - Cluster B: 4 cells [(0,0),(0,1),(1,0),(2,0)]? Let's place 4 default cells at
    #   [(3,5),(2,2)]? Even cleaner: [(5,4),(5,5),(4,5),(3,5)] (4 connected default cells!),
    #   standoff (5,3) at dist=3 -> score = 3*1 + 2*4 - 1*3 = 8.0 > 5.0!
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
    # With high distance penalty w3=5.0 (w1=1.0, w2=1.0):
    # Robot at (5, 0):
    # - Default fire at (4, 0): w=1, size=1, dist=0 -> score = 1 + 1 - 0 = 2.0
    # - Food court fire of size 2 at (2, 3),(2, 4): w=6, size=2, dist=5 -> score = 6 + 2 - 25 = -17.0
    clusters, _ = cluster_fires(walled_6x6_grid, [(4, 0), (2, 3), (2, 4)])
    cfg = _cfg(w1=1.0, w2=1.0, w3=5.0)
    result = select_target(clusters, walled_6x6_grid, (5, 0), Heading.N, cfg)
    assert result.selected is not None
    assert result.selected.cluster.cells == [Cell(4, 0)]


def test_priority_deterministic_tie_breakers() -> None:
    # Hand-made 6x6 walled symmetric layout for testing every tie-break level.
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
    grid = Grid.from_matrix(matrix, zones=zones)

    # Tie-break A: equal score -> smaller distance wins!
    # w1=1, w2=1, w3=1. Robot at (2, 0).
    # - Near fire [(2, 2)] (default w=1, size=1, standoff=(2,1), dist=1) -> score = 1 + 1 - 1 = 1.0
    # - Farther bigger fire [(5, 4), (5, 5)] (zone_w2 w=2, size=2, standoff=(5,3), dist=6) ->
    #   let's check exact distance: (2,0)->(3,0)->(4,0)->(5,0)->(5,1)->(5,2)->(5,3) = 6;
    #   or via (3,3)->(3,4)->(4,4)? (4,3) is wall, (4,4) is free! (2,0)->(2,1)->(2,2? fire!)->(3,1)->(3,2)->(3,3)->(3,4)->(4,4) = 6 ->(5,4 fire) -> standoff (4,4) has dist:
    #   (2,0)->(2,1)->(3,1)->(3,2)->(3,3)->(3,4)->(4,4) = 6!
    #   With w1=3, w2=1, w3=1: zone_w2 score = 3*2 + 1*2 - 6 = 2.0; near fire [(0,0),(1,0)]...
    # Even simpler: construct two clusters with exact known distances on grid!
    # Robot at (3, 0):
    # Cluster 0 at (2, 0): default (w=1), size=1, standoff=(3,0), dist=0 -> score (w1=1,w2=1,w3=1) = 2.0
    # Cluster 1 at (0, 5): zone_w3 (w=3), size=1, standoff=(0,4), dist=7:
    # (3,0)->(2,0 blocked)->(3,1)->(2,1)->(1,1)->(0,1)->(0,2)->(0,3)->(0,4) = 7?
    # Let's check with w1=3, w2=1, w3=1:
    # Cluster 0: score = 3*1 + 1*1 - 1*0 = 4.0 (dist=0)
    # Cluster 1: if dist=6 -> score = 3*3 + 1*1 - 1*6 = 4.0!
    # Let's place robot at (2, 1) (so dist to (0, 4) is (2,1)->(1,1)->(0,1)->(0,2)->(0,3)->(0,4) = 5,
    # and with w1=2.5 -> 2.5*3 + 1 - 5 = 3.5 vs 2.5*1 + 1 - 0 = 3.5!).
    c_near_vs_far, _ = cluster_fires(grid, [(2, 0), (0, 5)])
    res_dist_tie = select_target(
        c_near_vs_far,
        grid,
        (2, 1),
        Heading.N,
        _cfg(w1=2.5, w2=1.0, w3=1.0),
    )
    assert res_dist_tie.ranked[0].score == res_dist_tie.ranked[1].score == 3.5
    assert res_dist_tie.selected is not None
    assert res_dist_tie.selected.distance == 0
    assert res_dist_tie.selected.cluster.cells == [Cell(2, 0)]

    # Tie-break B: equal score AND equal distance -> larger size wins!
    # Robot at (2, 2).
    # - Cluster at (0, 5): w=3, size=1; standoff (1, 5) has dist: (2,2)->(2,3)->(2,4)->(1,4)->(1,5) = 4.
    # - Cluster at (5, 4),(5, 5): w=2, size=2; standoff (4, 4) has dist: (2,2)->(3,2)->(3,3)->(3,4)->(4,4) = 4.
    # Set w1=1.0, w2=1.0, w3=1.0:
    # - (0, 5): score = 1*3 + 1*1 - 4 = 0.0, dist=4, size=1
    # - (5, 4),(5, 5): score = 1*2 + 1*2 - 4 = 0.0, dist=4, size=2 -> WINS by larger size!
    c_size_tie, _ = cluster_fires(grid, [(0, 5), (5, 4), (5, 5)])
    res_size_tie = select_target(
        c_size_tie,
        grid,
        (2, 2),
        Heading.N,
        _cfg(w1=1.0, w2=1.0, w3=1.0),
    )
    assert res_size_tie.ranked[0].score == res_size_tie.ranked[1].score == 0.0
    assert res_size_tie.ranked[0].distance == res_size_tie.ranked[1].distance == 4
    assert res_size_tie.selected is not None
    assert res_size_tie.selected.cluster.size == 2

    # Tie-break C: equal score, distance, AND size -> higher zone_weight wins!
    # Set w1=0.0, w2=2.0, w3=1.0 with robot at (2, 2):
    # - (0, 5) has zone_w3 (w=3), size=1, dist=4, score = -2.0
    # - (5, 0) has default (w=1), size=1, standoff (4, 0) dist=(2,2)->(2,1)->(2,0)->(3,0)->(4,0) = 4, score = -2.0
    # Higher zone_weight (3 > 1) -> (0, 5) wins!
    c_zone_tie, _ = cluster_fires(grid, [(5, 0), (0, 5)])
    res_zone_tie = select_target(
        c_zone_tie,
        grid,
        (2, 2),
        Heading.N,
        _cfg(w1=0.0, w2=2.0, w3=1.0),
    )
    assert res_zone_tie.ranked[0].score == res_zone_tie.ranked[1].score == -2.0
    assert res_zone_tie.ranked[0].distance == res_zone_tie.ranked[1].distance == 4
    assert res_zone_tie.selected is not None
    assert res_zone_tie.selected.cluster.cells == [Cell(0, 5)]

    # Tie-break D: equal score, distance, size, AND zone_weight -> smallest (row, col) wins!
    # Robot at (2, 2). Fires at (0, 0) and (5, 0) (both default w=1, size=1, dist=3 vs 3?):
    # From (2, 2): standoff (1, 0) has dist 3; standoff (3, 0)? (5, 0) standoff (4, 0) has dist 4,
    # whereas (0, 0) vs (0, 4)?
    # From (2, 2):
    # - Fire at (0, 0): standoffs (0, 1) [dist=(2,2)->(2,1)->(1,1)->(0,1)=3] and (1, 0) [dist=3] -> dist=3.
    # - Fire at (5, 1): standoffs (5, 0) [dist=4], (4, 1) [dist=(2,2)->(3,2)->(3,1)->(4,1)=3] -> dist=3!
    # Both default w=1, size=1, dist=3 -> identical score! (0, 0) < (5, 1) -> (0, 0) wins!
    c_cell_tie, _ = cluster_fires(grid, [(5, 1), (0, 0)])
    res_cell_tie = select_target(
        c_cell_tie,
        grid,
        (2, 2),
        Heading.N,
        _cfg(),
    )
    assert res_cell_tie.ranked[0].score == res_cell_tie.ranked[1].score
    assert res_cell_tie.ranked[0].distance == res_cell_tie.ranked[1].distance == 3
    assert res_cell_tie.selected is not None
    assert res_cell_tie.selected.cluster.cells == [Cell(0, 0)]

    # Run 100x to prove determinism.
    for _ in range(100):
        assert select_target(c_cell_tie, grid, (2, 2), Heading.N, _cfg()) == res_cell_tie


def test_unreachable_excluded_but_listed_and_all_unreachable_and_empty() -> None:
    # (0, 4) is enclosed by walls at (0, 3) and (1, 4).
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
    grid = Grid.from_matrix(matrix, zones=zones)

    # 1. Mixed reachable + unreachable:
    clusters, _ = cluster_fires(grid, [(0, 4), (2, 2)])
    res = select_target(clusters, grid, (4, 0), Heading.N, _cfg())
    assert res.selected is not None
    assert res.selected.cluster.zone == "food_court"
    assert len(res.ranked) == 1
    assert len(res.unreachable_clusters) == 1
    assert res.unreachable_clusters[0].cluster.cells == [Cell(0, 4)]
    assert res.unreachable_clusters[0].reason == NO_REACHABLE_STANDOFF_REASON

    # 2. All clusters unreachable -> selected is None:
    only_enclosed, _ = cluster_fires(grid, [(0, 4)])
    res_none = select_target(only_enclosed, grid, (4, 0), Heading.N, _cfg())
    assert res_none.selected is None
    assert res_none.ranked == []
    assert len(res_none.unreachable_clusters) == 1
    assert res_none.unreachable_clusters[0].reason == "NO_REACHABLE_STANDOFF"

    # 3. Empty cluster list -> never raises, selected is None:
    res_empty = select_target([], grid, (4, 0), Heading.N, _cfg())
    assert res_empty.selected is None
    assert res_empty.ranked == []
    assert res_empty.unreachable_clusters == []


def test_skip_water_forbidden_flag_on_and_off(walled_6x6_grid: Grid) -> None:
    # Electrical fire at (0, 4) (w=10, water_allowed=False) AND food_court fire at (2, 3) (w=6, water_allowed=True).
    clusters, _ = cluster_fires(walled_6x6_grid, [(0, 4), (2, 3)])

    # Default (flag=False): electrical_room has higher score and wins literally.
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

    # Flag=True with water-allowed alternative: food_court is selected,
    # while electrical_room is STILL listed in ranked!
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

    # Flag=True when NO water-allowed alternative exists: electrical_room stays selected.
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
    # 0.1 + 0.2 == 0.30000000000000004 in IEEE-754 float, while 0.3 * 1 == 0.3.
    # Rounding to 9 decimals ensures exact tie is detected and broken deterministically!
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
    # Robot at (4, 0): dist to (5, 1) is 2; dist to (3, 0) is 1.
    # Set w1=0.1, w2=0.2, w3=0.0 -> raw score = 0.1*1 + 0.2*1 = 0.30000000000000004 -> rounded to 0.3!
    res = select_target(
        [c1, c0],
        walled_6x6_grid,
        (4, 0),
        Heading.N,
        _cfg(w1=0.1, w2=0.2, w3=0.0),
    )
    assert res.selected is not None
    assert res.selected.score == 0.3
    # Smaller distance (1 < 2) wins!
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
