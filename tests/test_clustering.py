"""Unit tests for ``navigation/clustering.py`` (M1)."""

from __future__ import annotations

import pytest

from navigation.clustering import ClusteringResult, cluster_fires
from navigation.grid import Grid
from shared.models import Cell


def test_single_cell_cluster(walled_6x6_grid: Grid) -> None:
    result = cluster_fires(walled_6x6_grid, [{"row": 2, "col": 3, "conf": 0.95}])
    assert isinstance(result, ClusteringResult)
    assert result.warnings == []
    assert len(result.clusters) == 1

    cluster = result.clusters[0]
    assert cluster.id == 0
    assert cluster.cells == [Cell(2, 3)]
    assert cluster.size == 1
    assert cluster.zone == "food_court"
    assert cluster.water_allowed is True
    assert cluster.candidate_standoff_cells == [
        Cell(1, 3),
        Cell(2, 2),
        Cell(2, 4),
        Cell(3, 3),
    ]


def test_l_shape_cluster_merged_and_sorted(walled_6x6_grid: Grid) -> None:
    # Unordered L-shape in food_court + adjacent free cell: (3,4), (2,3), (3,3)
    clusters, warnings = cluster_fires(
        walled_6x6_grid,
        [(3, 4), (2, 3), (3, 3)],
    )
    assert warnings == []
    assert len(clusters) == 1

    cluster = clusters[0]
    assert cluster.id == 0
    assert cluster.cells == [Cell(2, 3), Cell(3, 3), Cell(3, 4)]
    assert cluster.size == 3
    assert cluster.zone == "food_court"
    assert cluster.water_allowed is True
    # Note: (4,3) and (4,4) are walls in walled_6x6_grid and must NOT appear!
    assert Cell(4, 3) not in cluster.candidate_standoff_cells
    assert Cell(4, 4) not in cluster.candidate_standoff_cells
    assert cluster.candidate_standoff_cells == [
        Cell(1, 3),
        Cell(2, 2),
        Cell(2, 4),
        Cell(3, 2),
        Cell(3, 5),
    ]


def test_diagonal_fire_cells_are_not_merged(walled_6x6_grid: Grid) -> None:
    # (2, 2) and (3, 3) touch only diagonally -> must form two separate clusters.
    clusters, warnings = cluster_fires(walled_6x6_grid, [(3, 3), (2, 2)])
    assert warnings == []
    assert len(clusters) == 2

    assert clusters[0].id == 0
    assert clusters[0].cells == [Cell(2, 2)]
    assert clusters[0].zone == "default"

    assert clusters[1].id == 1
    assert clusters[1].cells == [Cell(3, 3)]
    assert clusters[1].zone == "food_court"


def test_two_separate_clusters_ordered_by_smallest_cell(walled_6x6_grid: Grid) -> None:
    # Input gives the bottom cluster first, then the top-right electrical cluster.
    fire_input = [
        {"row": 5, "col": 3, "conf": 0.88},
        {"row": 5, "col": 2, "conf": 0.91},
        {"row": 0, "col": 5, "conf": 0.97},
        {"row": 0, "col": 4, "conf": 0.93},
    ]
    clusters, warnings = cluster_fires(walled_6x6_grid, fire_input)
    assert warnings == []
    assert len(clusters) == 2

    # Cluster 0 must be the one with smallest (row, col) = (0, 4).
    assert clusters[0].id == 0
    assert clusters[0].cells == [Cell(0, 4), Cell(0, 5)]
    assert clusters[0].size == 2
    assert clusters[0].zone == "electrical_room"
    assert clusters[0].water_allowed is False

    # Cluster 1 has smallest (row, col) = (5, 2).
    assert clusters[1].id == 1
    assert clusters[1].cells == [Cell(5, 2), Cell(5, 3)]
    assert clusters[1].size == 2
    assert clusters[1].zone == "main_exit"
    assert clusters[1].water_allowed is True


def test_cluster_touching_two_zones_and_water_rule_and_highest_weight(
    walled_6x6_grid: Grid,
    walled_6x6_matrix: list[list[int]],
) -> None:
    # Case 1: (1, 4) is electrical_room (w=10, water=False); (2, 4) is food_court (w=6, water=True).
    clusters, warnings = cluster_fires(walled_6x6_grid, [(2, 4), (1, 4)])
    assert warnings == []
    assert len(clusters) == 1
    assert clusters[0].zone == "electrical_room"
    assert clusters[0].water_allowed is False

    # Case 2: higher-weight zone allows water, lower-weight zone forbids water ->
    # zone is still highest weight, while water_allowed is AND (False).
    custom_zones = {
        "high_water_ok": {"cells": [[2, 3]], "weight": 9, "water_allowed": True},
        "low_no_water": {"cells": [[2, 4]], "weight": 4, "water_allowed": False},
        "default": {"weight": 1, "water_allowed": True},
    }
    grid_mixed = Grid.from_matrix(walled_6x6_matrix, zones=custom_zones)
    mixed_clusters, _ = cluster_fires(grid_mixed, [(2, 3), (2, 4)])
    assert len(mixed_clusters) == 1
    assert mixed_clusters[0].zone == "high_water_ok"
    assert mixed_clusters[0].water_allowed is False

    # Case 3: equal zone weights -> alphabetical tie-break ("alpha_zone" beats "beta_zone").
    tie_zones = {
        "beta_zone": {"cells": [[2, 3]], "weight": 7, "water_allowed": True},
        "alpha_zone": {"cells": [[2, 4]], "weight": 7, "water_allowed": True},
        "default": {"weight": 1, "water_allowed": True},
    }
    grid_tie = Grid.from_matrix(walled_6x6_matrix, zones=tie_zones)
    tie_clusters, _ = cluster_fires(grid_tie, [(2, 3), (2, 4)])
    assert len(tie_clusters) == 1
    assert tie_clusters[0].zone == "alpha_zone"
    assert tie_clusters[0].water_allowed is True


def test_fire_on_wall_dropped_with_warning(walled_6x6_grid: Grid) -> None:
    # (0, 2) and (1, 1) are walls; (2, 0) is free.
    clusters, warnings = cluster_fires(
        walled_6x6_grid,
        [(0, 2), (1, 1), (2, 0)],
    )
    assert len(clusters) == 1
    assert clusters[0].cells == [Cell(2, 0)]
    assert clusters[0].zone == "default"
    assert len(warnings) == 2
    assert any("[0, 2]" in w and "wall" in w.lower() for w in warnings)
    assert any("[1, 1]" in w and "wall" in w.lower() for w in warnings)


def test_out_of_bounds_fire_cells_dropped_with_warning(walled_6x6_grid: Grid) -> None:
    clusters, warnings = cluster_fires(
        walled_6x6_grid,
        [(-1, 0), (0, -2), (6, 1), (2, 6), (5, 0)],
    )
    assert len(clusters) == 1
    assert clusters[0].cells == [Cell(5, 0)]
    assert len(warnings) == 4
    assert all("FIRE_OUT_OF_BOUNDS" in w for w in warnings)


def test_duplicate_fire_cells_deduped(walled_6x6_grid: Grid) -> None:
    fire_input = [
        {"row": 2, "col": 3, "conf": 0.90},
        {"row": 2, "col": 3, "conf": 0.85},
        (2, 3),
        [2, 4],
        Cell(2, 4),
    ]
    clusters, warnings = cluster_fires(walled_6x6_grid, fire_input)
    assert warnings == []
    assert len(clusters) == 1
    assert clusters[0].cells == [Cell(2, 3), Cell(2, 4)]
    assert clusters[0].size == 2


def test_clustering_on_5x5_and_6x6_grids(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    # 5x5 grid: (0, 3) and (0, 4) in electrical_room; (4, 4) in default.
    c5, w5 = cluster_fires(walled_5x5_grid, [(4, 4), (0, 4), (0, 3), (5, 0)])
    assert len(w5) == 1  # (5, 0) is out of bounds on 5x5!
    assert "5x5" in w5[0]
    assert [c.id for c in c5] == [0, 1]
    assert c5[0].cells == [Cell(0, 3), Cell(0, 4)]
    assert c5[0].zone == "electrical_room"
    assert c5[0].water_allowed is False
    assert c5[1].cells == [Cell(4, 4)]
    assert c5[1].zone == "default"

    # Same cell (5, 0) IS in bounds on 6x6!
    c6, w6 = cluster_fires(walled_6x6_grid, [(5, 0)])
    assert w6 == []
    assert len(c6) == 1
    assert c6[0].cells == [Cell(5, 0)]


def test_standoff_candidates_exclude_walls_fire_and_oob(walled_6x6_grid: Grid) -> None:
    # Corner + wall neighbor + multi-cell fire test:
    # Cluster at (0, 0) and (0, 1):
    # - N of (0,0) and (0,1) -> OOB (-1,0), (-1,1) -> excluded
    # - W of (0,0) -> OOB (0,-1) -> excluded
    # - E of (0,0) is (0,1) -> fire cell -> excluded
    # - W of (0,1) is (0,0) -> fire cell -> excluded
    # - E of (0,1) is (0,2) -> WALL -> excluded
    # - S of (0,1) is (1,1) -> WALL -> excluded
    # - S of (0,0) is (1,0) -> FREE -> ONLY valid standoff candidate!
    clusters, warnings = cluster_fires(walled_6x6_grid, [(0, 1), (0, 0)])
    assert warnings == []
    assert len(clusters) == 1
    assert clusters[0].candidate_standoff_cells == [Cell(1, 0)]

    # Enclosed fire with zero free neighbors -> candidate_standoff_cells == []
    enclosed_matrix = [
        [0, 1, 0, 0, 0],
        [1, 0, 1, 0, 0],
        [0, 1, 0, 0, 0],
        [0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]
    enclosed_grid = Grid.from_matrix(enclosed_matrix)
    enc_clusters, enc_warnings = cluster_fires(enclosed_grid, [(1, 1)])
    assert enc_warnings == []
    assert len(enc_clusters) == 1
    assert enc_clusters[0].candidate_standoff_cells == []


def test_determinism_100_runs_identical_output(walled_6x6_grid: Grid) -> None:
    fire_input = [
        {"row": 5, "col": 3, "conf": 0.91},
        {"row": 2, "col": 4, "conf": 0.87},
        {"row": 1, "col": 4, "conf": 0.96},
        {"row": 2, "col": 2, "conf": 0.80},
        {"row": 5, "col": 2, "conf": 0.90},
        {"row": 0, "col": 2, "conf": 0.99},  # wall
        {"row": -1, "col": 4, "conf": 0.99},  # OOB
        {"row": 2, "col": 4, "conf": 0.82},  # duplicate
    ]
    baseline = cluster_fires(walled_6x6_grid, fire_input)
    baseline_dicts = [c.as_dict() for c in baseline.clusters]

    for _ in range(100):
        run = cluster_fires(walled_6x6_grid, fire_input)
        assert run == baseline
        assert [c.as_dict() for c in run.clusters] == baseline_dicts


def test_malformed_entries_and_confidence_threshold(walled_6x6_grid: Grid) -> None:
    fire_input = [
        {"row": 2, "col": 3, "conf": 0.40},  # below threshold
        {"row": 2, "col": 4, "conf": 0.85},  # kept
        {"row": 3, "col": 3, "conf": 1.5},   # invalid conf -> warning
        {"row": "bad", "col": 0},            # invalid coord -> warning
        {"col": 1},                          # missing row -> warning
    ]
    clusters, warnings = cluster_fires(
        walled_6x6_grid,
        fire_input,
        min_fire_conf=0.5,
    )
    assert len(clusters) == 1
    assert clusters[0].cells == [Cell(2, 4)]
    assert len(warnings) == 3

    with pytest.raises(ValueError, match="min_fire_conf"):
        cluster_fires(walled_6x6_grid, [], min_fire_conf=1.2)
