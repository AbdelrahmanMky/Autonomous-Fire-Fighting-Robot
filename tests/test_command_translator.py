"""Unit and property tests for ``navigation/command_translator.py`` (M3).

Covers all 4 headings x 4 directions, 180° = ``R, R``, step-by-step pose updates,
straight lines = only ``F``, final face-the-fire turns (single cell and multi-cell
clusters), arrival checks, consistency with M2 ``path_turn_count``, determinism,
and invalid-input rejection.
"""

from __future__ import annotations

import copy

import pytest

from navigation.clustering import cluster_fires
from navigation.command_translator import (
    PlannedStep,
    RobotPose,
    TranslationError,
    apply_command_to_pose,
    choose_facing_heading,
    is_facing_fire,
    translate_path,
    turns_between_headings,
)
from navigation.grid import Grid
from navigation.pathfinding import bfs_path, path_turn_count
from shared.models import Cell, Command, Heading


@pytest.mark.parametrize(
    ("initial_heading", "step_dir", "target_cell", "expected_cmds"),
    [
        # Facing N
        (Heading.N, Heading.N, Cell(1, 2), ["F"]),
        (Heading.N, Heading.E, Cell(2, 3), ["R", "F"]),
        (Heading.N, Heading.S, Cell(3, 2), ["R", "R", "F"]),
        (Heading.N, Heading.W, Cell(2, 1), ["L", "F"]),
        # Facing E
        (Heading.E, Heading.E, Cell(2, 3), ["F"]),
        (Heading.E, Heading.S, Cell(3, 2), ["R", "F"]),
        (Heading.E, Heading.W, Cell(2, 1), ["R", "R", "F"]),
        (Heading.E, Heading.N, Cell(1, 2), ["L", "F"]),
        # Facing S
        (Heading.S, Heading.S, Cell(3, 2), ["F"]),
        (Heading.S, Heading.W, Cell(2, 1), ["R", "F"]),
        (Heading.S, Heading.N, Cell(1, 2), ["R", "R", "F"]),
        (Heading.S, Heading.E, Cell(2, 3), ["L", "F"]),
        # Facing W
        (Heading.W, Heading.W, Cell(2, 1), ["F"]),
        (Heading.W, Heading.N, Cell(1, 2), ["R", "F"]),
        (Heading.W, Heading.E, Cell(2, 3), ["R", "R", "F"]),
        (Heading.W, Heading.S, Cell(3, 2), ["L", "F"]),
    ],
)
def test_all_four_headings_by_four_directions(
    initial_heading: Heading,
    step_dir: Heading,
    target_cell: Cell,
    expected_cmds: list[str],
) -> None:
    start = Cell(2, 2)
    result = translate_path([start, target_cell], initial_heading)
    assert result.commands == expected_cmds
    assert result.next_command == expected_cmds[0]
    assert result.final_pose == RobotPose(cell=target_cell, heading=step_dir)
    assert result.faces_fire is False
    assert result.already_at_standoff_and_facing_fire is False


def test_180_degree_turn_is_always_r_r_with_intermediate_heading() -> None:
    # Verify 180° turns for all 4 starting headings ALWAYS emit (R, R) and update
    # the intermediate expected_pose_after on the first R before the second R.
    cases = [
        (Heading.N, Heading.E, Heading.S, Cell(3, 2)),
        (Heading.E, Heading.S, Heading.W, Cell(2, 1)),
        (Heading.S, Heading.W, Heading.N, Cell(1, 2)),
        (Heading.W, Heading.N, Heading.E, Cell(2, 3)),
    ]
    origin = Cell(2, 2)
    for start_h, mid_h, end_h, dest in cases:
        assert turns_between_headings(start_h, end_h) == (Command.R, Command.R)
        res = translate_path([origin, dest], start_h)
        assert res.commands == ["R", "R", "F"]
        assert res.steps == [
            PlannedStep(cmd=Command.R, expected_pose_after=RobotPose(origin, mid_h)),
            PlannedStep(cmd=Command.R, expected_pose_after=RobotPose(origin, end_h)),
            PlannedStep(cmd=Command.F, expected_pose_after=RobotPose(dest, end_h)),
        ]


def test_straight_lines_produce_only_f_commands() -> None:
    north_line = [Cell(5, 0), Cell(4, 0), Cell(3, 0), Cell(2, 0), Cell(1, 0)]
    res_n = translate_path(north_line, Heading.N)
    assert res_n.commands == ["F", "F", "F", "F"]
    assert res_n.final_pose == RobotPose(cell=Cell(1, 0), heading=Heading.N)

    east_line = [Cell(2, 0), Cell(2, 1), Cell(2, 2), Cell(2, 3)]
    res_e = translate_path(east_line, "E")
    assert res_e.commands == ["F", "F", "F"]
    assert res_e.final_pose == RobotPose(cell=Cell(2, 3), heading=Heading.E)

    south_line = [Cell(0, 3), Cell(1, 3), Cell(2, 3)]
    res_s = translate_path(south_line, Heading.S)
    assert res_s.commands == ["F", "F"]
    assert res_s.final_pose == RobotPose(cell=Cell(2, 3), heading=Heading.S)

    west_line = [Cell(5, 4), Cell(5, 3), Cell(5, 2)]
    res_w = translate_path(west_line, Heading.W)
    assert res_w.commands == ["F", "F"]
    assert res_w.final_pose == RobotPose(cell=Cell(5, 2), heading=Heading.W)


def test_heading_and_expected_pose_updated_after_every_step_on_walled_grid(
    walled_6x6_grid: Grid,
) -> None:
    # Path on walled_6x6_grid from (4, 0) facing N to standoff (2, 2):
    # (4,0) -> (3,0) -> (2,0) -> (2,1) -> (2,2)
    path = bfs_path(walled_6x6_grid, (4, 0), (2, 2))
    assert path == [Cell(4, 0), Cell(3, 0), Cell(2, 0), Cell(2, 1), Cell(2, 2)]

    res = translate_path(path, Heading.N)
    assert res.commands == ["F", "F", "R", "F", "F"]
    assert [step.as_dict() for step in res.steps] == [
        {"cmd": "F", "expected_pose_after": {"row": 3, "col": 0, "heading": "N"}},
        {"cmd": "F", "expected_pose_after": {"row": 2, "col": 0, "heading": "N"}},
        {"cmd": "R", "expected_pose_after": {"row": 2, "col": 0, "heading": "E"}},
        {"cmd": "F", "expected_pose_after": {"row": 2, "col": 1, "heading": "E"}},
        {"cmd": "F", "expected_pose_after": {"row": 2, "col": 2, "heading": "E"}},
    ]
    assert res.final_pose == RobotPose(cell=Cell(2, 2), heading=Heading.E)


def test_final_face_the_fire_appends_turn_when_arriving_sideways_or_away() -> None:
    # Robot travels North from (3, 2) -> (2, 2) arriving facing N, while fire is at (2, 3) (East).
    # Must append "R" after "F" so nozzle faces (2, 3).
    res_90 = translate_path([Cell(3, 2), Cell(2, 2)], Heading.N, fire_target=(2, 3))
    assert res_90.commands == ["F", "R"]
    assert res_90.final_pose == RobotPose(cell=Cell(2, 2), heading=Heading.E)
    assert res_90.faces_fire is True
    assert is_facing_fire(res_90.final_pose.cell, res_90.final_pose.heading, [2, 3])

    # If fire is at (3, 2)? Not valid since robot came from (3, 2), so test arriving at (2, 2)
    # from (2, 3)? Say robot travels East (2, 1) -> (2, 2) arriving facing E while fire is at (1, 2) (North):
    res_left = translate_path([Cell(2, 1), Cell(2, 2)], Heading.E, fire_target=Cell(1, 2))
    assert res_left.commands == ["F", "L"]
    assert res_left.final_pose == RobotPose(cell=Cell(2, 2), heading=Heading.N)
    assert res_left.faces_fire is True


def test_final_face_the_fire_adds_zero_turns_when_arrival_already_faces_fire() -> None:
    # Robot travels East (2, 0) -> (2, 1) -> (2, 2), fire is at (2, 3) directly ahead!
    res = translate_path(
        [Cell(2, 0), Cell(2, 1), Cell(2, 2)],
        Heading.E,
        fire_target=Cell(2, 3),
    )
    assert res.commands == ["F", "F"]
    assert res.final_pose == RobotPose(cell=Cell(2, 2), heading=Heading.E)
    assert res.faces_fire is True
    assert res.already_at_standoff_and_facing_fire is False


def test_at_standoff_not_facing_fire_is_not_arrived_and_emits_turns() -> None:
    # Robot is ALREADY at standoff (2, 2) facing N, fire is at (3, 2) (South = 180° away).
    res = translate_path([Cell(2, 2)], Heading.N, fire_target=Cell(3, 2))
    assert res.commands == ["R", "R"]
    assert res.next_command == "R"
    assert res.already_at_standoff_and_facing_fire is False
    assert res.faces_fire is True
    assert res.final_pose == RobotPose(cell=Cell(2, 2), heading=Heading.S)


def test_at_standoff_and_facing_fire_is_arrived_with_empty_queue() -> None:
    # Master Plan §3.3: ARRIVED only when at_standoff AND heading_faces_fire.
    res = translate_path([Cell(2, 2)], Heading.E, fire_target=Cell(2, 3))
    assert res.commands == []
    assert res.next_command is None
    assert res.steps == []
    assert res.faces_fire is True
    assert res.already_at_standoff_and_facing_fire is True
    assert is_facing_fire((2, 2), Heading.E, Cell(2, 3)) is True
    assert is_facing_fire((2, 2), Heading.N, Cell(2, 3)) is False


def test_multi_cell_cluster_chooses_fewest_turns_and_breaks_ties_deterministically(
    walled_6x6_grid: Grid,
) -> None:
    # L-shaped cluster [(2, 3), (3, 3), (3, 4)]. Standoff (2, 4) touches BOTH:
    # - (2, 3) to the West
    # - (3, 4) to the South
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3), (3, 3), (3, 4)])
    cluster = clusters[0]

    # Arriving at (2, 4) facing W -> already facing (2, 3), 0 turns needed!
    assert choose_facing_heading((2, 4), Heading.W, cluster) is Heading.W
    res_w = translate_path([Cell(2, 4)], Heading.W, fire_target=cluster)
    assert res_w.commands == []
    assert res_w.already_at_standoff_and_facing_fire is True

    # Arriving at (2, 4) facing N:
    # - Turning W to face (2, 3) takes 1 turn (L)
    # - Turning S to face (3, 4) takes 2 turns (R, R)
    # Fewest turns -> W!
    assert choose_facing_heading((2, 4), Heading.N, cluster) is Heading.W
    res_n = translate_path([Cell(2, 4)], Heading.N, fire_target=cluster)
    assert res_n.commands == ["L"]

    # Equal-turn tie-break: standoff (2, 4) facing N with adjacent fire cells at
    # (2, 3) [W, 1 turn] and (2, 5) [E, 1 turn] -> smallest (row, col) = (2, 3) -> W!
    assert (
        choose_facing_heading((2, 4), Heading.N, [Cell(2, 5), Cell(2, 3)])
        is Heading.W
    )


def test_turn_count_matches_m2_path_turn_count_across_walled_grids(
    walled_5x5_grid: Grid,
    walled_6x6_grid: Grid,
) -> None:
    for grid, fires in (
        (walled_5x5_grid, [Cell(2, 2)]),
        (walled_6x6_grid, [Cell(2, 3), Cell(0, 5)]),
    ):
        for r in range(grid.size):
            for c in range(grid.size):
                path = bfs_path(grid, (grid.size - 1, 0), (r, c), fires)
                if path is None:
                    continue
                for heading in Heading:
                    res = translate_path(path, heading)
                    emitted_turns = sum(
                        1 for step in res.steps if step.cmd in (Command.L, Command.R)
                    )
                    assert emitted_turns == path_turn_count(path, heading)


def test_apply_command_to_pose_non_movement_commands_keep_pose() -> None:
    pose = RobotPose(cell=Cell(3, 1), heading=Heading.W)
    for cmd in (Command.S, Command.W, Command.X):
        assert apply_command_to_pose(pose, cmd) == pose


def test_command_translator_determinism_100_runs(walled_6x6_grid: Grid) -> None:
    clusters, _ = cluster_fires(walled_6x6_grid, [(2, 3), (2, 4)])
    path = bfs_path(walled_6x6_grid, (5, 0), (2, 2), clusters[0].cells)
    assert path is not None

    baseline = translate_path(path, Heading.S, fire_target=clusters[0])
    for _ in range(100):
        assert translate_path(path, Heading.S, fire_target=clusters[0]) == baseline


def test_invalid_inputs_raise_clear_errors() -> None:
    with pytest.raises(ValueError, match="at least"):
        translate_path([], Heading.N)
    with pytest.raises(TypeError, match="sequence"):
        translate_path("not-a-path", Heading.N)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        translate_path([Cell(0, 0), Cell(1, 1)], Heading.N)
    with pytest.raises(ValueError, match="Invalid heading"):
        translate_path([Cell(0, 0)], "NE")
    with pytest.raises(ValueError, match="not orthogonally adjacent"):
        translate_path([Cell(0, 0)], Heading.N, fire_target=Cell(2, 2))
    with pytest.raises(ValueError, match="W1/W0"):
        apply_command_to_pose(RobotPose(Cell(0, 0), Heading.N), "W1")


def test_grid_validation_rejects_wall_in_path(walled_6x6_grid: Grid) -> None:
    # (0, 2) is a wall on walled_6x6_grid; adjacent to (0, 1) and (0, 3).
    assert walled_6x6_grid.is_wall((0, 2))
    with pytest.raises(TranslationError, match="lies on a wall"):
        translate_path(
            [Cell(0, 1), Cell(0, 2), Cell(0, 3)],
            Heading.E,
            grid=walled_6x6_grid,
        )


def test_grid_validation_rejects_out_of_bounds_cell_in_path(
    walled_5x5_grid: Grid,
) -> None:
    # Without grid, [(4, 0), (5, 0)] is orthogonally adjacent; WITH 5x5 grid, (5, 0) is OOB!
    res_no_grid = translate_path([Cell(4, 0), Cell(5, 0)], Heading.S)
    assert res_no_grid.commands == ["F"]

    with pytest.raises(TranslationError, match="out of bounds"):
        translate_path(
            [Cell(4, 0), Cell(5, 0)],
            Heading.S,
            grid=walled_5x5_grid,
        )
    with pytest.raises(TranslationError, match="out of bounds"):
        translate_path(
            [Cell(-1, 0), Cell(0, 0)],
            Heading.S,
            grid=walled_5x5_grid,
        )


def test_translator_rejects_diagonal_step(walled_6x6_grid: Grid) -> None:
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 2), Cell(3, 3)], Heading.S)
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 2), Cell(3, 3)], Heading.S, grid=walled_6x6_grid)


def test_translator_rejects_multi_cell_jump(walled_6x6_grid: Grid) -> None:
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 0), Cell(2, 2)], Heading.E)
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 0), Cell(2, 2)], Heading.E, grid=walled_6x6_grid)


def test_translator_rejects_repeated_consecutive_cell(walled_6x6_grid: Grid) -> None:
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 0), Cell(2, 0)], Heading.E)
    with pytest.raises(TranslationError, match="not orthogonally adjacent"):
        translate_path([Cell(2, 0), Cell(2, 0)], Heading.E, grid=walled_6x6_grid)


def test_translator_rejects_bad_heading_and_empty_path_with_translation_error(
    walled_6x6_grid: Grid,
) -> None:
    with pytest.raises(TranslationError, match="Invalid heading"):
        translate_path([Cell(2, 0)], "NORTH", grid=walled_6x6_grid)
    with pytest.raises(TranslationError, match="at least"):
        translate_path([], Heading.N, grid=walled_6x6_grid)


def test_translate_path_never_mutates_inputs(walled_6x6_grid: Grid) -> None:
    raw_path = [[5, 0], [4, 0], [3, 0], [2, 0], [2, 1], [2, 2]]
    raw_fire_cells = [[2, 3], [2, 4]]
    path_snapshot = copy.deepcopy(raw_path)
    fire_snapshot = copy.deepcopy(raw_fire_cells)

    res = translate_path(
        raw_path,
        "N",
        fire_target=raw_fire_cells,
        grid=walled_6x6_grid,
    )
    assert res.commands == ["F", "F", "F", "R", "F", "F"]
    assert raw_path == path_snapshot
    assert raw_fire_cells == fire_snapshot
