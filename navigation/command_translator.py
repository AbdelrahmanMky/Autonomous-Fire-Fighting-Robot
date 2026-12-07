"""Deterministic path-to-command translation (`F`, `L`, `R`) + face-the-fire turns.

Rules enforced in this module (Master Plan §3.3 & §3.7):
- Heading math uses an explicit modulo-4 rotation table (no ad-hoc ``if/else``
  chains):
  ``delta = (target_dir - heading) mod 4`` ->
  ``0: ()``, ``1: (R,)``, ``2: (R, R)``, ``3: (L,)``.
- A 180-degree turn is **always** two sequential clockwise 90-degree turns
  (``R, R``), each separately acknowledged by the Arduino.
- Simulated pose (cell + heading) is updated after every single command so the
  controller can compare ``expected_pose_after`` against vision after each ``K``.
- Reaching a standoff cell is not sufficient on its own: when ``fire_target`` is
  provided, the translator appends any turn(s) required at ``path[-1]`` so the
  nozzle faces an orthogonally adjacent fire cell before ``W`` can be considered.
  Tie-break among multiple adjacent fire cells: fewest turns, then smallest
  ``(row, col)`` of the fire cell.
- When ``grid`` is supplied, every cell in ``path`` is verified to be in bounds
  and free (not a wall) in addition to 4-adjacency checks.
- Pure module: no serial I/O, no file I/O, no global state, inputs never mutated.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import TypeAlias

from navigation.grid import (
    CellLike,
    Grid,
    coerce_cell,
    coerce_heading,
    direction_between,
    turn_left,
    turn_right,
)
from shared.models import Cell, Command, FireCluster, Heading

FireTargetInput: TypeAlias = CellLike | FireCluster | Iterable[CellLike]


class TranslationError(ValueError):
    """Raised when a path, heading, command, or fire target fails validation.

    Subclasses ``ValueError`` so callers catching ``TranslationError`` intercept
    all domain/validation errors (empty path, wall or out-of-bounds cell when
    ``grid`` is given, diagonal step, multi-cell jump, repeated consecutive cell,
    invalid heading, invalid command, or non-adjacent ``fire_target``).
    """


_HEADING_ORDER: tuple[Heading, Heading, Heading, Heading] = (
    Heading.N,
    Heading.E,
    Heading.S,
    Heading.W,
)

_HEADING_INDEX: dict[Heading, int] = {
    heading: idx for idx, heading in enumerate(_HEADING_ORDER)
}

_ROTATION_TABLE: dict[int, tuple[Command, ...]] = {
    0: (),
    1: (Command.R,),
    2: (Command.R, Command.R),
    3: (Command.L,),
}


@dataclass(frozen=True)
class RobotPose:
    """Discrete robot grid pose: ``cell`` + ``heading``."""

    cell: Cell
    heading: Heading

    def as_dict(self) -> dict[str, object]:
        """Serialize pose to ``{"row": int, "col": int, "heading": str}``.

        Inputs: none.
        Outputs: JSON-serializable pose dictionary.
        Failure behavior: none.
        """
        return {
            "row": self.cell.row,
            "col": self.cell.col,
            "heading": self.heading.value,
        }


@dataclass(frozen=True)
class PlannedStep:
    """One movement/turn command paired with the expected pose after its ``K`` ack."""

    cmd: Command
    expected_pose_after: RobotPose

    def as_dict(self) -> dict[str, object]:
        """Serialize to ``{"cmd": str, "expected_pose_after": {...}}``.

        Inputs: none.
        Outputs: JSON-serializable step dictionary for controller verification.
        Failure behavior: none.
        """
        return {
            "cmd": self.cmd.value,
            "expected_pose_after": self.expected_pose_after.as_dict(),
        }


@dataclass(frozen=True)
class TranslationResult:
    """Complete result of translating a BFS path (plus optional face-the-fire turn).

    Attributes:
        steps: ordered ``PlannedStep`` entries (each a single ``F``, ``L``, or ``R``).
        commands: command strings ``[step.cmd.value for step in steps]`` matching
            ``Decision.commands_queue``.
        next_command: ``commands[0]`` when ``commands`` is non-empty, else ``None``.
        initial_pose: starting ``RobotPose(path[0], initial_heading)``.
        final_pose: resulting ``RobotPose`` after executing all ``steps``.
        faces_fire: ``True`` when ``fire_target`` was provided and ``final_pose``
            faces an orthogonally adjacent target fire cell; ``False`` when
            ``fire_target`` is ``None``.
        already_at_standoff_and_facing_fire: ``True`` iff ``len(path) == 1``,
            ``fire_target`` was provided, and zero commands are needed (the
            exact ``ARRIVED`` condition from Master Plan §3.3).
    """

    steps: list[PlannedStep]
    commands: list[str]
    next_command: str | None
    initial_pose: RobotPose
    final_pose: RobotPose
    faces_fire: bool
    already_at_standoff_and_facing_fire: bool


def turns_between_headings(
    current: Heading | str,
    target: Heading | str,
) -> tuple[Command, ...]:
    """Return the ``L`` / ``R`` turn sequence to rotate from ``current`` to ``target``.

    Uses ``delta = (target - current) mod 4``:
    ``0 -> ()``, ``1 -> (R,)``, ``2 -> (R, R)``, ``3 -> (L,)``.

    Inputs:
        current: starting ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        target: desired ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
    Outputs:
        Tuple of zero, one, or two ``Command`` values (``L`` or ``R``).
    Failure behavior:
        ``TypeError`` if ``current`` or ``target`` is not ``Heading | str``;
        ``TranslationError`` if a string heading is not in ``N, E, S, W``.
    """
    curr_h = _coerce_heading_or_translation_error(current)
    targ_h = _coerce_heading_or_translation_error(target)
    delta = (_HEADING_INDEX[targ_h] - _HEADING_INDEX[curr_h]) % 4
    return _ROTATION_TABLE[delta]


def apply_command_to_pose(pose: RobotPose, cmd: Command | str) -> RobotPose:
    """Compute the expected ``RobotPose`` after executing one protocol command.

    ``F`` steps one cell in ``pose.heading``; ``L`` and ``R`` rotate 90° without
    changing ``pose.cell``; ``S``, ``W``, and ``X`` leave the pose unchanged.

    Inputs:
        pose: starting ``RobotPose``.
        cmd: ``Command`` or single-character protocol string.
    Outputs:
        Updated ``RobotPose``.
    Failure behavior:
        ``TypeError`` if ``pose`` is not a ``RobotPose`` or ``cmd`` is not a
        ``Command | str``; ``TranslationError`` if ``cmd`` is not a valid
        protocol command (e.g. ``W1``/``W0``).
    """
    if not isinstance(pose, RobotPose):
        raise TypeError(f"pose must be a RobotPose, got {type(pose).__name__}")
    if isinstance(cmd, Command):
        parsed_cmd = cmd
    elif isinstance(cmd, str):
        try:
            parsed_cmd = Command.parse(cmd)
        except ValueError as exc:
            raise TranslationError(str(exc)) from exc
    else:
        raise TypeError(f"cmd must be Command or str, got {type(cmd).__name__}")

    if parsed_cmd is Command.F:
        return RobotPose(cell=Grid.step(pose.cell, pose.heading), heading=pose.heading)
    if parsed_cmd is Command.L:
        return RobotPose(cell=pose.cell, heading=turn_left(pose.heading))
    if parsed_cmd is Command.R:
        return RobotPose(cell=pose.cell, heading=turn_right(pose.heading))
    return pose


def is_facing_fire(
    robot_cell: CellLike,
    robot_heading: Heading | str,
    fire_target: FireTargetInput,
) -> bool:
    """Return ``True`` iff stepping 1 cell in ``robot_heading`` lands on ``fire_target``.

    Inputs:
        robot_cell: robot ``Cell`` or ``[row, col]``.
        robot_heading: robot ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        fire_target: single fire cell, ``FireCluster``, or iterable of fire cells.
    Outputs:
        ``True`` when the cell directly in front of the nozzle is in ``fire_target``.
    Failure behavior:
        ``TypeError`` on wrong Python argument types; ``TranslationError`` on
        malformed coordinates, invalid heading, or empty ``fire_target``.
    """
    origin = _coerce_cell_or_translation_error(robot_cell)
    heading = _coerce_heading_or_translation_error(robot_heading)
    fire_cells = set(_extract_fire_cells(fire_target))
    ahead = Grid.step(origin, heading)
    return ahead in fire_cells


def choose_facing_heading(
    standoff_cell: CellLike,
    current_heading: Heading | str,
    fire_target: FireTargetInput,
    *,
    grid: Grid | None = None,
) -> Heading:
    """Pick the cardinal ``Heading`` from ``standoff_cell`` toward an adjacent fire cell.

    When ``standoff_cell`` is orthogonally adjacent to multiple cells of a
    cluster, selects the adjacent fire cell requiring the fewest turns from
    ``current_heading``, breaking ties by smallest ``(fire_cell.row, fire_cell.col)``.

    Inputs:
        standoff_cell: arrival cell ``Cell`` or ``[row, col]``.
        current_heading: heading upon reaching ``standoff_cell``.
        fire_target: single fire cell, ``FireCluster``, or iterable of fire cells.
        grid: optional ``Grid``. When given, verifies ``standoff_cell`` is in
            bounds and free.
    Outputs:
        Desired ``Heading`` facing an adjacent cell in ``fire_target``.
    Failure behavior:
        ``TypeError`` on wrong Python argument types; ``TranslationError`` when
        ``grid`` marks ``standoff_cell`` out of bounds or on a wall, or when no
        cell in ``fire_target`` is orthogonally 4-adjacent to ``standoff_cell``.
    """
    if grid is not None and not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid or None, got {type(grid).__name__}")

    origin = _coerce_cell_or_translation_error(standoff_cell)
    if grid is not None:
        _validate_cell_on_grid(grid, origin, label="standoff_cell")

    heading = _coerce_heading_or_translation_error(current_heading)
    fire_cells = sorted(set(_extract_fire_cells(fire_target)))

    adjacent_options: list[tuple[int, int, int, Heading]] = []
    for fire_cell in fire_cells:
        if grid is not None and not grid.in_bounds(fire_cell):
            continue
        delta = (fire_cell.row - origin.row, fire_cell.col - origin.col)
        if abs(delta[0]) + abs(delta[1]) != 1:
            continue
        dir_to_fire = direction_between(origin, fire_cell)
        turn_cmds = turns_between_headings(heading, dir_to_fire)
        adjacent_options.append(
            (len(turn_cmds), fire_cell.row, fire_cell.col, dir_to_fire)
        )

    if not adjacent_options:
        raise TranslationError(
            f"Standoff cell {origin} is not orthogonally adjacent to any fire cell in {fire_cells}"
        )

    best = min(adjacent_options, key=lambda item: (item[0], item[1], item[2]))
    return best[3]


def translate_path(
    path: Sequence[CellLike],
    initial_heading: Heading | str,
    *,
    fire_target: FireTargetInput | None = None,
    grid: Grid | None = None,
) -> TranslationResult:
    """Translate a 4-connected ``path`` and optional ``fire_target`` into ``F/L/R`` steps.

    Inputs:
        path: non-empty sequence of orthogonally adjacent cells starting at the
            robot's current cell and ending at the standoff/goal cell. Never mutated.
        initial_heading: robot's starting ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        fire_target: optional adjacent fire cell, ``FireCluster``, or iterable of
            fire cells. When provided, appends the turn(s) needed at ``path[-1]``
            so the robot ends facing an adjacent fire cell. Never mutated.
        grid: optional ``Grid``. When provided, verifies every cell in ``path`` is
            in bounds and free (not a wall) in addition to 4-adjacency checks.
    Outputs:
        ``TranslationResult`` with per-command ``PlannedStep`` poses, string
        ``commands``, ``next_command``, ``final_pose``, ``faces_fire``, and
        ``already_at_standoff_and_facing_fire``.
    Failure behavior:
        ``TypeError`` when argument container/object types are wrong (e.g.
        ``path`` is a ``str`` or non-sequence, ``grid`` is not a ``Grid | None``,
        or cell coordinates use non-int types such as ``bool``/``float``).
        ``TranslationError`` (a ``ValueError`` subclass) when ``path`` is empty,
        any path cell is out of bounds or on a wall (when ``grid`` is provided),
        consecutive path cells are identical / diagonal / >1 step apart,
        ``initial_heading`` is not in ``N/E/S/W``, or ``fire_target`` has no cell
        4-adjacent to ``path[-1]``.
    """
    if grid is not None and not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid or None, got {type(grid).__name__}")
    if isinstance(path, (str, bytes)) or not isinstance(path, Sequence):
        raise TypeError(f"path must be a sequence of cells, got {type(path).__name__}")

    cells = [_coerce_cell_or_translation_error(item) for item in path]
    if not cells:
        raise TranslationError("path must contain at least the starting robot cell")

    start_heading = _coerce_heading_or_translation_error(initial_heading)

    if grid is not None:
        for index, cell in enumerate(cells):
            _validate_cell_on_grid(grid, cell, label=f"path[{index}]")

    initial_pose = RobotPose(cell=cells[0], heading=start_heading)
    pose = initial_pose
    steps: list[PlannedStep] = []

    for prev_cell, next_cell in zip(cells, cells[1:]):
        try:
            step_dir = direction_between(prev_cell, next_cell)
        except ValueError as exc:
            raise TranslationError(str(exc)) from exc

        for turn_cmd in turns_between_headings(pose.heading, step_dir):
            pose = apply_command_to_pose(pose, turn_cmd)
            steps.append(PlannedStep(cmd=turn_cmd, expected_pose_after=pose))

        pose = apply_command_to_pose(pose, Command.F)
        steps.append(PlannedStep(cmd=Command.F, expected_pose_after=pose))

    faces_fire = False
    if fire_target is not None:
        desired_heading = choose_facing_heading(
            pose.cell,
            pose.heading,
            fire_target,
            grid=grid,
        )
        for turn_cmd in turns_between_headings(pose.heading, desired_heading):
            pose = apply_command_to_pose(pose, turn_cmd)
            steps.append(PlannedStep(cmd=turn_cmd, expected_pose_after=pose))
        faces_fire = True

    commands = [step.cmd.value for step in steps]
    next_command = commands[0] if commands else None
    already_arrived = len(cells) == 1 and fire_target is not None and not steps

    return TranslationResult(
        steps=steps,
        commands=commands,
        next_command=next_command,
        initial_pose=initial_pose,
        final_pose=pose,
        faces_fire=faces_fire,
        already_at_standoff_and_facing_fire=already_arrived,
    )


def _validate_cell_on_grid(grid: Grid, cell: Cell, *, label: str) -> None:
    if not grid.in_bounds(cell):
        raise TranslationError(
            f"{label} = {cell.as_list()} is out of bounds on {grid.size}x{grid.size} grid"
        )
    if grid.is_wall(cell):
        raise TranslationError(f"{label} = {cell.as_list()} lies on a wall")


def _coerce_cell_or_translation_error(cell: CellLike) -> Cell:
    try:
        return coerce_cell(cell)
    except ValueError as exc:
        raise TranslationError(str(exc)) from exc


def _coerce_heading_or_translation_error(heading: Heading | str) -> Heading:
    try:
        return coerce_heading(heading)
    except ValueError as exc:
        raise TranslationError(str(exc)) from exc


def _extract_fire_cells(fire_target: FireTargetInput) -> list[Cell]:
    if isinstance(fire_target, FireCluster):
        if not fire_target.cells:
            raise TranslationError("fire_target FireCluster has no cells")
        return list(fire_target.cells)

    if isinstance(fire_target, Cell):
        return [fire_target]

    if (
        isinstance(fire_target, (tuple, list))
        and len(fire_target) == 2
        and type(fire_target[0]) is int
        and type(fire_target[1]) is int
    ):
        return [Cell(row=fire_target[0], col=fire_target[1])]

    if isinstance(fire_target, (str, bytes, Mapping)) or not isinstance(
        fire_target, Iterable
    ):
        raise TypeError(
            f"fire_target must be a cell, FireCluster, or iterable of cells, got {type(fire_target).__name__}"
        )

    parsed = [_coerce_cell_or_translation_error(item) for item in fire_target]
    if not parsed:
        raise TranslationError("fire_target iterable must not be empty")
    return parsed
