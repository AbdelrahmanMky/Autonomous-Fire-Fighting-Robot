"""Shared virtual arena (`SimulatedWorld`) for mock vision and mock Arduino (M6).

**SOFTWARE SIMULATION TOOL ONLY**: ``SimulatedWorld`` models discrete grid motion
and multi-tick fire extinguishing in memory for software tests and Member 3's
Simulation Mode. It is **never** imported by production modules (``navigation/``,
``bluetooth/``, ``shared/``) and proves nothing about physical robot hardware.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
import copy
from typing import Any, Literal

from navigation.command_translator import RobotPose
from navigation.grid import CellLike, Grid, coerce_cell, coerce_heading
from shared.models import Cell, Command, Heading

DEFAULT_SPRAY_TICKS_TO_EXTINGUISH: int = 2  # EXAMPLE simulation constant


class SimulatedWorld:
    """Deterministic virtual arena implementing ``bluetooth.mock_arduino.WorldHook``.

    Both ``MockVisionProvider`` and ``MockArduinoTransport(world=...)`` share a
    single ``SimulatedWorld`` instance during closed-loop simulation runs so
    ``F/L/R`` updates the observed vision pose, walls/hidden obstacles trigger
    ``O``, facing a fire triggers ``B``, and spraying ``W`` extinguishes the fire
    cell ahead after ``spray_ticks_to_extinguish`` ticks.
    """

    def __init__(
        self,
        walls: Sequence[Sequence[int]] | Grid,
        *,
        zones: Mapping[str, Mapping[str, Any]] | None = None,
        fires: Iterable[CellLike] = (),
        robot_cell: CellLike = (0, 0),
        robot_heading: Heading | str = Heading.N,
        robot_visible: bool = True,
        hidden_obstacles: Iterable[CellLike] = (),
        spray_ticks_to_extinguish: int = DEFAULT_SPRAY_TICKS_TO_EXTINGUISH,
        smoke: bool = False,
    ) -> None:
        """Construct a ``SimulatedWorld`` from a wall matrix (or ``Grid``) and state.

        Inputs:
            walls: square ``0``/``1`` matrix or an existing ``Grid``.
            zones: optional zone mapping when ``walls`` is a raw matrix.
            fires: initial fire cell coordinates.
            robot_cell: starting ``Cell`` or ``[row, col]`` (must be in-bounds and
                not on a map wall).
            robot_heading: starting ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
            robot_visible: whether ``MockVisionProvider`` reports ``detected=True``.
            hidden_obstacles: cells that are free on ``grid`` (``0``) yet
                physically blocked in the arena, causing ``F`` into them to
                return ``"OBSTACLE"``.
            spray_ticks_to_extinguish: positive integer spray ticks required to
                clear one fire cell directly ahead (default ``2``, EXAMPLE).
            smoke: when ``True`` and no fires remain, mock vision reports
                ``status="SMOKE"``.
        Outputs:
            Initialized deterministic ``SimulatedWorld``.
        Failure behavior:
            ``TypeError``/``ValueError`` on invalid matrix, out-of-bounds/wall
            ``robot_cell``, invalid ``robot_heading``, or ``spray_ticks_to_extinguish <= 0``.
        """
        if isinstance(walls, Grid):
            grid = walls
        else:
            grid = Grid.from_matrix(walls, zones=zones)

        if type(spray_ticks_to_extinguish) is not int or spray_ticks_to_extinguish <= 0:
            raise ValueError(
                f"spray_ticks_to_extinguish must be a positive int, got {spray_ticks_to_extinguish!r}"
            )
        if type(robot_visible) is not bool:
            raise TypeError("robot_visible must be a bool")
        if type(smoke) is not bool:
            raise TypeError("smoke must be a bool")

        start_cell = coerce_cell(robot_cell)
        if not grid.in_bounds(start_cell):
            raise ValueError(
                f"robot_cell {start_cell.as_list()} is out of bounds on {grid.size}x{grid.size} grid"
            )
        if grid.is_wall(start_cell):
            raise ValueError(f"robot_cell {start_cell.as_list()} lies on a wall")

        start_heading = coerce_heading(robot_heading)
        parsed_fires = {coerce_cell(c) for c in fires}
        parsed_obstacles = {coerce_cell(c) for c in hidden_obstacles}
        for obs in parsed_obstacles:
            if not grid.in_bounds(obs):
                raise ValueError(
                    f"hidden_obstacle {obs.as_list()} is out of bounds on {grid.size}x{grid.size} grid"
                )

        self._grid: Grid = grid
        self._fires: set[Cell] = parsed_fires
        self._hidden_obstacles: set[Cell] = parsed_obstacles
        self._robot_cell: Cell = start_cell
        self._robot_heading: Heading = start_heading
        self._robot_visible: bool = robot_visible
        self._spray_ticks_to_extinguish: int = spray_ticks_to_extinguish
        self._smoke: bool = smoke

        self._pump_on: bool = False
        self._spray_progress: dict[Cell, int] = {}
        self._violations: list[dict[str, Any]] = []
        self._wasted_spray: list[dict[str, Any]] = []
        self._history: list[dict[str, Any]] = []

    @property
    def grid(self) -> Grid:
        """Underlying arena ``Grid``."""
        return self._grid

    @property
    def robot_cell(self) -> Cell:
        """Current robot ``Cell``."""
        return self._robot_cell

    @property
    def robot_heading(self) -> Heading:
        """Current robot ``Heading``."""
        return self._robot_heading

    @property
    def pose(self) -> RobotPose:
        """Current ``RobotPose(cell, heading)``."""
        return RobotPose(cell=self._robot_cell, heading=self._robot_heading)

    @property
    def robot_visible(self) -> bool:
        """Whether ArUco detection is currently visible to mock vision."""
        return self._robot_visible

    @property
    def smoke(self) -> bool:
        """Whether ambient smoke is present when ``fires`` is empty."""
        return self._smoke

    @property
    def pump_on(self) -> bool:
        """Whether the simulated water pump is currently active."""
        return self._pump_on

    @property
    def fires(self) -> list[Cell]:
        """Sorted list of currently active fire ``Cell``s."""
        return sorted(self._fires)

    @property
    def hidden_obstacles(self) -> list[Cell]:
        """Sorted list of hidden physical obstacle ``Cell``s."""
        return sorted(self._hidden_obstacles)

    @property
    def violations(self) -> list[dict[str, Any]]:
        """Deep-copied list of safety violations (such as driving onto a fire cell)."""
        return copy.deepcopy(self._violations)

    @property
    def wasted_spray(self) -> list[dict[str, Any]]:
        """Deep-copied list of spray ticks executed with no fire cell directly ahead."""
        return copy.deepcopy(self._wasted_spray)

    @property
    def history(self) -> list[dict[str, Any]]:
        """Deep-copied log of applied commands and outcomes."""
        return copy.deepcopy(self._history)

    @property
    def spray_ticks_to_extinguish(self) -> int:
        """Number of spray ticks required to extinguish one fire cell ahead."""
        return self._spray_ticks_to_extinguish

    def hide_robot(self, hidden: bool = True) -> None:
        """Hide or reveal the robot in ``MockVisionProvider`` outputs.

        Inputs:
            hidden: ``True`` -> ``robot={"detected": False}``; ``False`` -> visible.
        Outputs: none.
        Failure behavior:
            ``TypeError`` if ``hidden`` is not a ``bool``.
        """
        if type(hidden) is not bool:
            raise TypeError("hidden must be a bool")
        self._robot_visible = not hidden

    def set_smoke(self, active: bool) -> None:
        """Set whether ambient smoke is reported when no fire cells are active.

        Inputs:
            active: strict ``bool``.
        Outputs: none.
        Failure behavior:
            ``TypeError`` if ``active`` is not a ``bool``.
        """
        if type(active) is not bool:
            raise TypeError("active must be a bool")
        self._smoke = active

    def add_fire(self, cell: CellLike) -> None:
        """Add a fire cell to the arena.

        Inputs:
            cell: ``Cell`` or ``[row, col]``.
        Outputs: none.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``cell`` is not a valid 2-int coordinate.
        """
        self._fires.add(coerce_cell(cell))

    def remove_fire(self, cell: CellLike) -> None:
        """Remove a fire cell (if present) and clear its partial spray progress.

        Inputs:
            cell: ``Cell`` or ``[row, col]``.
        Outputs: none.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``cell`` is not a valid 2-int coordinate.
        """
        c = coerce_cell(cell)
        self._fires.discard(c)
        self._spray_progress.pop(c, None)

    def flame_ahead(self) -> bool:
        """Return ``True`` iff the cell directly in front of the robot is on fire.

        Inputs: none.
        Outputs: ``bool``.
        Failure behavior: none.
        """
        ahead = Grid.step(self._robot_cell, self._robot_heading)
        return ahead in self._fires

    def tick(self) -> None:
        """Advance one simulation spray tick while ``pump_on`` is ``True``.

        If ``pump_on`` is ``False``, this is a no-op. If ``pump_on`` is ``True``
        and a fire cell is directly ahead, increments spray progress toward
        ``spray_ticks_to_extinguish``; otherwise records an entry in ``wasted_spray``.

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        if self._pump_on:
            self._advance_spray_tick()

    def apply(self, cmd: str) -> Literal["OK", "OBSTACLE"]:
        """Execute one Arduino protocol byte on the virtual robot and arena.

        - ``L`` / ``R``: rotate 90° left / right via ``Grid`` helpers -> ``"OK"``.
        - ``F``: if destination is out of bounds, a wall, or a hidden obstacle ->
          ``"OBSTACLE"`` with pose unchanged; otherwise move 1 cell -> ``"OK"``
          (recording a ``violations`` entry if the destination is an active fire).
        - ``S``: emergency stop (no pose change) -> ``"OK"``.
        - ``W``: turn ``pump_on = True`` and advance 1 spray tick -> ``"OK"``.
        - ``X``: turn ``pump_on = False`` -> ``"OK"``.

        Inputs:
            cmd: single-character protocol command in ``{F, L, R, S, W, X}``.
        Outputs:
            ``"OK"`` or ``"OBSTACLE"``.
        Failure behavior:
            ``ValueError`` if ``cmd`` is not a valid ``Command``.
        """
        parsed = Command.parse(cmd)
        outcome: Literal["OK", "OBSTACLE"] = "OK"

        if parsed is Command.L:
            self._robot_heading = Grid.turn_left(self._robot_heading)
        elif parsed is Command.R:
            self._robot_heading = Grid.turn_right(self._robot_heading)
        elif parsed is Command.F:
            dest = Grid.step(self._robot_cell, self._robot_heading)
            if (
                not self._grid.in_bounds(dest)
                or self._grid.is_wall(dest)
                or dest in self._hidden_obstacles
            ):
                outcome = "OBSTACLE"
            else:
                self._robot_cell = dest
                if dest in self._fires:
                    self._violations.append(
                        {
                            "type": "ENTERED_FIRE_CELL",
                            "cell": dest.as_list(),
                            "step": len(self._history),
                        }
                    )
        elif parsed is Command.S:
            pass
        elif parsed is Command.W:
            self._pump_on = True
            self._advance_spray_tick()
        elif parsed is Command.X:
            self._pump_on = False

        self._history.append(
            {
                "cmd": parsed.value,
                "outcome": outcome,
                "pose_after": self.pose.as_dict(),
                "pump_on": self._pump_on,
            }
        )
        return outcome

    def snapshot(self) -> dict[str, Any]:
        """Return an isolated deep-copied dictionary of the full world state.

        Inputs: none.
        Outputs:
            Dictionary containing ``pose``, ``robot_visible``, ``smoke``,
            ``fires``, ``hidden_obstacles``, ``pump_on``, ``violations``,
            ``wasted_spray``, and ``history``.
        Failure behavior: none.
        """
        return {
            "pose": self.pose.as_dict(),
            "robot_visible": self._robot_visible,
            "smoke": self._smoke,
            "fires": [cell.as_list() for cell in self.fires],
            "hidden_obstacles": [cell.as_list() for cell in self.hidden_obstacles],
            "pump_on": self._pump_on,
            "violations": copy.deepcopy(self._violations),
            "wasted_spray": copy.deepcopy(self._wasted_spray),
            "history": copy.deepcopy(self._history),
        }

    def _advance_spray_tick(self) -> None:
        ahead = Grid.step(self._robot_cell, self._robot_heading)
        if ahead in self._fires:
            count = self._spray_progress.get(ahead, 0) + 1
            if count >= self._spray_ticks_to_extinguish:
                self._fires.discard(ahead)
                self._spray_progress.pop(ahead, None)
            else:
                self._spray_progress[ahead] = count
        else:
            self._wasted_spray.append(
                {
                    "robot_cell": self._robot_cell.as_list(),
                    "robot_heading": self._robot_heading.value,
                    "ahead_cell": ahead.as_list(),
                    "step": len(self._history),
                }
            )
