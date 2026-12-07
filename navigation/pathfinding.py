"""Pure 4-directional BFS pathfinding, distance maps, and path turn counting.

Rules enforced in this module:
- Neighbor exploration order is strictly ``(N, E, S, W)`` via ``Grid.neighbors``.
- Blocked cells are walls, out-of-bounds coordinates (handled by ``Grid``), plus
  any caller-supplied ``blocked`` cells (such as fire cells).
- Plain unweighted FIFO BFS only — no turn-weighted search.
- Pure functions: no file I/O, serial I/O, or global state mutation.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Sequence

from navigation.grid import CellLike, Grid, coerce_cell, coerce_heading, direction_between
from shared.models import Cell, Heading

_HEADING_ORDER: tuple[Heading, Heading, Heading, Heading] = (
    Heading.N,
    Heading.E,
    Heading.S,
    Heading.W,
)


def bfs_distance_map(
    grid: Grid,
    start: CellLike,
    blocked: Iterable[CellLike] = (),
) -> dict[Cell, int]:
    """Compute shortest 4-directional step counts from ``start`` to reachable cells.

    Explores neighbors in fixed ``N, E, S, W`` order. Walls and out-of-bounds
    cells are excluded by ``grid``; ``blocked`` supplies additional impassable
    cells (typically all active fire cells).

    Inputs:
        grid: ``Grid`` instance defining bounds and walls.
        start: starting ``Cell`` or ``[row, col]`` coordinate.
        blocked: iterable of blocked ``Cell`` / ``[row, col]`` cells (e.g. fires).
    Outputs:
        Mapping ``{cell: steps_from_start}`` with ``result[start] == 0``.
        Returns ``{}`` if ``start`` is out of bounds, a wall, or in ``blocked``.
    Failure behavior:
        Does **not** raise when ``start`` is out of bounds, on a wall, or on a
        blocked cell (returns ``{}``). Raises ``TypeError``/``ValueError`` only
        if ``grid`` is not a ``Grid`` or coordinates are not valid 2-int pairs.
    """
    if not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid instance, got {type(grid).__name__}")

    start_cell = coerce_cell(start)
    blocked_set = _coerce_blocked_set(blocked)

    if not grid.is_free(start_cell) or start_cell in blocked_set:
        return {}

    distances: dict[Cell, int] = {start_cell: 0}
    queue: deque[Cell] = deque([start_cell])

    while queue:
        current = queue.popleft()
        next_dist = distances[current] + 1
        for neighbor in grid.neighbors(current, free_only=True):
            if neighbor in blocked_set or neighbor in distances:
                continue
            distances[neighbor] = next_dist
            queue.append(neighbor)

    return distances


def bfs_path(
    grid: Grid,
    start: CellLike,
    goal: CellLike,
    blocked: Iterable[CellLike] = (),
) -> list[Cell] | None:
    """Find the shortest 4-directional path from ``start`` to ``goal`` inclusive.

    Uses plain unweighted BFS in fixed ``N, E, S, W`` order so path
    reconstruction is 100% deterministic and matches ``bfs_distance_map``.

    Inputs:
        grid: ``Grid`` instance defining bounds and walls.
        start: starting ``Cell`` or ``[row, col]`` coordinate.
        goal: destination ``Cell`` or ``[row, col]`` coordinate.
        blocked: iterable of blocked ``Cell`` / ``[row, col]`` cells (e.g. fires).
    Outputs:
        Shortest path ``[start, ..., goal]`` (``[start]`` when ``start == goal``),
        or ``None`` if ``start`` or ``goal`` is invalid/blocked or ``goal`` is
        unreachable. Every cell in a returned path is guaranteed in-bounds,
        free (not a wall), and not in ``blocked``.
    Failure behavior:
        Returns ``None`` on unreachable or OOB/wall/blocked ``start`` or ``goal``.
        Raises ``TypeError``/``ValueError`` only on structurally invalid types.
    """
    if not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid instance, got {type(grid).__name__}")

    start_cell = coerce_cell(start)
    goal_cell = coerce_cell(goal)
    blocked_set = _coerce_blocked_set(blocked)

    if not grid.is_free(start_cell) or start_cell in blocked_set:
        return None
    if not grid.is_free(goal_cell) or goal_cell in blocked_set:
        return None
    if start_cell == goal_cell:
        return [start_cell]

    parent: dict[Cell, Cell | None] = {start_cell: None}
    queue: deque[Cell] = deque([start_cell])

    while queue:
        current = queue.popleft()
        for neighbor in grid.neighbors(current, free_only=True):
            if neighbor in blocked_set or neighbor in parent:
                continue
            parent[neighbor] = current
            if neighbor == goal_cell:
                return _reconstruct_path(parent, goal_cell)
            queue.append(neighbor)

    return None


def path_turn_count(path: Sequence[CellLike], heading: Heading | str) -> int:
    """Count the 90-degree turns required to follow ``path`` starting at ``heading``.

    A 90-degree left or right turn counts as ``1``; a 180-degree reversal counts
    as ``2``. Does not add any post-arrival turn (such as facing an adjacent fire
    cell, which belongs to M3 command translation).

    Inputs:
        path: ordered sequence of 4-adjacent ``Cell`` / ``[row, col]`` steps.
            Paths of length 0 or 1 require ``0`` turns.
        heading: initial robot ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
    Outputs:
        Non-negative integer count of 90-degree turns along ``path``.
    Failure behavior:
        ``TypeError``/``ValueError`` if ``heading`` is invalid, ``path`` is a
        ``str``/``bytes`` or not a sequence, or consecutive cells in ``path``
        are not orthogonally adjacent.
    """
    if isinstance(path, (str, bytes)) or not isinstance(path, Sequence):
        raise TypeError(f"path must be a sequence of cells, got {type(path).__name__}")

    current_heading = coerce_heading(heading)
    cells = [coerce_cell(item) for item in path]
    if len(cells) <= 1:
        return 0

    turns = 0
    for prev_cell, next_cell in zip(cells, cells[1:]):
        step_dir = direction_between(prev_cell, next_cell)
        delta = (_HEADING_ORDER.index(step_dir) - _HEADING_ORDER.index(current_heading)) % 4
        turns += min(delta, 4 - delta)
        current_heading = step_dir

    return turns


def _coerce_blocked_set(blocked: Iterable[CellLike]) -> set[Cell]:
    if isinstance(blocked, (str, bytes)) or not isinstance(blocked, Iterable):
        raise TypeError(
            f"blocked must be an iterable of cells, got {type(blocked).__name__}"
        )
    return {coerce_cell(cell) for cell in blocked}


def _reconstruct_path(parent: dict[Cell, Cell | None], goal: Cell) -> list[Cell]:
    chain: list[Cell] = []
    cursor: Cell | None = goal
    while cursor is not None:
        chain.append(cursor)
        cursor = parent[cursor]
    chain.reverse()
    return chain
