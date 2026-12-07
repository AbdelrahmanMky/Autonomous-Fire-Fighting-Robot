"""Arena grid model: bounds, walls, 4-directional movement, headings, and zones.

Coordinate convention (Playbook Rule 1):
- ``[row, col]`` with ``[0, 0]`` at the top-left (North-West) corner.
- ``N`` = up (``row - 1``), ``E`` = right (``col + 1``),
  ``S`` = down (``row + 1``), ``W`` = left (``col - 1``).
- Neighbor iteration order is always fixed as ``(N, E, S, W)`` for determinism.

Map data in ``shared/config.json`` is ``EXAMPLE_UNAPPROVED``. This module performs
no file or serial I/O except when ``Grid.from_config(None)`` delegates to
``shared.config_loader.load_config``.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from types import MappingProxyType
from typing import Any, TypeAlias

from shared.config_loader import load_config
from shared.models import Cell, Heading, ZoneInfo

CellLike: TypeAlias = Cell | tuple[int, int] | list[int]

NEIGHBOR_HEADINGS: tuple[Heading, Heading, Heading, Heading] = (
    Heading.N,
    Heading.E,
    Heading.S,
    Heading.W,
)

_HEADING_DELTAS: dict[Heading, tuple[int, int]] = {
    Heading.N: (-1, 0),
    Heading.E: (0, 1),
    Heading.S: (1, 0),
    Heading.W: (0, -1),
}

_DELTA_TO_HEADING: dict[tuple[int, int], Heading] = {
    delta: heading for heading, delta in _HEADING_DELTAS.items()
}

_DEFAULT_CELL_CM_BY_SIZE: dict[int, int] = {
    5: 30,
    6: 25,
}

_FALLBACK_DEFAULT_ZONE = ZoneInfo(name="default", weight=1.0, water_allowed=True)


def coerce_cell(cell: CellLike) -> Cell:
    """Convert a ``Cell`` or two-integer ``(row, col)`` / ``[row, col]`` to ``Cell``.

    Inputs:
        cell: ``Cell`` instance or a 2-element sequence of strict ``int`` values.
    Outputs:
        A ``Cell(row, col)`` instance. Does not check grid bounds.
    Failure behavior:
        ``TypeError`` or ``ValueError`` if ``cell`` is not a valid two-integer
        coordinate (booleans, floats, strings, and wrong-length sequences fail).
    """
    if isinstance(cell, Cell):
        if type(cell.row) is not int or type(cell.col) is not int:
            raise TypeError(f"Cell coordinates must be int, got {cell!r}")
        return cell
    if isinstance(cell, (tuple, list)):
        if len(cell) != 2:
            raise ValueError(f"Cell coordinate must have length 2, got {cell!r}")
        row, col = cell[0], cell[1]
        if type(row) is not int or type(col) is not int:
            raise TypeError(
                f"Cell coordinates must be strict integers (not bool/float), got {cell!r}"
            )
        return Cell(row=row, col=col)
    raise TypeError(f"Expected Cell or [row, col] pair, got {type(cell).__name__}")


def coerce_heading(heading: Heading | str) -> Heading:
    """Convert a ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"`` string to ``Heading``.

    Inputs:
        heading: ``Heading`` enum member or single-character uppercase string.
    Outputs:
        The matching ``Heading``.
    Failure behavior:
        ``TypeError`` if ``heading`` is not a ``Heading`` or ``str``;
        ``ValueError`` if a string is not one of ``N``, ``E``, ``S``, ``W``.
    """
    if isinstance(heading, Heading):
        return heading
    if not isinstance(heading, str):
        raise TypeError(f"Heading must be Heading or str, got {type(heading).__name__}")
    try:
        return Heading(heading)
    except ValueError as exc:
        raise ValueError(
            f"Invalid heading {heading!r}; expected one of N, E, S, W"
        ) from exc


def turn_left(heading: Heading | str) -> Heading:
    """Return the heading 90° counter-clockwise from ``heading``.

    Inputs:
        heading: ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
    Outputs:
        ``N -> W -> S -> E -> N``.
    Failure behavior:
        ``TypeError`` or ``ValueError`` on invalid heading.
    """
    return coerce_heading(heading).turned(-1)


def turn_right(heading: Heading | str) -> Heading:
    """Return the heading 90° clockwise from ``heading``.

    Inputs:
        heading: ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
    Outputs:
        ``N -> E -> S -> W -> N``.
    Failure behavior:
        ``TypeError`` or ``ValueError`` on invalid heading.
    """
    return coerce_heading(heading).turned(1)


def direction_between(a: CellLike, b: CellLike) -> Heading:
    """Return the cardinal ``Heading`` from cell ``a`` to 4-adjacent cell ``b``.

    Inputs:
        a: origin cell (``Cell`` or ``[row, col]``).
        b: destination cell, which must be orthogonally 1 step from ``a``.
    Outputs:
        ``Heading.N``, ``Heading.E``, ``Heading.S``, or ``Heading.W``.
    Failure behavior:
        ``TypeError``/``ValueError`` if ``a`` or ``b`` is not a valid coordinate,
        or ``ValueError`` if ``a`` and ``b`` are identical, diagonal, or more
        than 1 step apart.
    """
    cell_a = coerce_cell(a)
    cell_b = coerce_cell(b)
    delta = (cell_b.row - cell_a.row, cell_b.col - cell_a.col)
    heading = _DELTA_TO_HEADING.get(delta)
    if heading is None:
        raise ValueError(
            f"Cells {cell_a} and {cell_b} are not orthogonally adjacent (delta={delta})"
        )
    return heading


class Grid:
    """Square occupancy grid with ``0 = free`` and ``1 = wall`` plus zone lookup.

    Can be constructed directly from a plain 2D matrix (``Grid(walls, ...)`` or
    ``Grid.from_matrix(walls, ...)``) or from a shared config dictionary
    (``Grid.from_config(config)``).
    """

    def __init__(
        self,
        walls: Sequence[Sequence[int]],
        *,
        zones: Mapping[str, Mapping[str, Any]] | None = None,
        cell_cm: int | None = None,
    ) -> None:
        """Initialize a ``Grid`` from a square ``0``/``1`` wall matrix.

        Inputs:
            walls: non-empty square 2D sequence where ``0`` is free and ``1`` is
                a wall (booleans are rejected).
            zones: optional mapping matching the ``config["zones"]`` shape. When
                omitted, all cells belong to ``"default"`` (weight 1.0,
                ``water_allowed=True``). When provided without a ``"default"``
                entry, the fallback default zone is added automatically.
            cell_cm: optional cell width in cm. Defaults to 30 for 5×5, 25 for
                6×6, or 25 for other test matrix sizes.
        Outputs:
            Initialized immutable-walls ``Grid``.
        Failure behavior:
            ``ValueError`` or ``TypeError`` if ``walls`` is empty, non-square,
            contains values other than strict int ``0``/``1``, ``cell_cm <= 0``,
            or ``zones`` has invalid weights/flags/out-of-bounds/wall/duplicate cells.
        """
        parsed_walls = _parse_walls_matrix(walls)
        size = len(parsed_walls)

        if cell_cm is None:
            resolved_cm = _DEFAULT_CELL_CM_BY_SIZE.get(size, 25)
        else:
            if type(cell_cm) is not int or cell_cm <= 0:
                raise ValueError(f"cell_cm must be a positive integer, got {cell_cm!r}")
            resolved_cm = cell_cm

        zones_by_name, cell_to_zone = _parse_zones(
            zones,
            size=size,
            walls=parsed_walls,
            require_default=False,
        )

        self._size: int = size
        self._cell_cm: int = resolved_cm
        self._walls: tuple[tuple[int, ...], ...] = parsed_walls
        self._zones: dict[str, ZoneInfo] = zones_by_name
        self._cell_to_zone: dict[Cell, str] = cell_to_zone

    @classmethod
    def from_matrix(
        cls,
        walls: Sequence[Sequence[int]],
        *,
        zones: Mapping[str, Mapping[str, Any]] | None = None,
        cell_cm: int | None = None,
    ) -> Grid:
        """Build a ``Grid`` from a plain 2D wall matrix (used heavily in tests).

        Inputs:
            walls: square ``0``/``1`` matrix.
            zones: optional zone definitions.
            cell_cm: optional cell size in centimeters.
        Outputs:
            A new ``Grid`` instance.
        Failure behavior:
            Same validation errors as ``Grid.__init__``.
        """
        return cls(walls, zones=zones, cell_cm=cell_cm)

    @classmethod
    def from_config(cls, config: Mapping[str, Any] | None = None) -> Grid:
        """Build a ``Grid`` from a shared config dictionary (or default file).

        Inputs:
            config: dictionary containing ``grid`` and ``zones`` sections, or
                ``None`` to load ``shared/config.json`` via ``load_config()``.
        Outputs:
            A validated ``Grid`` for a 5×5 or 6×6 arena.
        Failure behavior:
            ``ConfigError`` if ``config is None`` and loading fails;
            ``ValueError`` or ``TypeError`` if ``grid`` or ``zones`` sections
            are missing, ``grid.size`` is not 5 or 6, ``walls`` does not match
            ``grid.size``, or ``zones.default`` is missing/invalid.
        """
        cfg = load_config() if config is None else config
        if not isinstance(cfg, Mapping):
            raise TypeError(f"config must be a mapping, got {type(cfg).__name__}")

        grid_cfg = cfg.get("grid")
        if not isinstance(grid_cfg, Mapping):
            raise ValueError("config['grid'] must be a mapping")

        size = grid_cfg.get("size")
        if type(size) is not int or size not in (5, 6):
            raise ValueError(f"config grid.size must be 5 or 6, got {size!r}")

        cell_cm = grid_cfg.get("cell_cm")
        if type(cell_cm) is not int or cell_cm <= 0:
            raise ValueError(f"config grid.cell_cm must be a positive int, got {cell_cm!r}")

        raw_walls = grid_cfg.get("walls")
        if not isinstance(raw_walls, Sequence) or isinstance(raw_walls, (str, bytes)):
            raise ValueError("config grid.walls must be a 2D sequence")
        parsed_walls = _parse_walls_matrix(raw_walls)
        if len(parsed_walls) != size:
            raise ValueError(
                f"config grid.walls has size {len(parsed_walls)}, expected {size}"
            )

        raw_zones = cfg.get("zones")
        if not isinstance(raw_zones, Mapping):
            raise ValueError("config['zones'] must be a mapping")

        zones_by_name, cell_to_zone = _parse_zones(
            raw_zones,
            size=size,
            walls=parsed_walls,
            require_default=True,
        )

        instance = cls.__new__(cls)
        instance._size = size
        instance._cell_cm = cell_cm
        instance._walls = parsed_walls
        instance._zones = zones_by_name
        instance._cell_to_zone = cell_to_zone
        return instance

    @property
    def size(self) -> int:
        """Side length ``N`` of the ``N x N`` grid."""
        return self._size

    @property
    def rows(self) -> int:
        """Number of rows in the grid (equal to ``size``)."""
        return self._size

    @property
    def cols(self) -> int:
        """Number of columns in the grid (equal to ``size``)."""
        return self._size

    @property
    def cell_cm(self) -> int:
        """Physical side length of one cell in centimeters."""
        return self._cell_cm

    @property
    def walls(self) -> tuple[tuple[int, ...], ...]:
        """Immutable 2D wall matrix (``0`` = free, ``1`` = wall)."""
        return self._walls

    @property
    def zones(self) -> Mapping[str, ZoneInfo]:
        """Read-only view of configured ``ZoneInfo`` objects keyed by zone name."""
        return MappingProxyType(self._zones)

    def in_bounds(self, cell: CellLike) -> bool:
        """Return ``True`` iff ``cell`` lies within ``[0, size) x [0, size)``.

        Inputs:
            cell: ``Cell`` or ``[row, col]`` integer pair.
        Outputs:
            ``True`` when in bounds, ``False`` otherwise.
        Failure behavior:
            ``TypeError``/``ValueError`` only when ``cell`` is not a 2-int coordinate.
        """
        c = coerce_cell(cell)
        return 0 <= c.row < self._size and 0 <= c.col < self._size

    def is_free(self, cell: CellLike) -> bool:
        """Return ``True`` iff ``cell`` is in bounds and not a wall (``0``).

        Inputs:
            cell: ``Cell`` or ``[row, col]`` integer pair.
        Outputs:
            ``True`` for traversable cells; ``False`` for walls or out-of-bounds.
        Failure behavior:
            ``TypeError``/``ValueError`` only when ``cell`` is not a 2-int coordinate.
        """
        c = coerce_cell(cell)
        return self.in_bounds(c) and self._walls[c.row][c.col] == 0

    def is_wall(self, cell: CellLike) -> bool:
        """Return ``True`` iff ``cell`` is in bounds and marked as a wall (``1``).

        Inputs:
            cell: ``Cell`` or ``[row, col]`` integer pair.
        Outputs:
            ``True`` for in-bounds wall cells; ``False`` for free or out-of-bounds cells.
        Failure behavior:
            ``TypeError``/``ValueError`` only when ``cell`` is not a 2-int coordinate.
        """
        c = coerce_cell(cell)
        return self.in_bounds(c) and self._walls[c.row][c.col] == 1

    @staticmethod
    def step(cell: CellLike, heading: Heading | str) -> Cell:
        """Return the coordinate one step from ``cell`` in ``heading`` direction.

        Does not clip or reject out-of-bounds results so callers can test the
        stepped coordinate with ``in_bounds`` and ``is_free``.

        Inputs:
            cell: starting ``Cell`` or ``[row, col]``.
            heading: ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        Outputs:
            The adjacent ``Cell``.
        Failure behavior:
            ``TypeError``/``ValueError`` on invalid coordinate or heading.
        """
        c = coerce_cell(cell)
        h = coerce_heading(heading)
        d_row, d_col = _HEADING_DELTAS[h]
        return Cell(row=c.row + d_row, col=c.col + d_col)

    @staticmethod
    def turn_left(heading: Heading | str) -> Heading:
        """Return the heading 90° counter-clockwise from ``heading``.

        Inputs:
            heading: ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        Outputs:
            Rotated ``Heading``.
        Failure behavior:
            ``TypeError``/``ValueError`` on invalid heading.
        """
        return turn_left(heading)

    @staticmethod
    def turn_right(heading: Heading | str) -> Heading:
        """Return the heading 90° clockwise from ``heading``.

        Inputs:
            heading: ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        Outputs:
            Rotated ``Heading``.
        Failure behavior:
            ``TypeError``/``ValueError`` on invalid heading.
        """
        return turn_right(heading)

    @staticmethod
    def direction_between(a: CellLike, b: CellLike) -> Heading:
        """Return the cardinal ``Heading`` from ``a`` to 4-adjacent cell ``b``.

        Inputs:
            a: origin cell.
            b: orthogonally adjacent target cell.
        Outputs:
            ``Heading`` in ``(N, E, S, W)``.
        Failure behavior:
            ``TypeError``/``ValueError`` if coordinates are invalid or not 4-adjacent.
        """
        return direction_between(a, b)

    def neighbors(self, cell: CellLike, *, free_only: bool = True) -> list[Cell]:
        """Return 4-connected neighbors of ``cell`` in fixed ``N, E, S, W`` order.

        Inputs:
            cell: in-bounds origin ``Cell`` or ``[row, col]``.
            free_only: when ``True`` (default), exclude wall cells; when
                ``False``, include all in-bounds orthogonal neighbors.
        Outputs:
            List of ``Cell`` objects ordered ``N, E, S, W``. Diagonal cells are
            never included.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``cell`` is invalid or out of bounds.
        """
        origin = coerce_cell(cell)
        if not self.in_bounds(origin):
            raise ValueError(
                f"Cannot query neighbors of out-of-bounds cell {origin} on {self._size}x{self._size} grid"
            )
        result: list[Cell] = []
        for heading in NEIGHBOR_HEADINGS:
            candidate = self.step(origin, heading)
            if not self.in_bounds(candidate):
                continue
            if free_only and not self.is_free(candidate):
                continue
            result.append(candidate)
        return result

    def zone_name(self, cell: CellLike) -> str:
        """Return the configured zone name for ``cell`` (or ``"default"``).

        Inputs:
            cell: in-bounds ``Cell`` or ``[row, col]``.
        Outputs:
            Zone name string.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``cell`` is invalid or out of bounds.
        """
        c = coerce_cell(cell)
        if not self.in_bounds(c):
            raise ValueError(
                f"Cannot look up zone for out-of-bounds cell {c} on {self._size}x{self._size} grid"
            )
        return self._cell_to_zone.get(c, "default")

    def zone_for_cell(self, cell: CellLike) -> ZoneInfo:
        """Return the ``ZoneInfo`` for ``cell`` (falling back to ``"default"``).

        Inputs:
            cell: in-bounds ``Cell`` or ``[row, col]``.
        Outputs:
            ``ZoneInfo(name, weight, water_allowed)``.
        Failure behavior:
            ``TypeError``/``ValueError`` if ``cell`` is invalid or out of bounds.
        """
        return self._zones[self.zone_name(cell)]

    def zone_info(self, name: str) -> ZoneInfo:
        """Return ``ZoneInfo`` for a named zone or ``"default"``.

        Inputs:
            name: zone key string.
        Outputs:
            Matching ``ZoneInfo``.
        Failure behavior:
            ``KeyError`` if ``name`` is not present in this grid's zones.
        """
        if name not in self._zones:
            raise KeyError(f"Unknown zone {name!r}")
        return self._zones[name]


def _parse_walls_matrix(walls: Sequence[Sequence[int]]) -> tuple[tuple[int, ...], ...]:
    if not isinstance(walls, Sequence) or isinstance(walls, (str, bytes)):
        raise TypeError(f"walls must be a 2D sequence, got {type(walls).__name__}")
    size = len(walls)
    if size == 0:
        raise ValueError("walls matrix must not be empty")

    rows: list[tuple[int, ...]] = []
    for r_idx, row in enumerate(walls):
        if not isinstance(row, Sequence) or isinstance(row, (str, bytes)):
            raise TypeError(f"walls[{r_idx}] must be a sequence, got {type(row).__name__}")
        if len(row) != size:
            raise ValueError(
                f"walls must be square ({size}x{size}), but walls[{r_idx}] has length {len(row)}"
            )
        parsed_row: list[int] = []
        for c_idx, val in enumerate(row):
            if type(val) is not int or val not in (0, 1):
                raise ValueError(
                    f"walls[{r_idx}][{c_idx}] must be int 0 (free) or 1 (wall), got {val!r}"
                )
            parsed_row.append(val)
        rows.append(tuple(parsed_row))
    return tuple(rows)


def _parse_zones(
    raw_zones: Mapping[str, Mapping[str, Any]] | None,
    *,
    size: int,
    walls: tuple[tuple[int, ...], ...],
    require_default: bool,
) -> tuple[dict[str, ZoneInfo], dict[Cell, str]]:
    if raw_zones is None:
        return {"default": _FALLBACK_DEFAULT_ZONE}, {}

    if not isinstance(raw_zones, Mapping):
        raise TypeError(f"zones must be a mapping, got {type(raw_zones).__name__}")

    if require_default and "default" not in raw_zones:
        raise ValueError("zones.default is required")

    zones_by_name: dict[str, ZoneInfo] = {}
    cell_to_zone: dict[Cell, str] = {}

    for name, spec in raw_zones.items():
        if not isinstance(name, str) or not name:
            raise ValueError(f"Zone name must be a non-empty string, got {name!r}")
        if not isinstance(spec, Mapping):
            raise TypeError(f"zones.{name} must be a mapping, got {type(spec).__name__}")

        if "weight" not in spec or "water_allowed" not in spec:
            raise ValueError(f"zones.{name} requires 'weight' and 'water_allowed'")

        raw_weight = spec["weight"]
        if isinstance(raw_weight, bool) or not isinstance(raw_weight, (int, float)):
            raise TypeError(f"zones.{name}.weight must be numeric, got {raw_weight!r}")
        weight = float(raw_weight)
        if not math.isfinite(weight):
            raise ValueError(f"zones.{name}.weight must be finite, got {raw_weight!r}")

        water_allowed = spec["water_allowed"]
        if not isinstance(water_allowed, bool):
            raise TypeError(
                f"zones.{name}.water_allowed must be bool, got {type(water_allowed).__name__}"
            )

        zones_by_name[name] = ZoneInfo(
            name=name,
            weight=weight,
            water_allowed=water_allowed,
        )

        cells = spec.get("cells")
        if name == "default":
            if cells:
                raise ValueError("zones.default must not list cells")
            continue

        if not isinstance(cells, Sequence) or isinstance(cells, (str, bytes)) or len(cells) == 0:
            raise ValueError(f"zones.{name}.cells must be a non-empty sequence of [row, col]")

        for idx, raw_cell in enumerate(cells):
            cell = coerce_cell(raw_cell)
            if not (0 <= cell.row < size and 0 <= cell.col < size):
                raise ValueError(
                    f"zones.{name}.cells[{idx}] = {cell.as_list()} is out of bounds on {size}x{size} grid"
                )
            if walls[cell.row][cell.col] == 1:
                raise ValueError(
                    f"zones.{name}.cells[{idx}] = {cell.as_list()} lies on a wall"
                )
            existing = cell_to_zone.get(cell)
            if existing is not None:
                raise ValueError(
                    f"zones.{name}.cells[{idx}] = {cell.as_list()} already belongs to zones.{existing}"
                )
            cell_to_zone[cell] = name

    if "default" not in zones_by_name:
        zones_by_name["default"] = _FALLBACK_DEFAULT_ZONE

    return zones_by_name, cell_to_zone
