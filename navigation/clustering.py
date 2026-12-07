"""4-directional connected-components clustering for detected fire cells.

Rules implemented here:
- 4-directional adjacency only (``N, E, S, W``); diagonal fire cells are **not**
  merged into the same cluster.
- Duplicate fire cells are deduplicated.
- Fire cells that are out of bounds, on walls, or malformed are dropped and
  reported in ``warnings`` (and logged).
- Cluster ordering and IDs are deterministic: each cluster's ``cells`` are sorted
  by ``(row, col)``, clusters are ordered by their smallest ``(row, col)`` cell,
  and ``id`` values are assigned ``0 .. k-1``.
- Multi-zone rule:
  - ``cluster.water_allowed`` is the logical ``AND`` of ``water_allowed`` across
    every zone touched by the cluster's cells.
  - ``cluster.zone`` is the touched zone with the highest ``weight`` (ties broken
    alphabetically by zone name).
  - Cells in no named zone use ``"default"``.
- ``candidate_standoff_cells`` are sorted free, in-bounds, non-fire cells
  4-adjacent to any cell in the cluster.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import dataclass
import logging
import math
from typing import Any, TypeAlias

from navigation.grid import Grid, coerce_cell
from shared.models import Cell, FireCluster, ZoneInfo

logger = logging.getLogger(__name__)

FireCellInput: TypeAlias = Cell | tuple[int, int] | list[int] | Mapping[str, Any]


@dataclass(frozen=True)
class ClusteringResult:
    """Output of ``cluster_fires``: deterministic clusters plus non-fatal warnings.

    Supports both attribute access (``result.clusters``, ``result.warnings``)
    and two-tuple unpacking (``clusters, warnings = cluster_fires(...)``).
    """

    clusters: list[FireCluster]
    warnings: list[str]

    def __iter__(self) -> Iterator[list[FireCluster] | list[str]]:
        """Yield ``(clusters, warnings)`` for convenient unpacking.

        Inputs: none.
        Outputs: iterator over ``self.clusters`` then ``self.warnings``.
        Failure behavior: none.
        """
        yield self.clusters
        yield self.warnings


def cluster_fires(
    grid: Grid,
    fire_cells: Iterable[FireCellInput],
    *,
    min_fire_conf: float = 0.0,
) -> ClusteringResult:
    """Group valid fire cells into 4-connected ``FireCluster`` objects.

    Inputs:
        grid: ``Grid`` providing bounds, wall occupancy, 4-neighbors, and zones.
        fire_cells: iterable of ``Cell``, ``[row, col]`` / ``(row, col)``, or
            vision dicts ``{"row": int, "col": int, "conf": float}``.
        min_fire_conf: optional confidence threshold in ``[0.0, 1.0]`` applied
            when an input dict includes ``"conf"``. Defaults to ``0.0``.
    Outputs:
        ``ClusteringResult(clusters, warnings)`` where ``clusters`` are ordered
        deterministically by smallest ``(row, col)`` cell with IDs ``0 .. k-1``,
        and ``warnings`` describes any dropped out-of-bounds, wall, or malformed
        fire cells.
    Failure behavior:
        ``TypeError`` if ``grid`` is not a ``Grid`` or ``fire_cells`` is not an
        iterable (or is a ``str``/``bytes``); ``ValueError`` if ``min_fire_conf``
        is outside ``[0.0, 1.0]``. Individual bad fire entries do not raise —
        they are dropped and recorded in ``warnings``.
    """
    if not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid instance, got {type(grid).__name__}")
    if isinstance(fire_cells, (str, bytes)) or not isinstance(fire_cells, Iterable):
        raise TypeError(
            f"fire_cells must be an iterable of coordinates/dicts, got {type(fire_cells).__name__}"
        )
    if (
        isinstance(min_fire_conf, bool)
        or not isinstance(min_fire_conf, (int, float))
        or not math.isfinite(float(min_fire_conf))
        or not (0.0 <= float(min_fire_conf) <= 1.0)
    ):
        raise ValueError(
            f"min_fire_conf must be a finite number in [0, 1], got {min_fire_conf!r}"
        )

    threshold = float(min_fire_conf)
    warnings: list[str] = []
    seen_coords: set[Cell] = set()
    valid_fire_set: set[Cell] = set()

    for index, raw_item in enumerate(fire_cells):
        parsed = _extract_fire_cell(raw_item, index=index, threshold=threshold, warnings=warnings)
        if parsed is None:
            continue
        if parsed in seen_coords:
            continue
        seen_coords.add(parsed)

        if not grid.in_bounds(parsed):
            msg = (
                f"FIRE_OUT_OF_BOUNDS: dropped fire cell [{parsed.row}, {parsed.col}] "
                f"outside {grid.size}x{grid.size} grid"
            )
            logger.warning("%s", msg)
            warnings.append(msg)
            continue

        if grid.is_wall(parsed):
            msg = (
                f"FIRE_ON_WALL: dropped fire cell [{parsed.row}, {parsed.col}] "
                f"because cell is a wall"
            )
            logger.warning("%s", msg)
            warnings.append(msg)
            continue

        valid_fire_set.add(parsed)

    if not valid_fire_set:
        return ClusteringResult(clusters=[], warnings=warnings)

    visited: set[Cell] = set()
    components: list[list[Cell]] = []

    for start in sorted(valid_fire_set):
        if start in visited:
            continue
        visited.add(start)
        queue: deque[Cell] = deque([start])
        component: list[Cell] = []

        while queue:
            current = queue.popleft()
            component.append(current)
            for neighbor in grid.neighbors(current, free_only=True):
                if neighbor in valid_fire_set and neighbor not in visited:
                    visited.add(neighbor)
                    queue.append(neighbor)

        components.append(sorted(component))

    components.sort(key=lambda cells: cells[0])

    clusters: list[FireCluster] = []
    for cluster_id, comp_cells in enumerate(components):
        zone_name, water_allowed = _resolve_cluster_zone(grid, comp_cells)
        standoff_candidates = _compute_standoff_candidates(
            grid,
            comp_cells,
            valid_fire_set=valid_fire_set,
        )
        clusters.append(
            FireCluster(
                id=cluster_id,
                cells=comp_cells,
                size=len(comp_cells),
                zone=zone_name,
                water_allowed=water_allowed,
                candidate_standoff_cells=standoff_candidates,
            )
        )

    return ClusteringResult(clusters=clusters, warnings=warnings)


def _extract_fire_cell(
    raw_item: FireCellInput,
    *,
    index: int,
    threshold: float,
    warnings: list[str],
) -> Cell | None:
    if isinstance(raw_item, Mapping):
        if "row" not in raw_item or "col" not in raw_item:
            msg = (
                f"INVALID_FIRE_CELL: fire_cells[{index}] is missing 'row' or 'col': {raw_item!r}"
            )
            logger.warning("%s", msg)
            warnings.append(msg)
            return None
        try:
            cell = coerce_cell((raw_item["row"], raw_item["col"]))
        except (TypeError, ValueError) as exc:
            msg = f"INVALID_FIRE_CELL: fire_cells[{index}] has invalid coordinates ({exc})"
            logger.warning("%s", msg)
            warnings.append(msg)
            return None

        if "conf" in raw_item and raw_item["conf"] is not None:
            raw_conf = raw_item["conf"]
            if (
                isinstance(raw_conf, bool)
                or not isinstance(raw_conf, (int, float))
                or not math.isfinite(float(raw_conf))
                or not (0.0 <= float(raw_conf) <= 1.0)
            ):
                msg = (
                    f"INVALID_FIRE_CONF: fire_cells[{index}] has conf={raw_conf!r} outside [0, 1]"
                )
                logger.warning("%s", msg)
                warnings.append(msg)
                return None
            if float(raw_conf) < threshold:
                return None
        return cell

    try:
        return coerce_cell(raw_item)
    except (TypeError, ValueError) as exc:
        msg = f"INVALID_FIRE_CELL: fire_cells[{index}] is malformed ({exc})"
        logger.warning("%s", msg)
        warnings.append(msg)
        return None


def _resolve_cluster_zone(grid: Grid, cells: list[Cell]) -> tuple[str, bool]:
    touched: dict[str, ZoneInfo] = {}
    for cell in cells:
        info = grid.zone_for_cell(cell)
        touched[info.name] = info

    water_allowed = all(info.water_allowed for info in touched.values())
    winning_zone = min(
        touched.values(),
        key=lambda info: (-info.weight, info.name),
    )
    return winning_zone.name, water_allowed


def _compute_standoff_candidates(
    grid: Grid,
    cluster_cells: list[Cell],
    *,
    valid_fire_set: set[Cell],
) -> list[Cell]:
    standoffs: set[Cell] = set()
    for cell in cluster_cells:
        for neighbor in grid.neighbors(cell, free_only=True):
            if neighbor not in valid_fire_set:
                standoffs.add(neighbor)
    return sorted(standoffs)
