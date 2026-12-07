"""Standoff selection and multi-fire priority scoring (M2).

Rules enforced in this module:
- Priority weights ``w1, w2, w3`` are loaded and validated from
  ``config["priority"]`` (values in ``shared/config.json`` remain
  ``EXAMPLE_UNAPPROVED``).
- Exactly **one** ``bfs_distance_map`` is computed from the robot position across
  all clusters, with **all** fire cells blocked.
- Per-cluster standoff selection considers ``cluster.candidate_standoff_cells``
  that appear in the robot's distance map, choosing:
  smallest BFS distance -> fewest 90-degree turns (``path_turn_count``) ->
  smallest ``row`` -> smallest ``col``.
- Clusters with zero reachable standoff candidates are excluded from selection
  and recorded in ``unreachable_clusters`` with reason
  ``"NO_REACHABLE_STANDOFF"``.
- Score formula:
  ``score = w1 * zone_weight + w2 * fire_size - w3 * bfs_distance``
  compared after rounding to 9 decimal places to eliminate floating-point noise.
- Deterministic target selection order:
  highest ``score`` -> smaller ``distance`` -> larger ``size`` ->
  higher ``zone_weight`` -> smallest ``(row, col)`` of the cluster's first cell.
- ``navigation.skip_water_forbidden_if_alternatives`` (default ``False``):
  when ``True`` and at least one reachable cluster has ``water_allowed == True``,
  clusters with ``water_allowed == False`` are excluded from ``selected`` while
  remaining listed in ``ranked``.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
import logging
import math
from typing import Any

from navigation.grid import CellLike, Grid, coerce_cell, coerce_heading
from navigation.pathfinding import bfs_distance_map, bfs_path, path_turn_count
from shared.config_loader import ConfigError, load_config
from shared.models import Cell, ErrorCode, FireCluster, Heading

logger = logging.getLogger(__name__)

SCORE_ROUND_DECIMALS: int = 9
NO_REACHABLE_STANDOFF_REASON: str = ErrorCode.NO_REACHABLE_STANDOFF.value


class PriorityConfigError(ConfigError, ValueError):
    """Raised when ``config["priority"]`` or relevant navigation flags are invalid."""


@dataclass(frozen=True)
class PriorityWeights:
    """Validated priority formula coefficients ``(w1, w2, w3)``.

    Values shipped in ``shared/config.json`` are ``EXAMPLE_UNAPPROVED``.
    """

    w1: float
    w2: float
    w3: float


@dataclass(frozen=True)
class StandoffChoice:
    """Best reachable standoff cell and shortest path for one ``FireCluster``."""

    standoff_cell: Cell
    path: list[Cell]
    distance: int
    turns: int


@dataclass(frozen=True)
class ScoredCluster:
    """A reachable ``FireCluster`` paired with its best standoff, path, and score."""

    cluster: FireCluster
    standoff_cell: Cell
    path: list[Cell]
    distance: int
    turns: int
    zone_weight: float
    score: float

    @property
    def water_allowed(self) -> bool:
        """Whether spraying water is allowed for ``self.cluster``."""
        return self.cluster.water_allowed

    def as_dict(self) -> dict[str, object]:
        """Serialize this ranked candidate for inspection or state reporting.

        Inputs: none.
        Outputs: JSON-serializable dict with cluster, standoff, path, distance,
        turns, zone_weight, and score.
        Failure behavior: none.
        """
        return {
            "cluster": self.cluster.as_dict(),
            "standoff_cell": self.standoff_cell.as_list(),
            "path": [cell.as_list() for cell in self.path],
            "distance": self.distance,
            "turns": self.turns,
            "zone_weight": self.zone_weight,
            "score": self.score,
        }


@dataclass(frozen=True)
class UnreachableCluster:
    """A ``FireCluster`` with no reachable standoff cell from the robot."""

    cluster: FireCluster
    reason: str = NO_REACHABLE_STANDOFF_REASON

    def as_dict(self) -> dict[str, object]:
        """Serialize to a decision-schema unreachable cluster dict.

        Inputs: none.
        Outputs: ``cluster.as_dict()`` augmented with ``"reason"``.
        Failure behavior: none.
        """
        payload = self.cluster.as_dict()
        payload["reason"] = self.reason
        return payload


@dataclass(frozen=True)
class PrioritySelectionResult:
    """Complete outcome of ``select_target`` across all clusters.

    Attributes:
        selected: winning ``ScoredCluster`` or ``None`` if no cluster is reachable
            (or ``clusters`` is empty).
        ranked: all reachable ``ScoredCluster`` entries ordered best-first by
            the deterministic priority tie-break rules (includes water-forbidden
            clusters even when skipped for ``selected``).
        unreachable_clusters: clusters with no reachable standoff, each carrying
            ``reason == "NO_REACHABLE_STANDOFF"``.
        warnings: non-fatal diagnostic strings generated during selection.
    """

    selected: ScoredCluster | None
    ranked: list[ScoredCluster] = field(default_factory=list)
    unreachable_clusters: list[UnreachableCluster] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def load_priority_weights(config: Mapping[str, Any] | None = None) -> PriorityWeights:
    """Extract and validate ``w1, w2, w3`` from ``config["priority"]``.

    Inputs:
        config: shared config mapping, or ``None`` to load ``shared/config.json``.
    Outputs:
        ``PriorityWeights(w1, w2, w3)`` as finite floats.
    Failure behavior:
        ``PriorityConfigError`` (subclass of ``ConfigError`` and ``ValueError``)
        if ``config`` or ``config["priority"]`` is missing, not a mapping, or any
        of ``w1, w2, w3`` is missing, boolean, non-numeric, NaN, or infinite.
    """
    cfg = load_config() if config is None else config
    if not isinstance(cfg, Mapping):
        raise PriorityConfigError(
            f"config must be a mapping, got {type(cfg).__name__}"
        )

    priority = cfg.get("priority")
    if not isinstance(priority, Mapping):
        raise PriorityConfigError("config['priority'] must be a mapping")

    parsed: dict[str, float] = {}
    for key in ("w1", "w2", "w3"):
        if key not in priority:
            raise PriorityConfigError(f"priority.{key} is required")
        raw = priority[key]
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise PriorityConfigError(
                f"priority.{key} must be a finite number, got {raw!r}"
            )
        val = float(raw)
        if not math.isfinite(val):
            raise PriorityConfigError(
                f"priority.{key} must be a finite number, got {raw!r}"
            )
        parsed[key] = val

    return PriorityWeights(w1=parsed["w1"], w2=parsed["w2"], w3=parsed["w3"])


def select_standoff_for_cluster(
    cluster: FireCluster,
    grid: Grid,
    robot_cell: CellLike,
    robot_heading: Heading | str,
    distance_map: Mapping[Cell, int],
    blocked: Iterable[CellLike],
) -> StandoffChoice | None:
    """Pick the best reachable standoff candidate for ``cluster``.

    Tie-break order among reachable ``cluster.candidate_standoff_cells``:
    1. Smallest BFS distance in ``distance_map``
    2. Fewest 90-degree turns from ``robot_heading`` (``path_turn_count``)
    3. Smallest ``row``
    4. Smallest ``col``

    Inputs:
        cluster: ``FireCluster`` with ``candidate_standoff_cells``.
        grid: ``Grid`` instance.
        robot_cell: current robot ``Cell`` or ``[row, col]``.
        robot_heading: current robot ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        distance_map: precomputed ``bfs_distance_map(grid, robot_cell, blocked)``.
        blocked: all blocked cells (all fire cells plus any temporary obstacles).
    Outputs:
        ``StandoffChoice`` for the winning standoff cell, or ``None`` if no
        candidate standoff cell is reachable.
    Failure behavior:
        ``TypeError``/``ValueError`` on invalid ``grid``, ``robot_cell``, or
        ``robot_heading``. Returns ``None`` cleanly when unreachable.
    """
    if not isinstance(cluster, FireCluster):
        raise TypeError(f"cluster must be a FireCluster, got {type(cluster).__name__}")
    if not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid, got {type(grid).__name__}")

    origin = coerce_cell(robot_cell)
    heading = coerce_heading(robot_heading)
    blocked_set = {coerce_cell(c) for c in blocked}

    choices: list[StandoffChoice] = []
    for candidate in cluster.candidate_standoff_cells:
        if candidate not in distance_map:
            continue
        path = bfs_path(grid, origin, candidate, blocked_set)
        if path is None:
            continue
        dist = distance_map[candidate]
        turns = path_turn_count(path, heading)
        choices.append(
            StandoffChoice(
                standoff_cell=candidate,
                path=path,
                distance=dist,
                turns=turns,
            )
        )

    if not choices:
        return None

    return min(
        choices,
        key=lambda c: (
            c.distance,
            c.turns,
            c.standoff_cell.row,
            c.standoff_cell.col,
        ),
    )


def compute_priority_score(
    weights: PriorityWeights,
    *,
    zone_weight: float,
    fire_size: int,
    bfs_distance: int,
) -> float:
    """Compute ``w1 * zone_weight + w2 * fire_size - w3 * bfs_distance`` rounded to 9 decimals.

    Inputs:
        weights: validated ``PriorityWeights``.
        zone_weight: weight of ``cluster.zone``.
        fire_size: number of cells in the cluster (``cluster.size``).
        bfs_distance: shortest BFS step count to the chosen standoff cell.
    Outputs:
        Score rounded to ``SCORE_ROUND_DECIMALS`` (9) decimals.
    Failure behavior:
        ``ValueError`` if ``fire_size < 0`` or ``bfs_distance < 0``.
    """
    if fire_size < 0:
        raise ValueError(f"fire_size must be >= 0, got {fire_size}")
    if bfs_distance < 0:
        raise ValueError(f"bfs_distance must be >= 0, got {bfs_distance}")
    raw = (
        weights.w1 * float(zone_weight)
        + weights.w2 * float(fire_size)
        - weights.w3 * float(bfs_distance)
    )
    return round(raw, SCORE_ROUND_DECIMALS)


def select_target(
    clusters: Sequence[FireCluster],
    grid: Grid,
    robot_cell: CellLike,
    robot_heading: Heading | str,
    config: Mapping[str, Any] | None = None,
    *,
    extra_blocked: Iterable[CellLike] = (),
) -> PrioritySelectionResult:
    """Score reachable fire clusters and deterministically select the highest-priority target.

    Computes **one** ``bfs_distance_map`` from ``robot_cell`` with all fire cells
    (across every cluster in ``clusters``) blocked, selects the best standoff per
    cluster, scores reachable clusters, sorts them deterministically, and applies
    ``navigation.skip_water_forbidden_if_alternatives``.

    Inputs:
        clusters: sequence of ``FireCluster`` objects (may be empty).
        grid: ``Grid`` providing walls, bounds, and zone weights.
        robot_cell: robot ``Cell`` or ``[row, col]``.
        robot_heading: robot ``Heading`` or ``"N"``/``"E"``/``"S"``/``"W"``.
        config: shared config mapping (or ``None`` to load ``shared/config.json``).
        extra_blocked: optional extra blocked cells (e.g. temporary obstacles).
    Outputs:
        ``PrioritySelectionResult(selected, ranked, unreachable_clusters, warnings)``.
        Never raises on an empty ``clusters`` sequence.
    Failure behavior:
        ``PriorityConfigError`` if ``config["priority"]`` or
        ``navigation.skip_water_forbidden_if_alternatives`` is invalid;
        ``TypeError``/``ValueError`` on invalid ``grid``, ``robot_cell``,
        ``robot_heading``, or unknown ``cluster.zone``.
    """
    if not isinstance(grid, Grid):
        raise TypeError(f"grid must be a Grid instance, got {type(grid).__name__}")
    if isinstance(clusters, (str, bytes)) or not isinstance(clusters, Sequence):
        raise TypeError(
            f"clusters must be a sequence of FireCluster, got {type(clusters).__name__}"
        )

    cfg = load_config() if config is None else config
    weights = load_priority_weights(cfg)
    skip_water_forbidden = _read_skip_water_forbidden_flag(cfg)

    origin = coerce_cell(robot_cell)
    heading = coerce_heading(robot_heading)

    if not clusters:
        return PrioritySelectionResult(
            selected=None,
            ranked=[],
            unreachable_clusters=[],
            warnings=[],
        )

    all_fire_cells: set[Cell] = {
        cell for cluster in clusters for cell in cluster.cells
    }
    blocked_cells: set[Cell] = all_fire_cells | {
        coerce_cell(cell) for cell in extra_blocked
    }

    warnings: list[str] = []
    if not grid.in_bounds(origin):
        msg = f"ROBOT_OUT_OF_BOUNDS: robot_cell {origin.as_list()} is outside {grid.size}x{grid.size} grid"
        logger.warning("%s", msg)
        warnings.append(msg)
    elif grid.is_wall(origin):
        msg = f"ROBOT_ON_WALL: robot_cell {origin.as_list()} lies on a wall"
        logger.warning("%s", msg)
        warnings.append(msg)
    elif origin in all_fire_cells:
        msg = f"ROBOT_IN_FIRE_CELL: robot_cell {origin.as_list()} is on an active fire cell"
        logger.warning("%s", msg)
        warnings.append(msg)

    # Compute ONE BFS distance map from the robot across the entire grid.
    distance_map = bfs_distance_map(grid, origin, blocked_cells)

    scored: list[ScoredCluster] = []
    unreachable: list[UnreachableCluster] = []

    for cluster in clusters:
        if not isinstance(cluster, FireCluster):
            raise TypeError(
                f"clusters elements must be FireCluster, got {type(cluster).__name__}"
            )
        choice = select_standoff_for_cluster(
            cluster,
            grid,
            origin,
            heading,
            distance_map,
            blocked_cells,
        )
        if choice is None:
            unreachable.append(
                UnreachableCluster(
                    cluster=cluster,
                    reason=NO_REACHABLE_STANDOFF_REASON,
                )
            )
            continue

        zone_weight = grid.zone_info(cluster.zone).weight
        score = compute_priority_score(
            weights,
            zone_weight=zone_weight,
            fire_size=cluster.size,
            bfs_distance=choice.distance,
        )
        scored.append(
            ScoredCluster(
                cluster=cluster,
                standoff_cell=choice.standoff_cell,
                path=choice.path,
                distance=choice.distance,
                turns=choice.turns,
                zone_weight=zone_weight,
                score=score,
            )
        )

    ranked = sorted(scored, key=_priority_sort_key)

    selected: ScoredCluster | None = None
    if ranked:
        if skip_water_forbidden:
            water_allowed_candidates = [
                item for item in ranked if item.cluster.water_allowed
            ]
            if water_allowed_candidates:
                selected = water_allowed_candidates[0]
                if selected is not ranked[0]:
                    msg = (
                        f"SKIPPED_WATER_FORBIDDEN: skipped cluster {ranked[0].cluster.id} "
                        f"(zone={ranked[0].cluster.zone!r}, water_allowed=False) in favor of "
                        f"cluster {selected.cluster.id} (zone={selected.cluster.zone!r})"
                    )
                    logger.info("%s", msg)
                    warnings.append(msg)
            else:
                selected = ranked[0]
        else:
            selected = ranked[0]

    return PrioritySelectionResult(
        selected=selected,
        ranked=ranked,
        unreachable_clusters=unreachable,
        warnings=warnings,
    )


def _priority_sort_key(
    item: ScoredCluster,
) -> tuple[float, int, int, float, int, int]:
    first_cell = min(item.cluster.cells)
    return (
        -round(item.score, SCORE_ROUND_DECIMALS),
        item.distance,
        -item.cluster.size,
        -round(item.zone_weight, SCORE_ROUND_DECIMALS),
        first_cell.row,
        first_cell.col,
    )


def _read_skip_water_forbidden_flag(config: Mapping[str, Any]) -> bool:
    nav = config.get("navigation")
    if nav is None:
        return False
    if not isinstance(nav, Mapping):
        raise PriorityConfigError("config['navigation'] must be a mapping when present")
    flag = nav.get("skip_water_forbidden_if_alternatives", False)
    if not isinstance(flag, bool):
        raise PriorityConfigError(
            "navigation.skip_water_forbidden_if_alternatives must be a boolean, "
            f"got {type(flag).__name__}"
        )
    return flag
