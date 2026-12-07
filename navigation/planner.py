"""Pure navigation and safety planner (`compute_decision`, M4).

Design guarantees:
- **Pure function**: no serial I/O, no file I/O (except loading default
  ``shared/config.json`` via ``load_config()`` when ``config is None``), no
  ``time.sleep``, no wall-clock calls, and no mutation of ``vision_state``,
  ``config``, ``context``, or module globals. Same input -> same output.
- **Never raises**: all expected structural/config/translation failures map to
  ``ActionState.PLANNING_ERROR`` with a specific ``ErrorCode``; any unexpected
  exception is caught, logged, and returned as ``PLANNING_ERROR`` with
  ``ErrorCode.INTERNAL_ERROR``.
- **Schema v1**: every key in ``DECISION_KEYS`` is always present in the
  returned JSON-serializable dict (missing values are ``None`` / JSON ``null``).
- **Water safety**: when ``water_allowed`` is ``False``, ``"W"`` can never
  appear in ``next_command`` or ``commands_queue``. When ``water_allowed`` is
  ``True`` and the robot is at the standoff cell facing the fire, the planner
  suggests ``"W"`` in ``ARRIVED`` — the controller's pump interlock (M7) has
  the final authority before any byte is transmitted.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import logging
import math
from typing import Any

from navigation.clustering import cluster_fires
from navigation.command_translator import TranslationError, translate_path
from navigation.grid import Grid, coerce_cell
from navigation.priority import (
    PriorityConfigError,
    PrioritySelectionResult,
    load_priority_weights,
    select_target,
)
from shared.config_loader import ConfigError, load_config
from shared.models import (
    ActionState,
    Cell,
    Command,
    Decision,
    ErrorCode,
    FireCluster,
    Heading,
)

logger = logging.getLogger(__name__)

_VALID_STATUSES: frozenset[str] = frozenset({"SAFE", "SMOKE", "FIRE"})
_VALID_HEADINGS: frozenset[str] = frozenset({"N", "E", "S", "W"})


class _InvalidInputError(Exception):
    """Internal signal for structural validation failures on vision_state or context."""


class _PlannerConfigError(Exception):
    """Internal signal for invalid config passed to compute_decision."""


@dataclass(frozen=True)
class _ParsedContext:
    pump_on: bool = False
    moving: bool = False
    flame_confirmed: bool = False
    bluetooth_connected: bool = False
    blocked_cells: tuple[Cell, ...] = ()
    last_ack: str | None = None
    timestamp: str | None = None


@dataclass(frozen=True)
class _NavigationFlags:
    approach_when_water_forbidden: bool = False
    skip_water_forbidden_if_alternatives: bool = False
    min_fire_conf: float = 0.0


@dataclass(frozen=True)
class _ParsedVision:
    status: str
    raw_fire_cells: list[Any]
    robot_detected: bool
    robot_cell: Cell | None
    robot_heading: Heading | None


def compute_decision(
    vision_state: dict[str, Any],
    config: dict[str, Any] | None = None,
    context: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Compute a pure, deterministic schema-v1 navigation decision dictionary.

    Inputs:
        vision_state: dictionary matching Member 1's contract:
            ``{"status": "SAFE"|"SMOKE"|"FIRE", "fire_cells": [...], "robot": {...}}``.
            Never mutated.
        config: optional shared config dictionary. When ``None``, loads the
            cached default ``shared/config.json``. Never mutated.
        context: optional controller context dictionary with optional keys:
            - ``pump_on`` (``bool``): whether water pump is currently active.
            - ``moving`` (``bool``): whether a movement command is currently in progress.
            - ``flame_confirmed`` (``bool``): whether Arduino ``B`` sensor confirmed flame.
            - ``blocked_cells`` (``list[[row, col]]``): temporary obstacle cells to avoid.
            - ``last_ack`` (``str | None``): most recent Arduino code (e.g. ``"K"``).
            - ``timestamp`` (``str | None``): ISO-8601 timestamp supplied by caller.
            - ``bluetooth_connected`` (``bool``): optional link status for state display.
            Never mutated.
    Outputs:
        JSON-serializable ``dict[str, Any]`` containing every ``DECISION_KEYS``
        entry from ``docs/CONTRACTS.md``. Planner ``action_state`` is one of
        ``IDLE``, ``NAVIGATING``, ``ARRIVED``, ``SPRAYING``, ``SAFETY_HOLD``,
        ``COMPLETED``, or ``PLANNING_ERROR``.
    Failure behavior:
        **Never raises.** Structural input errors return ``PLANNING_ERROR`` with
        ``error_code="INVALID_INPUT"``; config errors return ``CONFIG_ERROR``;
        missing robot pose on active fire returns ``ROBOT_NOT_DETECTED``;
        unreachable fires return ``NO_REACHABLE_STANDOFF``; robot on fire cell
        returns ``SAFETY_HOLD`` with ``ROBOT_IN_FIRE_CELL``; unexpected internal
        errors are logged and return ``PLANNING_ERROR`` with ``INTERNAL_ERROR``.
    """
    safe_ctx = _salvage_context_for_fallback(context)
    err_pump_cmd = Command.X.value if safe_ctx.pump_on else None
    try:
        return _compute_decision_impl(vision_state, config, context)
    except _InvalidInputError as exc:
        return _build_base_decision(
            safe_ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=err_pump_cmd,
            error_code=ErrorCode.INVALID_INPUT,
            error_message=str(exc),
        ).to_dict()
    except _PlannerConfigError as exc:
        return _build_base_decision(
            safe_ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=err_pump_cmd,
            error_code=ErrorCode.CONFIG_ERROR,
            error_message=str(exc),
        ).to_dict()
    except Exception as exc:  # pragma: no cover - defensive safety net
        logger.exception("Unexpected internal error in compute_decision")
        return _build_base_decision(
            safe_ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=err_pump_cmd,
            error_code=ErrorCode.INTERNAL_ERROR,
            error_message=f"Internal planner error: {exc}",
        ).to_dict()


def _compute_decision_impl(
    vision_state: dict[str, Any],
    config: dict[str, Any] | None,
    context: dict[str, Any] | None,
) -> dict[str, Any]:
    ctx = _parse_context(context)
    cfg, grid, nav_flags = _load_and_validate_planner_config(config)
    vision = _parse_and_validate_vision(vision_state, grid)

    robot_pos_list = vision.robot_cell.as_list() if vision.robot_cell is not None else None
    robot_heading_str = (
        vision.robot_heading.value if vision.robot_heading is not None else None
    )

    # Step 1: Non-dispatch statuses (SAFE, SMOKE, or FIRE with zero valid fire cells).
    if vision.status == "SAFE":
        return _non_fire_decision(
            ctx,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            warnings=[],
        )

    if vision.status == "SMOKE":
        return _non_fire_decision(
            ctx,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            warnings=["SMOKE_ONLY: smoke detected without confirmed fire; holding dispatch"],
        )

    # status == "FIRE": cluster valid fire cells (M1), collecting warnings for bad cells.
    clustering = cluster_fires(
        grid,
        vision.raw_fire_cells,
        min_fire_conf=nav_flags.min_fire_conf,
    )
    warnings: list[str] = list(clustering.warnings)
    clusters = clustering.clusters

    if not clusters:
        warnings.append(
            "NO_VALID_FIRE_CELLS: status is FIRE but zero valid fire cells remain after filtering"
        )
        return _non_fire_decision(
            ctx,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            warnings=warnings,
        )

    # Step 2: Robot not detected (detected=false or 'robot' key absent).
    # If pump_on is active, "X" takes priority over "S"; when moving is also true,
    # the controller (M7) sends "S" before "X" without needing a second schema key.
    if not vision.robot_detected or vision.robot_cell is None or vision.robot_heading is None:
        next_cmd = (
            Command.X.value
            if ctx.pump_on
            else (Command.S.value if ctx.moving else None)
        )
        return _build_base_decision(
            ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=next_cmd,
            fire_clusters=[_unscored_cluster_summary(c) for c in clusters],
            error_code=ErrorCode.ROBOT_NOT_DETECTED,
            error_message="Robot pose is not detected; refusing to guess position",
            warnings=warnings,
        ).to_dict()

    robot_cell = vision.robot_cell
    robot_heading = vision.robot_heading

    # Step 3: Robot standing on an active fire cell -> emergency SAFETY_HOLD.
    all_fire_cells = {cell for cl in clusters for cell in cl.cells}
    if robot_cell in all_fire_cells:
        return _build_base_decision(
            ctx,
            action_state=ActionState.SAFETY_HOLD,
            next_command=Command.S.value,
            water_allowed=False,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            fire_clusters=[_unscored_cluster_summary(c) for c in clusters],
            error_code=ErrorCode.ROBOT_IN_FIRE_CELL,
            error_message=(
                f"Robot cell {robot_pos_list} is on an active fire cell; holding with emergency stop"
            ),
            warnings=warnings,
        ).to_dict()

    # Step 4: Priority & standoff selection (M2) with context.blocked_cells included.
    selection = select_target(
        clusters,
        grid,
        robot_cell,
        robot_heading,
        config=cfg,
        extra_blocked=ctx.blocked_cells,
    )
    warnings.extend(selection.warnings)
    fire_cluster_summaries = _build_fire_cluster_summaries(clusters, selection)
    unreachable_dicts = [item.as_dict() for item in selection.unreachable_clusters]

    if selection.selected is None:
        next_cmd = (
            Command.X.value
            if ctx.pump_on
            else (Command.S.value if ctx.moving else None)
        )
        return _build_base_decision(
            ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=next_cmd,
            water_allowed=None,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            fire_clusters=fire_cluster_summaries,
            unreachable_clusters=unreachable_dicts,
            error_code=ErrorCode.NO_REACHABLE_STANDOFF,
            error_message="No fire cluster has a reachable safe standoff cell",
            warnings=warnings,
        ).to_dict()

    chosen = selection.selected
    selected_cluster_dict = chosen.cluster.as_dict()
    standoff_list = chosen.standoff_cell.as_list()
    path_lists = [cell.as_list() for cell in chosen.path]
    water_allowed = chosen.cluster.water_allowed

    # Step 5: Water forbidden (e.g. electrical room) -> SAFETY_HOLD, NEVER "W".
    if not water_allowed:
        return _plan_water_forbidden(
            ctx=ctx,
            grid=grid,
            nav_flags=nav_flags,
            robot_heading=robot_heading,
            robot_pos_list=robot_pos_list,
            robot_heading_str=robot_heading_str,
            chosen_cluster=chosen.cluster,
            chosen_path=chosen.path,
            chosen_score=chosen.score,
            selected_cluster_dict=selected_cluster_dict,
            standoff_list=standoff_list,
            path_lists=path_lists,
            fire_cluster_summaries=fire_cluster_summaries,
            unreachable_dicts=unreachable_dicts,
            warnings=warnings,
        )

    # Step 6 & 8: Water allowed -> translate path + face-the-fire turns (M3).
    try:
        translation = translate_path(
            chosen.path,
            robot_heading,
            fire_target=chosen.cluster,
            grid=grid,
        )
    except TranslationError as exc:
        logger.error("Translator rejected BFS path %s: %s", path_lists, exc)
        return _build_base_decision(
            ctx,
            action_state=ActionState.PLANNING_ERROR,
            next_command=Command.X.value if ctx.pump_on else None,
            water_allowed=None,
            robot_position=robot_pos_list,
            robot_heading=robot_heading_str,
            fire_clusters=fire_cluster_summaries,
            unreachable_clusters=unreachable_dicts,
            error_code=ErrorCode.INTERNAL_ERROR,
            error_message=f"Command translation failed on planned path: {exc}",
            warnings=warnings,
        ).to_dict()

    if translation.already_at_standoff_and_facing_fire:
        if ctx.pump_on:
            action_state = ActionState.SPRAYING
            next_cmd = None
        else:
            action_state = ActionState.ARRIVED
            next_cmd = Command.W.value
        commands_queue: list[str] = []
    else:
        action_state = ActionState.NAVIGATING
        commands_queue = list(translation.commands)
        next_cmd = translation.next_command

    return _build_base_decision(
        ctx,
        action_state=action_state,
        selected_fire_zone=chosen.cluster.zone,
        selected_fire_cluster=selected_cluster_dict,
        target_standoff_cell=standoff_list,
        path=path_lists,
        next_command=next_cmd,
        commands_queue=commands_queue,
        water_allowed=True,
        priority_score=chosen.score,
        robot_position=robot_pos_list,
        robot_heading=robot_heading_str,
        fire_clusters=fire_cluster_summaries,
        unreachable_clusters=unreachable_dicts,
        warnings=warnings,
    ).to_dict()


def _plan_water_forbidden(
    *,
    ctx: _ParsedContext,
    grid: Grid,
    nav_flags: _NavigationFlags,
    robot_heading: Heading,
    robot_pos_list: list[int] | None,
    robot_heading_str: str | None,
    chosen_cluster: FireCluster,
    chosen_path: list[Cell],
    chosen_score: float,
    selected_cluster_dict: dict[str, object],
    standoff_list: list[int],
    path_lists: list[list[int]],
    fire_cluster_summaries: list[dict[str, object]],
    unreachable_dicts: list[dict[str, object]],
    warnings: list[str],
) -> dict[str, Any]:
    action_state = ActionState.SAFETY_HOLD
    next_cmd: str | None
    commands_queue: list[str] = []

    if ctx.pump_on:
        next_cmd = Command.X.value
    elif nav_flags.approach_when_water_forbidden:
        try:
            translation = translate_path(
                chosen_path,
                robot_heading,
                fire_target=chosen_cluster,
                grid=grid,
            )
        except TranslationError as exc:
            logger.error("Translator rejected BFS path %s: %s", path_lists, exc)
            return _build_base_decision(
                ctx,
                action_state=ActionState.PLANNING_ERROR,
                water_allowed=None,
                robot_position=robot_pos_list,
                robot_heading=robot_heading_str,
                fire_clusters=fire_cluster_summaries,
                unreachable_clusters=unreachable_dicts,
                error_code=ErrorCode.INTERNAL_ERROR,
                error_message=f"Command translation failed on planned path: {exc}",
                warnings=warnings,
            ).to_dict()

        if translation.already_at_standoff_and_facing_fire:
            action_state = ActionState.SAFETY_HOLD
            next_cmd = Command.S.value if ctx.moving else None
            commands_queue = []
        else:
            action_state = ActionState.NAVIGATING
            commands_queue = list(translation.commands)
            next_cmd = translation.next_command
    else:
        next_cmd = Command.S.value if ctx.moving else None

    # Planner-level hard safety enforcement (S2): never output "W" when water_allowed is False.
    if next_cmd == Command.W.value or Command.W.value in commands_queue:  # pragma: no cover
        raise RuntimeError("Safety violation: 'W' generated on a water_allowed=False path")

    return _build_base_decision(
        ctx,
        action_state=action_state,
        selected_fire_zone=chosen_cluster.zone,
        selected_fire_cluster=selected_cluster_dict,
        target_standoff_cell=standoff_list,
        path=path_lists,
        next_command=next_cmd,
        commands_queue=commands_queue,
        water_allowed=False,
        priority_score=chosen_score,
        robot_position=robot_pos_list,
        robot_heading=robot_heading_str,
        fire_clusters=fire_cluster_summaries,
        unreachable_clusters=unreachable_dicts,
        warnings=warnings,
    ).to_dict()


def _non_fire_decision(
    ctx: _ParsedContext,
    *,
    robot_position: list[int] | None,
    robot_heading: str | None,
    warnings: list[str],
) -> dict[str, Any]:
    if ctx.pump_on:
        return _build_base_decision(
            ctx,
            action_state=ActionState.COMPLETED,
            next_command=Command.X.value,
            robot_position=robot_position,
            robot_heading=robot_heading,
            warnings=warnings,
        ).to_dict()

    return _build_base_decision(
        ctx,
        action_state=ActionState.IDLE,
        next_command=None,
        robot_position=robot_position,
        robot_heading=robot_heading,
        warnings=warnings,
    ).to_dict()


def _build_base_decision(
    ctx: _ParsedContext,
    *,
    action_state: ActionState,
    selected_fire_zone: str | None = None,
    selected_fire_cluster: dict[str, object] | None = None,
    target_standoff_cell: list[int] | None = None,
    path: list[list[int]] | None = None,
    next_command: str | None = None,
    commands_queue: list[str] | None = None,
    water_allowed: bool | None = None,
    priority_score: float | None = None,
    robot_position: list[int] | None = None,
    robot_heading: str | None = None,
    fire_clusters: list[dict[str, object]] | None = None,
    unreachable_clusters: list[dict[str, object]] | None = None,
    error_code: ErrorCode | None = None,
    error_message: str | None = None,
    warnings: list[str] | None = None,
) -> Decision:
    return Decision(
        timestamp=ctx.timestamp,
        action_state=action_state,
        selected_fire_zone=selected_fire_zone,
        selected_fire_cluster=selected_fire_cluster,
        target_standoff_cell=target_standoff_cell,
        path=list(path) if path is not None else [],
        next_command=next_command,
        commands_queue=list(commands_queue) if commands_queue is not None else [],
        water_allowed=water_allowed,
        priority_score=priority_score,
        robot_position=robot_position,
        robot_heading=robot_heading,
        fire_clusters=list(fire_clusters) if fire_clusters is not None else [],
        unreachable_clusters=(
            list(unreachable_clusters) if unreachable_clusters is not None else []
        ),
        last_ack=ctx.last_ack,
        flame_confirmed=ctx.flame_confirmed,
        pump_on=ctx.pump_on,
        bluetooth_connected=ctx.bluetooth_connected,
        obstacle_detected=False,
        error_code=error_code,
        error_message=error_message,
        warnings=list(warnings) if warnings is not None else [],
        command_log=[],
    )


def _salvage_context_for_fallback(context: Any) -> _ParsedContext:
    if not isinstance(context, Mapping):
        return _ParsedContext()
    ts = context.get("timestamp")
    ack = context.get("last_ack")
    pump = context.get("pump_on")
    flame = context.get("flame_confirmed")
    bt = context.get("bluetooth_connected")
    moving = context.get("moving")
    return _ParsedContext(
        pump_on=pump if type(pump) is bool else False,
        moving=moving if type(moving) is bool else False,
        flame_confirmed=flame if type(flame) is bool else False,
        bluetooth_connected=bt if type(bt) is bool else False,
        last_ack=ack if isinstance(ack, str) else None,
        timestamp=ts if isinstance(ts, str) else None,
    )


def _parse_context(context: dict[str, Any] | None) -> _ParsedContext:
    if context is None:
        return _ParsedContext()
    if not isinstance(context, dict):
        raise _InvalidInputError(
            f"context must be a dict or None, got {type(context).__name__}"
        )

    pump_on = _optional_bool(context, "pump_on", default=False)
    moving = _optional_bool(context, "moving", default=False)
    flame_confirmed = _optional_bool(context, "flame_confirmed", default=False)
    bt_connected = _optional_bool(context, "bluetooth_connected", default=False)
    last_ack = _optional_str(context, "last_ack")
    timestamp = _optional_str(context, "timestamp")

    blocked_cells: list[Cell] = []
    if "blocked_cells" in context and context["blocked_cells"] is not None:
        raw_blocked = context["blocked_cells"]
        if not isinstance(raw_blocked, (list, tuple)):
            raise _InvalidInputError(
                f"context.blocked_cells must be a list of [row, col], got {type(raw_blocked).__name__}"
            )
        for index, entry in enumerate(raw_blocked):
            try:
                blocked_cells.append(coerce_cell(entry))
            except (TypeError, ValueError) as exc:
                raise _InvalidInputError(
                    f"context.blocked_cells[{index}] is invalid: {exc}"
                ) from exc

    return _ParsedContext(
        pump_on=pump_on,
        moving=moving,
        flame_confirmed=flame_confirmed,
        bluetooth_connected=bt_connected,
        blocked_cells=tuple(blocked_cells),
        last_ack=last_ack,
        timestamp=timestamp,
    )


def _optional_bool(mapping: Mapping[str, Any], key: str, *, default: bool) -> bool:
    if key not in mapping or mapping[key] is None:
        return default
    val = mapping[key]
    if type(val) is not bool:
        raise _InvalidInputError(
            f"context.{key} must be a boolean, got {type(val).__name__}"
        )
    return val


def _optional_str(mapping: Mapping[str, Any], key: str) -> str | None:
    if key not in mapping or mapping[key] is None:
        return None
    val = mapping[key]
    if not isinstance(val, str):
        raise _InvalidInputError(
            f"context.{key} must be a string or None, got {type(val).__name__}"
        )
    return val


def _load_and_validate_planner_config(
    config: dict[str, Any] | None,
) -> tuple[Mapping[str, Any], Grid, _NavigationFlags]:
    if config is None:
        try:
            cfg: Mapping[str, Any] = load_config()
        except ConfigError as exc:
            raise _PlannerConfigError(str(exc)) from exc
    else:
        if not isinstance(config, dict):
            raise _PlannerConfigError(
                f"config must be a dict or None, got {type(config).__name__}"
            )
        cfg = config

    try:
        grid = Grid.from_config(cfg)
        load_priority_weights(cfg)
        nav_flags = _parse_navigation_flags(cfg)
    except (ConfigError, PriorityConfigError, ValueError, TypeError) as exc:
        raise _PlannerConfigError(str(exc)) from exc

    return cfg, grid, nav_flags


def _parse_navigation_flags(cfg: Mapping[str, Any]) -> _NavigationFlags:
    nav = cfg.get("navigation")
    if nav is None:
        return _NavigationFlags()
    if not isinstance(nav, Mapping):
        raise _PlannerConfigError("config['navigation'] must be a mapping")

    approach = nav.get("approach_when_water_forbidden", False)
    if type(approach) is not bool:
        raise _PlannerConfigError(
            "navigation.approach_when_water_forbidden must be a boolean"
        )

    skip = nav.get("skip_water_forbidden_if_alternatives", False)
    if type(skip) is not bool:
        raise _PlannerConfigError(
            "navigation.skip_water_forbidden_if_alternatives must be a boolean"
        )

    raw_conf = nav.get("min_fire_conf", 0.0)
    if (
        isinstance(raw_conf, bool)
        or not isinstance(raw_conf, (int, float))
        or not math.isfinite(float(raw_conf))
        or not (0.0 <= float(raw_conf) <= 1.0)
    ):
        raise _PlannerConfigError(
            f"navigation.min_fire_conf must be a finite number in [0, 1], got {raw_conf!r}"
        )

    return _NavigationFlags(
        approach_when_water_forbidden=approach,
        skip_water_forbidden_if_alternatives=skip,
        min_fire_conf=float(raw_conf),
    )


def _parse_and_validate_vision(
    vision_state: Any,
    grid: Grid,
) -> _ParsedVision:
    if not isinstance(vision_state, dict):
        raise _InvalidInputError(
            f"vision_state must be a dict, got {type(vision_state).__name__}"
        )

    status = vision_state.get("status")
    if not isinstance(status, str) or status not in _VALID_STATUSES:
        raise _InvalidInputError(
            f"vision_state.status must be SAFE, SMOKE, or FIRE, got {status!r}"
        )

    if status == "FIRE":
        if "fire_cells" not in vision_state or not isinstance(
            vision_state["fire_cells"], list
        ):
            raise _InvalidInputError(
                "vision_state.fire_cells must be a list when status is 'FIRE'"
            )
        raw_fire_cells = vision_state["fire_cells"]
    else:
        maybe_cells = vision_state.get("fire_cells")
        if maybe_cells is None:
            raw_fire_cells = []
        elif isinstance(maybe_cells, list):
            raw_fire_cells = maybe_cells
        else:
            raise _InvalidInputError(
                f"vision_state.fire_cells must be a list when provided, got {type(maybe_cells).__name__}"
            )

    if "robot" not in vision_state:
        return _ParsedVision(
            status=status,
            raw_fire_cells=raw_fire_cells,
            robot_detected=False,
            robot_cell=None,
            robot_heading=None,
        )

    robot = vision_state["robot"]
    if not isinstance(robot, dict):
        raise _InvalidInputError(
            f"vision_state.robot must be a dict, got {type(robot).__name__}"
        )
    if "detected" not in robot or type(robot["detected"]) is not bool:
        raise _InvalidInputError(
            "vision_state.robot.detected is required and must be a boolean"
        )

    if not robot["detected"]:
        return _ParsedVision(
            status=status,
            raw_fire_cells=raw_fire_cells,
            robot_detected=False,
            robot_cell=None,
            robot_heading=None,
        )

    row = robot.get("row")
    col = robot.get("col")
    if type(row) is not int or type(col) is not int:
        raise _InvalidInputError(
            f"vision_state.robot row/col must be integers when detected=true, got row={row!r}, col={col!r}"
        )

    raw_heading = robot.get("heading")
    if not isinstance(raw_heading, str) or raw_heading not in _VALID_HEADINGS:
        raise _InvalidInputError(
            f"vision_state.robot.heading must be N, E, S, or W when detected=true, got {raw_heading!r}"
        )

    cell = Cell(row=row, col=col)
    if not grid.in_bounds(cell):
        raise _InvalidInputError(
            f"vision_state.robot cell {cell.as_list()} is out of bounds on {grid.size}x{grid.size} grid"
        )
    if grid.is_wall(cell):
        raise _InvalidInputError(
            f"vision_state.robot cell {cell.as_list()} lies on a wall"
        )

    return _ParsedVision(
        status=status,
        raw_fire_cells=raw_fire_cells,
        robot_detected=True,
        robot_cell=cell,
        robot_heading=Heading(raw_heading),
    )


def _unscored_cluster_summary(cluster: FireCluster) -> dict[str, object]:
    payload = cluster.as_dict()
    payload["priority_score"] = None
    payload["distance"] = None
    payload["target_standoff_cell"] = None
    payload["reachable"] = None
    return payload


def _build_fire_cluster_summaries(
    clusters: list[FireCluster],
    selection: PrioritySelectionResult,
) -> list[dict[str, object]]:
    ranked_by_id = {item.cluster.id: item for item in selection.ranked}
    summaries: list[dict[str, object]] = []
    for cluster in clusters:
        payload = cluster.as_dict()
        scored = ranked_by_id.get(cluster.id)
        if scored is not None:
            payload["priority_score"] = scored.score
            payload["distance"] = scored.distance
            payload["target_standoff_cell"] = scored.standoff_cell.as_list()
            payload["reachable"] = True
        else:
            payload["priority_score"] = None
            payload["distance"] = None
            payload["target_standoff_cell"] = None
            payload["reachable"] = False
        summaries.append(payload)
    return summaries
