"""
Live Mode input hardening (pure Python, no Streamlit - unit-testable).

Two live sources are supported, discovered in this order:

  1. shared/state.json       Member 2's controller output (frozen schema_v1, flat keys,
                             every key always present and null when unset)
  2. shared/live_state.json  legacy LiveState format {vision, navigation, emergency_plan}

load_live_state() picks the active file, adapts schema_v1 into the dashboard's
internal VisionState / NavigationDecision shapes, and returns safe values the
dashboard can always render. Invalid parts are dropped and reported as
human-readable `issues` instead of crashing the live demo.

normalize_live_state() is the original legacy normalizer and is kept unchanged.
"""

from __future__ import annotations

import copy
import json
import time
from datetime import datetime
from pathlib import Path

from shared.schemas import (
    COMMANDS,
    HEADING_VALUES,
    STATUS_VALUES,
    EmergencyPlan,
    empty_vision_state,
    validate_navigation_decision,
    validate_vision_state,
)

STALE_AFTER_S = 3.0
STATE_FILES = ("state.json", "live_state.json")   # discovery order
ACTIVE_MAP_FILE = "active_map.json"               # map sidecar written by run_system.py (scenario runs)

# Member 2 schema_v1 action states -> dashboard's internal NavigationDecision states.
# The raw schema_v1 value is kept separately as `mission_state` for display.
V1_ACTION_STATES = ("IDLE", "PLANNING", "NAVIGATING", "ARRIVED", "SPRAYING", "SAFETY_HOLD",
                    "OBSTACLE_BLOCKED", "COMPLETED", "COMMUNICATION_ERROR", "PLANNING_ERROR")
V1_TO_INTERNAL = {
    "IDLE": "IDLE", "PLANNING": "NAVIGATING", "NAVIGATING": "NAVIGATING",
    "ARRIVED": "EXTINGUISHING", "SPRAYING": "EXTINGUISHING", "SAFETY_HOLD": "SAFETY_HOLD",
    "OBSTACLE_BLOCKED": "BLOCKED", "COMPLETED": "IDLE",
    "COMMUNICATION_ERROR": "BLOCKED", "PLANNING_ERROR": "BLOCKED",
}
ERROR_STATES = ("COMMUNICATION_ERROR", "PLANNING_ERROR")
V1_MARKER_KEYS = ("fire_clusters", "selected_fire_cluster", "robot_position", "commands_queue",
                  "bluetooth_connected", "last_ack")


# ============================================================== legacy normalizer
def normalize_live_state(raw, mall, now: float | None = None) -> dict:
    """
    raw  : result of read_live_state() (anything: None, list, dict ...)
    mall : MallMap (used to reject cells outside the grid or inside walls)

    Returns {vision, navigation, emergency_plan, has_vision, stale, issues}
      vision         always a valid VisionState (empty SAFE state if none was usable)
      navigation     valid NavigationDecision or None (dashboard then plans locally)
      emergency_plan valid EmergencyPlan or None (co-pilot then builds one locally)
      has_vision     False -> show "AWAITING LIVE DATA", never a green "nominal" state
    """
    now = time.time() if now is None else now
    issues: list[str] = []

    if raw is None:
        raw = {}
        issues.append("shared/live_state.json missing, empty or not valid JSON")
    elif not isinstance(raw, dict):
        raw = {}
        issues.append("live_state.json must be a JSON object {vision, navigation, emergency_plan}")

    # ---------------- vision (Member 1)
    vision = empty_vision_state()
    vision["timestamp"] = 0.0
    has_vision = False
    v = raw.get("vision")
    if v is None:
        if raw:
            issues.append("live_state.json has no 'vision' object")
    else:
        errs = validate_vision_state(v)
        if errs:
            issues += [f"vision: {e}" for e in errs[:4]]
        else:
            vision, has_vision = copy.deepcopy(v), True
            kept = [f for f in vision["fire_cells"] if mall.is_free((f["row"], f["col"]))]
            if len(kept) != len(vision["fire_cells"]):
                issues.append(f"vision: dropped {len(vision['fire_cells']) - len(kept)} fire cell(s) "
                              "outside the grid or inside a wall")
                vision["fire_cells"] = kept
            rb = vision["robot"]
            if rb["detected"] and not mall.is_free((rb["row"], rb["col"])):
                issues.append(f"vision: robot cell [{rb['row']},{rb['col']}] is outside the grid or a wall - ignored")
                vision["robot"] = {"detected": False, "row": None, "col": None, "heading": None}

    # ---------------- navigation (Member 2)
    nav = raw.get("navigation")
    if nav is not None:
        errs = validate_navigation_decision(nav)
        if errs:
            issues += [f"navigation: {e}" for e in errs[:3]]
            nav = None

    # ---------------- emergency plan (optional)
    plan = raw.get("emergency_plan")
    if plan is not None:
        ok = (isinstance(plan, dict) and all(k in plan for k in EmergencyPlan.__annotations__)
              and isinstance(plan.get("evacuation_steps"), list)
              and isinstance(plan.get("nearest_exits"), list))
        if not ok:
            issues.append("emergency_plan ignored: missing EmergencyPlan fields")
            plan = None
        else:
            plan = copy.deepcopy(plan)
            plan["evacuation_steps"] = [str(s) for s in plan["evacuation_steps"]]
            plan["nearest_exits"] = [str(s) for s in plan["nearest_exits"]]
            plan["retrieved_sources"] = [str(s) for s in plan.get("retrieved_sources") or []]
            for k in ("zone", "severity", "safety_warning"):
                plan[k] = str(plan[k])

    stale = has_vision and (now - float(vision["timestamp"])) > STALE_AFTER_S
    return {"vision": vision, "navigation": nav, "emergency_plan": plan,
            "has_vision": has_vision, "stale": stale, "issues": issues}


# ============================================================== file discovery
def active_map_path(shared_dir: Path) -> Path | None:
    """shared/active_map.json when present. main.py --scenario runs on the scenario's own walled
    grid (state.json carries no map), so run_system.py writes that grid here for Live Mode."""
    path = Path(shared_dir) / ACTIVE_MAP_FILE
    return path if path.is_file() else None


def read_json_file(path: Path, retries: int = 4, delay_s: float = 0.02) -> tuple[object, str | None]:
    """Quick read + close, retrying briefly on Windows PermissionError (writer mid-replace).
    Returns (data, None) on success or (None, reason) on failure. Never raises."""
    for attempt in range(retries):
        try:
            with open(path, encoding="utf-8") as f:
                text = f.read()
            break
        except FileNotFoundError:
            return None, "missing"
        except PermissionError:
            if attempt == retries - 1:
                return None, "locked by another process"
            time.sleep(delay_s)
        except OSError as e:
            return None, f"unreadable ({type(e).__name__})"
    if not text.strip():
        return None, "empty file"
    try:
        return json.loads(text), None
    except json.JSONDecodeError:
        return None, "not valid JSON (possibly half-written)"


def discover_state(shared_dir: Path) -> tuple[dict | None, str | None, list[str]]:
    """Returns (raw_dict, active_file_name, issues). state.json wins over live_state.json."""
    issues: list[str] = []
    for name in STATE_FILES:
        path = Path(shared_dir) / name
        if not path.exists():
            continue
        data, err = read_json_file(path)
        if isinstance(data, dict):
            return data, name, issues
        issues.append(f"shared/{name}: {err or 'must be a JSON object'}")
    if not issues:
        issues.append("no live state file yet (shared/state.json or shared/live_state.json)")
    return None, None, issues


def is_schema_v1(raw) -> bool:
    if not isinstance(raw, dict):
        return False
    version = str(raw.get("schema_version") or raw.get("schema") or "").lower()
    if version in ("schema_v1", "v1", "1"):
        return True
    return "vision" not in raw and any(k in raw for k in V1_MARKER_KEYS)


# ============================================================== schema_v1 helpers
def _as_int(x) -> int | None:
    if isinstance(x, bool) or x is None:
        return None
    if isinstance(x, int):
        return x
    if isinstance(x, float) and x.is_integer():
        return int(x)
    if isinstance(x, str) and x.strip().lstrip("-").isdigit():
        return int(x.strip())
    return None


def _as_num(x, default: float) -> float:
    if isinstance(x, bool) or x is None:
        return default
    if isinstance(x, (int, float)):
        return float(x)
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


def _as_bool(x) -> bool | None:
    if isinstance(x, bool):
        return x
    if isinstance(x, (int, float)) and x in (0, 1):
        return bool(x)
    if isinstance(x, str) and x.strip().lower() in ("true", "false", "1", "0", "on", "off", "yes", "no"):
        return x.strip().lower() in ("true", "1", "on", "yes")
    return None


def _as_cell(x) -> tuple[int, int] | None:
    """Accepts [r, c], (r, c), {"row": r, "col": c} or {"r": r, "c": c}."""
    if isinstance(x, dict):
        r, c = _as_int(x.get("row", x.get("r"))), _as_int(x.get("col", x.get("c")))
    elif isinstance(x, (list, tuple)) and len(x) >= 2:
        r, c = _as_int(x[0]), _as_int(x[1])
    else:
        return None
    return (r, c) if r is not None and c is not None else None


def _cells(seq) -> list[tuple[int, int]]:
    out: list[tuple[int, int]] = []
    for item in seq if isinstance(seq, list) else []:
        cell = _as_cell(item)
        if cell is not None and cell not in out:
            out.append(cell)
    return out


def _parse_ts(x) -> float | None:
    if isinstance(x, bool) or x is None:
        return None
    if isinstance(x, (int, float)):
        return float(x / 1000.0 if x > 1e12 else x)   # tolerate milliseconds
    if isinstance(x, str):
        s = x.strip()
        try:
            return float(s)
        except ValueError:
            pass
        try:
            return datetime.fromisoformat(s.replace("Z", "+00:00")).timestamp()
        except ValueError:
            return None
    return None


def _command_log(raw_log, mission_state: str) -> list[dict]:
    """schema_v1 command_log entries may be strings ("F", "F ok") or dicts."""
    out = []
    for i, e in enumerate(raw_log if isinstance(raw_log, list) else [], 1):
        if isinstance(e, dict):
            cmd = str(e.get("cmd") or e.get("command") or "").strip().upper()[:1]
            detail = [str(e[k]) for k in ("reason", "ack", "status", "time", "timestamp") if e.get(k) is not None]
            reason = " · ".join(detail)
        elif isinstance(e, str) and e.strip():
            cmd, reason = e.strip()[0].upper(), e.strip()[1:].strip(" :-")
        else:
            continue
        if cmd not in COMMANDS:
            continue
        out.append({"tick": i, "cmd": cmd, "state": mission_state, "reason": reason or CMD_LABEL.get(cmd, cmd)})
    return out[-200:]


CMD_LABEL = {"F": "forward", "L": "turn left", "R": "turn right", "S": "stop", "W": "pump on", "X": "pump off"}


# ============================================================== schema_v1 adapter
def adapt_schema_v1(raw: dict, mall, now: float | None = None) -> dict:
    """Map Member 2's flat schema_v1 dict to {vision, navigation, mission_state, telemetry, ...}.
    Every key may be null. Never raises on bad values; problems go to `issues`."""
    now = time.time() if now is None else now
    issues: list[str] = []
    g = raw.get

    # ---- mission state (10 values)
    mission = str(g("action_state") or "IDLE").strip().upper()
    if mission not in V1_ACTION_STATES:
        if mission in ("EXTINGUISHING", "BLOCKED"):          # tolerate legacy names
            mission = {"EXTINGUISHING": "SPRAYING", "BLOCKED": "OBSTACLE_BLOCKED"}[mission]
        else:
            issues.append(f"schema_v1: unknown action_state '{mission}' - shown as IDLE")
            mission = "IDLE"

    # ---- clusters & fire cells
    clusters = []
    for i, cl in enumerate(g("fire_clusters") if isinstance(g("fire_clusters"), list) else []):
        if isinstance(cl, dict):
            clusters.append({"id": cl.get("id", i), "cells": _cells(cl.get("cells")),
                             "zone": cl.get("zone"), "water_allowed": _as_bool(cl.get("water_allowed")),
                             "conf": _as_num(cl.get("conf", cl.get("confidence")), 1.0)})
    selected = g("selected_fire_cluster") if isinstance(g("selected_fire_cluster"), dict) else None
    sel_cells = _cells(selected.get("cells")) if selected else []

    fire_cells: list[dict] = []
    if isinstance(g("fire_cells"), list):
        for f in g("fire_cells"):
            cell = _as_cell(f)
            if cell:
                conf = _as_num(f.get("conf"), 1.0) if isinstance(f, dict) else 1.0
                fire_cells.append({"row": cell[0], "col": cell[1], "conf": max(0.0, min(1.0, conf))})
    else:                                                    # flatten clusters
        seen = set()
        for cl in clusters + ([{"cells": sel_cells, "conf": 1.0}] if sel_cells else []):
            for cell in cl["cells"]:
                if cell not in seen:
                    seen.add(cell)
                    fire_cells.append({"row": cell[0], "col": cell[1], "conf": max(0.0, min(1.0, cl["conf"]))})
    dropped = [f for f in fire_cells if not mall.is_free((f["row"], f["col"]))]
    if dropped:
        issues.append(f"schema_v1: dropped {len(dropped)} fire cell(s) outside the grid or inside a wall")
        fire_cells = [f for f in fire_cells if mall.is_free((f["row"], f["col"]))]

    # ---- vision status
    status = str(g("status") or g("vision_status") or "").strip().upper()
    if status not in STATUS_VALUES:
        status = "FIRE" if fire_cells else "SAFE"

    # ---- robot pose
    robot = {"detected": False, "row": None, "col": None, "heading": None}
    pos = _as_cell(g("robot_position"))
    heading = str(g("robot_heading") or "").strip().upper()
    if pos is not None:
        if not mall.is_free(pos):
            issues.append(f"schema_v1: robot_position {list(pos)} is outside the grid or a wall - ignored")
        else:
            if heading not in HEADING_VALUES:
                if heading:
                    issues.append(f"schema_v1: robot_heading '{heading}' invalid - shown as N")
                heading = "N"
            robot = {"detected": True, "row": pos[0], "col": pos[1], "heading": heading}

    ts = _parse_ts(g("timestamp"))
    if ts is None:
        issues.append("schema_v1: timestamp missing - staleness cannot be checked")
        ts = now
    vision = {"timestamp": ts, "status": status,
              "confidence": max(0.0, min(1.0, _as_num(g("confidence"), 1.0))),
              "fire_cells": fire_cells, "robot": robot}

    # ---- navigation decision (internal shape)
    zone = g("selected_fire_zone") or (selected.get("zone") if selected else None)
    if zone in ("default", "retail_corridor") and zone not in mall.zones:
        zone = mall.default_zone                      # corridor zone name differs between config layouts
    if zone is not None and zone not in mall.zones:
        issues.append(f"schema_v1: unknown zone '{zone}' - co-pilot uses general SOP")
    cfg_water = mall.zones[zone]["water_allowed"] if zone in mall.zones else True
    v1_water = _as_bool(g("water_allowed"))
    if v1_water is None and selected:
        v1_water = _as_bool(selected.get("water_allowed"))
    water_allowed = (True if v1_water is None else v1_water) and cfg_water   # safety: config can only restrict

    cmd = str(g("next_command") or "S").strip().upper()
    if cmd not in COMMANDS:
        issues.append(f"schema_v1: next_command '{cmd}' invalid - shown as S")
        cmd = "S"
    if cmd == "W" and (mission == "SAFETY_HOLD" or not water_allowed):
        issues.append("SAFETY VIOLATION: controller reports W (water) in a no-water zone")

    queue = [str(c).strip().upper()[:1] for c in (g("commands_queue") or []) if isinstance(c, str) and c.strip()]
    queue = [c for c in queue if c in COMMANDS]
    reason_bits = [mission.replace("_", " ").title()]
    if zone:
        reason_bits.append(f"zone {str(zone).replace('_', ' ')}")
    if g("error_message"):
        reason_bits.append(str(g("error_message")))
    standoff = _as_cell(g("target_standoff_cell"))
    navigation = {
        "action_state": V1_TO_INTERNAL[mission],
        "selected_fire_zone": zone if zone in mall.zones else None,
        "fire_cluster_cells": [list(c) for c in (sel_cells or [])],
        "target_standoff_cell": list(standoff) if standoff and mall.is_free(standoff) else None,
        "priority_score": _as_num(g("priority_score"), 0.0),
        "water_allowed": bool(water_allowed),
        "path": [list(c) for c in _cells(g("path")) if mall.in_bounds(c)],
        "next_command": cmd,
        "reason": " · ".join(reason_bits),
        "commands_queue": queue,
    }

    warnings = g("warnings")
    warnings = [str(w) for w in warnings] if isinstance(warnings, list) else ([str(warnings)] if warnings else [])
    ack = str(g("last_ack") or "-").strip().upper()[:1] or "-"
    telemetry = {
        "bluetooth_connected": _as_bool(g("bluetooth_connected")),
        "pump_on": _as_bool(g("pump_on")),
        "flame_confirmed": _as_bool(g("flame_confirmed")),
        "obstacle_detected": _as_bool(g("obstacle_detected")),
        "last_ack": ack if ack in ("K", "O", "B") else "-",
    }
    return {"vision": vision, "navigation": navigation, "mission_state": mission,
            "telemetry": telemetry, "error_code": g("error_code"), "error_message": g("error_message"),
            "controller_warnings": warnings, "command_log": _command_log(g("command_log"), mission),
            "clusters": clusters, "issues": issues}


# ============================================================== public entry point
def load_live_state(shared_dir: Path, mall, now: float | None = None) -> dict:
    """
    Discover + read + normalize the active live state file. Never raises.

    Returns the normalize_live_state() keys plus:
      source               "state.json" | "live_state.json" | None
      schema               "schema_v1" | "legacy" | None
      mission_state        raw schema_v1 action_state (10 values), legacy action_state, or None
      telemetry            dict (schema_v1 hardware/link fields) or None for legacy
      error_code / error_message / controller_warnings / command_log
    """
    now = time.time() if now is None else now
    raw, source, read_issues = discover_state(shared_dir)
    extra = {"source": source, "schema": None, "mission_state": None, "telemetry": None,
             "error_code": None, "error_message": None, "controller_warnings": [], "command_log": []}

    if raw is None:
        out = normalize_live_state(None, mall, now)
        out["issues"] = read_issues
        return {**out, **extra}

    if is_schema_v1(raw):
        try:
            v1 = adapt_schema_v1(raw, mall, now)
        except Exception as e:                       # defensive: never take the dashboard down
            out = normalize_live_state({}, mall, now)
            out["issues"] = [*read_issues, f"schema_v1 adapter error: {type(e).__name__}: {e}"]
            return {**out, **extra, "schema": "schema_v1"}
        out = normalize_live_state({"vision": v1["vision"]}, mall, now)
        out["navigation"] = v1["navigation"]
        out["issues"] = read_issues + v1["issues"] + out["issues"]
        extra.update(schema="schema_v1", mission_state=v1["mission_state"], telemetry=v1["telemetry"],
                     error_code=v1["error_code"], error_message=v1["error_message"],
                     controller_warnings=v1["controller_warnings"], command_log=v1["command_log"])
        return {**out, **extra}

    out = normalize_live_state(raw, mall, now)
    out["issues"] = read_issues + out["issues"]
    extra.update(schema="legacy",
                 mission_state=(out["navigation"] or {}).get("action_state"))
    return {**out, **extra}
