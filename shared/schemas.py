"""
Shared integration contract for the Mall Fire-Fighting Robot.

Every message between modules is a plain JSON object whose shape is defined
here as a TypedDict, so `json.dumps(obj)` / `json.loads(text)` work directly.

Who writes what
---------------
Member 1 (Vision)      -> VisionState
Member 2 (Navigation)  -> NavigationDecision
Step 2 RAG co-pilot    -> EmergencyPlan
Live integration file  -> shared/live_state.json  (a LiveState object)
Live camera frame      -> shared/latest_frame.jpg

Conventions
-----------
* Grid cells are [row, col], 0-indexed, row 0 at the TOP of the map.
* Headings: "N" (row-1), "E" (col+1), "S" (row+1), "W" (col-1).
* timestamp: Unix seconds as a float (time.time()).
* Write live files ONLY via write_live_state() / write_latest_frame() (atomic, Windows-safe).
* Robot commands sent over Bluetooth (single ASCII char):
    F = move forward one cell     L = rotate 90 deg left
    R = rotate 90 deg right       S = stop / hold
    W = water pump ON (spray)     X = water pump OFF
"""

from __future__ import annotations

import json
import os
import tempfile
import time
from typing import Literal, TypedDict

# --------------------------------------------------------------------------
# Literal value sets
# --------------------------------------------------------------------------
Status = Literal["SAFE", "SMOKE", "FIRE"]
Heading = Literal["N", "E", "S", "W"]
ActionState = Literal["IDLE", "NAVIGATING", "EXTINGUISHING", "SAFETY_HOLD", "BLOCKED"]
Command = Literal["F", "L", "R", "S", "W", "X"]
Severity = Literal["LOW", "MEDIUM", "HIGH", "CRITICAL"]

STATUS_VALUES = ("SAFE", "SMOKE", "FIRE")
HEADING_VALUES = ("N", "E", "S", "W")
ACTION_STATES = ("IDLE", "NAVIGATING", "EXTINGUISHING", "SAFETY_HOLD", "BLOCKED")
COMMANDS = ("F", "L", "R", "S", "W", "X")

Cell = list[int]  # [row, col]


# --------------------------------------------------------------------------
# Member 1 -> VisionState
# --------------------------------------------------------------------------
class FireCell(TypedDict):
    row: int
    col: int
    conf: float  # 0.0 - 1.0


class RobotPose(TypedDict):
    detected: bool
    row: int | None
    col: int | None
    heading: Heading | None


class VisionState(TypedDict):
    timestamp: float
    status: Status
    confidence: float  # overall scene confidence 0.0 - 1.0
    fire_cells: list[FireCell]
    robot: RobotPose


# --------------------------------------------------------------------------
# Member 2 -> NavigationDecision
# --------------------------------------------------------------------------
class NavigationDecision(TypedDict):
    action_state: ActionState
    selected_fire_zone: str | None      # e.g. "food_court"
    fire_cluster_cells: list[Cell]         # cells of the chosen fire cluster
    target_standoff_cell: Cell | None   # safe cell next to the fire
    priority_score: float
    water_allowed: bool
    path: list[Cell]                       # robot cell ... standoff cell
    next_command: Command
    reason: str


# --------------------------------------------------------------------------
# Step 2 (RAG co-pilot) -> EmergencyPlan
# --------------------------------------------------------------------------
class EmergencyPlan(TypedDict):
    zone: str
    severity: Severity
    water_allowed: bool
    safety_warning: str
    nearest_exits: list[str]
    evacuation_steps: list[str]
    incident_report_ready: bool


class CopilotPlan(EmergencyPlan, total=False):
    """EmergencyPlan as returned by rag/copilot.py (extra provenance fields)."""
    retrieved_sources: list[str]   # e.g. ["SOP-02", "SOP-06"]
    engine_mode: str               # "LLM + RAG" | "Local RAG (Offline-Safe)"


# --------------------------------------------------------------------------
# shared/live_state.json
# --------------------------------------------------------------------------
class LiveState(TypedDict, total=False):
    vision: VisionState                  # required in practice
    navigation: NavigationDecision       # optional: dashboard computes one if missing
    emergency_plan: EmergencyPlan        # optional (Step 2)


# --------------------------------------------------------------------------
# Factories (safe defaults)
# --------------------------------------------------------------------------
def empty_vision_state() -> VisionState:
    return {
        "timestamp": time.time(),
        "status": "SAFE",
        "confidence": 1.0,
        "fire_cells": [],
        "robot": {"detected": False, "row": None, "col": None, "heading": None},
    }


def idle_navigation_decision(reason: str = "No fire detected") -> NavigationDecision:
    return {
        "action_state": "IDLE",
        "selected_fire_zone": None,
        "fire_cluster_cells": [],
        "target_standoff_cell": None,
        "priority_score": 0.0,
        "water_allowed": True,
        "path": [],
        "next_command": "S",
        "reason": reason,
    }


# --------------------------------------------------------------------------
# Lightweight validation (returns a list of problems; empty list = valid)
# --------------------------------------------------------------------------
def _is_num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _is_int(x) -> bool:
    return isinstance(x, int) and not isinstance(x, bool)


def validate_vision_state(d: dict) -> list[str]:
    if not isinstance(d, dict):
        return ["vision state must be a JSON object"]
    errs: list[str] = []
    for k in ("timestamp", "status", "confidence", "fire_cells", "robot"):
        if k not in d:
            errs.append(f"missing '{k}'")
    if errs:
        return errs
    if not _is_num(d["timestamp"]):
        errs.append("timestamp must be a number (time.time())")
    if d["status"] not in STATUS_VALUES:
        errs.append(f"status must be one of {STATUS_VALUES}")
    if not _is_num(d["confidence"]):
        errs.append("confidence must be a number 0.0-1.0")
    if not isinstance(d["fire_cells"], list):
        errs.append("fire_cells must be a list")
    else:
        for i, fc in enumerate(d["fire_cells"]):
            if not (isinstance(fc, dict) and _is_int(fc.get("row")) and _is_int(fc.get("col"))
                    and _is_num(fc.get("conf"))):
                errs.append(f"fire_cells[{i}] needs int row, int col, float conf")
    r = d["robot"]
    if not (isinstance(r, dict) and all(k in r for k in ("detected", "row", "col", "heading"))):
        errs.append("robot needs detected, row, col, heading")
    elif r["detected"]:
        if not (_is_int(r["row"]) and _is_int(r["col"])):
            errs.append("robot.row and robot.col must be ints when detected")
        if r["heading"] not in HEADING_VALUES:
            errs.append(f"robot.heading must be one of {HEADING_VALUES}")
    return errs


def validate_navigation_decision(d: dict) -> list[str]:
    if not isinstance(d, dict):
        return ["navigation decision must be a JSON object"]
    errs: list[str] = []
    for k in NavigationDecision.__annotations__:
        if k not in d:
            errs.append(f"missing '{k}'")
    if errs:
        return errs
    if d["action_state"] not in ACTION_STATES:
        errs.append(f"action_state must be one of {ACTION_STATES}")
    if d["next_command"] not in COMMANDS:
        errs.append(f"next_command must be one of {COMMANDS}")
    if d["action_state"] == "SAFETY_HOLD" and d["next_command"] == "W":
        errs.append("SAFETY_HOLD must never send W")
    return errs


# --------------------------------------------------------------------------
# File helpers for shared/live_state.json
# --------------------------------------------------------------------------
def _atomic_write(path: str, data: bytes) -> None:
    """Write to a temp file, then rename over the target, so readers never see a
    half-written file. Retries briefly: on Windows the rename fails with
    PermissionError while another process (the dashboard) has the file open."""
    folder = os.path.dirname(os.path.abspath(path))
    fd, tmp = tempfile.mkstemp(dir=folder, suffix=".tmp")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
        for attempt in range(20):
            try:
                os.replace(tmp, path)
                return
            except PermissionError:
                if attempt == 19:
                    raise
                time.sleep(0.01)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


def write_live_state(path: str, state: LiveState) -> None:
    """Atomically write shared/live_state.json (Members 1 & 2)."""
    _atomic_write(path, json.dumps(state, indent=2).encode("utf-8"))


def write_latest_frame(path: str, jpeg_bytes: bytes) -> None:
    """Atomically write shared/latest_frame.jpg, e.g. cv2.imencode('.jpg', frame)[1].tobytes()."""
    _atomic_write(path, jpeg_bytes)


def read_live_state(path: str) -> LiveState | None:
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None
