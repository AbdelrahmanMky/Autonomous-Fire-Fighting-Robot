"""
Lenient, render-oriented view of shared/config.json for the dashboard, simulator, RAG
co-pilot and vision module (Member 3 / Member 1 side).

Member 2's strict validator stays in shared/config_loader.py and is the source of truth
for the controller. This module never raises: it normalizes whatever it is given so the
UI and the detector keep working on partial or experimental configs.

Native format (matches Member 2's schema; extra keys are ours and optional):

    {
      "grid":  {"size": 6, "cell_cm": 30, "walls": [[0, 1, ...], ...]},
      "zones": {"electrical_room": {"cells": [[0, 4]], "weight": 3.0, "water_allowed": false},
                "food_court": {...}, "main_exit": {...},
                "default": {"cells": [], "weight": 1.0, "water_allowed": true}},
      "exits": {...}, "robot_start": {...}, "bluetooth": {...}        <- optional
    }

Also accepted: the legacy flat layout (grid_rows / grid_cols / walls, and a zone whose
"cells" is the string "default"). Missing optional keys get safe defaults, so dropping in
Member 2's own config.json never crashes the dashboard or the vision module.

Set MALL_CONFIG_PATH to load a different file (used by the compatibility tests).
"""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG_PATH = ROOT / "shared" / "config.json"

HEADINGS = ("N", "E", "S", "W")
ZONE_LABELS = {
    "default": "Retail Corridor",
    "retail_corridor": "Retail Corridor",
    "electrical_room": "Electrical Room",
    "food_court": "Food Court",
    "main_exit": "Main Exit",
}
DEFAULT_BLUETOOTH = {"port": "COM5", "baud_rate": 9600}

_cache: dict[tuple[str, float], dict] = {}


def zone_label(name: str | None) -> str:
    """Human label for a zone key ("default" -> "Retail Corridor")."""
    if not name:
        return ""
    return ZONE_LABELS.get(str(name), str(name).replace("_", " ").title())


def config_path() -> Path:
    return Path(os.environ.get("MALL_CONFIG_PATH") or DEFAULT_CONFIG_PATH)


def _int(x, default: int | None = None) -> int | None:
    if isinstance(x, bool):
        return default
    try:
        return int(x)
    except (TypeError, ValueError):
        return default


def _cell(x) -> tuple[int, int] | None:
    if isinstance(x, dict):
        r, c = _int(x.get("row")), _int(x.get("col"))
    elif isinstance(x, (list, tuple)) and len(x) >= 2:
        r, c = _int(x[0]), _int(x[1])
    else:
        return None
    return (r, c) if r is not None and c is not None else None


def normalize_config(raw: dict) -> dict:
    """Return a normalized config dict. Never raises on missing/odd keys."""
    raw = raw if isinstance(raw, dict) else {}
    grid = raw.get("grid") if isinstance(raw.get("grid"), dict) else {}

    walls = grid.get("walls") if grid.get("walls") is not None else raw.get("walls")
    size = _int(grid.get("size"))
    rows = _int(grid.get("rows")) or size or _int(raw.get("grid_rows")) or (len(walls) if isinstance(walls, list) and walls else 6)
    cols = _int(grid.get("cols")) or size or _int(raw.get("grid_cols")) or (
        len(walls[0]) if isinstance(walls, list) and walls and isinstance(walls[0], list) else rows)
    shape_ok = (isinstance(walls, list) and len(walls) == rows
                and all(isinstance(r, list) and len(r) == cols for r in walls))
    walls = [[1 if v else 0 for v in r] for r in walls] if shape_ok else [[0] * cols for _ in range(rows)]

    def free(cell) -> bool:
        return cell is not None and 0 <= cell[0] < rows and 0 <= cell[1] < cols and walls[cell[0]][cell[1]] == 0

    zones: dict[str, dict] = {}
    default_zone = None
    for name, z in (raw.get("zones") or {}).items():
        if not isinstance(z, dict):
            continue
        cells_raw = z.get("cells")
        is_default = name == "default" or cells_raw == "default"
        cells = "default" if is_default else [list(c) for c in (_cell(x) for x in (cells_raw or [])) if free(c)]
        water = z.get("water_allowed", True)
        zones[name] = {"cells": cells,
                       "weight": float(z.get("weight", 1.0) or 0.0) if not isinstance(z.get("weight"), bool) else 1.0,
                       "water_allowed": bool(water) if isinstance(water, bool) else True}
        if is_default and default_zone is None:
            default_zone = name
    if default_zone is None:
        default_zone = "default"
        zones["default"] = {"cells": "default", "weight": 1.0, "water_allowed": True}

    exits: dict[str, list[int]] = {}
    for name, cell in (raw.get("exits") or {}).items():
        c = _cell(cell)
        if free(c):
            exits[str(name)] = [c[0], c[1]]
    if not exits:                                   # derive from the main_exit zone when absent
        mz = zones.get("main_exit", {}).get("cells")
        if isinstance(mz, list) and mz:
            exits["Main Exit"] = list(mz[0])

    rs = raw.get("robot_start") if isinstance(raw.get("robot_start"), dict) else {}
    start = _cell(rs)
    heading = str(rs.get("heading", "N")).upper()
    if not free(start) or heading not in HEADINGS:
        free_cells = [(r, c) for r in range(rows) for c in range(cols) if walls[r][c] == 0] or [(0, 0)]
        mid_r, mid_c = (rows - 1) / 2.0, (cols - 1) / 2.0           # dock near the centre, not in a corner
        start = min(free_cells, key=lambda p: (abs(p[0] - mid_r) + abs(p[1] - mid_c), p))
        heading = "N"

    bt = raw.get("bluetooth") if isinstance(raw.get("bluetooth"), dict) else {}
    baud = _int(bt.get("baud_rate", bt.get("baudrate")), DEFAULT_BLUETOOTH["baud_rate"])   # ours | Member 2's key
    bluetooth = {"port": str(bt.get("port") or DEFAULT_BLUETOOTH["port"]),
                 "baud_rate": baud or DEFAULT_BLUETOOTH["baud_rate"]}

    return {
        "rows": rows, "cols": cols, "size": rows if rows == cols else None,
        "grid_rows": rows, "grid_cols": cols,                 # legacy aliases
        "cell_cm": float(grid.get("cell_cm") or raw.get("cell_cm") or 30),
        "walls": walls, "zones": zones, "default_zone": default_zone, "exits": exits,
        "robot_start": {"row": start[0], "col": start[1], "heading": heading},
        "bluetooth": bluetooth, "raw": raw,
    }


def load_config(path: Path | None = None) -> dict:
    """Load + normalize config.json (cached until the file changes). Returns a deep copy.
    A missing or unreadable file yields an open 6x6 default grid instead of raising."""
    p = Path(path) if path else config_path()
    try:
        mtime = p.stat().st_mtime
    except OSError:
        mtime = -1.0
    key = (str(p), mtime)
    if key not in _cache:
        try:
            raw = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            raw = {}
        _cache.clear()
        _cache[key] = normalize_config(raw)
    return copy.deepcopy(_cache[key])
