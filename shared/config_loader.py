"""Load and validate the team-shared config.

The file is team-owned. This loader checks shape and types, warns on unknown
keys, and never renames ``grid`` or ``zones``. Map cells, zone weights, and
priority weights in the shipped file are ``EXAMPLE_UNAPPROVED``.
"""

from __future__ import annotations

import copy
import json
import logging
import math
from pathlib import Path
from typing import Any

logger = logging.getLogger(__name__)

DEFAULT_CONFIG_PATH: Path = Path(__file__).resolve().parent / "config.json"

_REQUIRED_TOP_LEVEL: tuple[str, ...] = (
    "grid",
    "zones",
    "priority",
    "navigation",
    "controller",
    "bluetooth",
    "vision",
    "output",
)

_KNOWN_TOP_LEVEL: frozenset[str] = frozenset(
    {"_status", "mock_bt", *_REQUIRED_TOP_LEVEL}
)

_NAMED_ZONES_EXPECTED: tuple[str, ...] = (
    "electrical_room",
    "food_court",
    "main_exit",
)

_SECTION_KEYS: dict[str, frozenset[str]] = {
    "grid": frozenset({"size", "cell_cm", "walls"}),
    "priority": frozenset({"_status", "w1", "w2", "w3"}),
    "navigation": frozenset(
        {
            "approach_when_water_forbidden",
            "skip_water_forbidden_if_alternatives",
            "min_fire_conf",
        }
    ),
    "controller": frozenset(
        {
            "settle_time_s",
            "robot_lost_grace_frames",
            "max_obstacle_replans",
            "tick_interval_s",
            "resync_frames",
            "blocked_cell_ttl_ticks",
            "max_spray_s",
            "auto_reconnect",
        }
    ),
    "bluetooth": frozenset(
        {
            "enabled",
            "mock",
            "port",
            "baudrate",
            "timeout",
            "write_timeout",
            "ack_timeout_s",
            "ack_commands",
            "command_log_size",
        }
    ),
    "vision": frozenset({"source", "scenario"}),
    "output": frozenset({"state_path", "mirror_path"}),
}

_ZONE_KEYS: frozenset[str] = frozenset({"cells", "weight", "water_allowed"})
_ACK_COMMANDS: tuple[str, ...] = ("F", "L", "R", "S", "W", "X")
_CELL_CM_FOR_SIZE: dict[int, int] = {5: 30, 6: 25}

_cache: dict[str, dict[str, Any]] = {}


class ConfigError(Exception):
    """Raised when the shared config is missing, unreadable, or invalid.

    The message names the key path and the violated rule. Callers must not
    continue with a partial config. This is a failure, not a warning.
    """


def load_config(path: Path | str | None = None, *, use_cache: bool = True) -> dict[str, Any]:
    """Load a config file, validate it, and return a normalized copy.

    Inputs:
        path: JSON file to read. ``None`` selects ``shared/config.json``
            beside this module.
        use_cache: when true and ``path`` is the default file, reuse the
            last validated result. The returned object is always a deep copy.
    Outputs:
        A validated config dict. ``bluetooth.mock`` is always present.
        A top-level ``mock_bt`` alias is applied only when ``bluetooth.mock``
        is absent, then removed from the result so callers see one key.
    Failure behavior:
        ``ConfigError`` if the file is missing, JSON is invalid, or validation
        fails. Unknown keys, a non-9600 baud rate, a ``cell_cm`` that does not
        match the 5×5/30 cm or 6×6/25 cm example convention, a missing expected
        zone name, and a ``mock_bt`` / ``bluetooth.mock`` disagreement are
        warnings, not errors. Official map data is not invented here.
    """
    config_path = DEFAULT_CONFIG_PATH if path is None else Path(path)
    cache_key = str(config_path.resolve()) if config_path.exists() else str(config_path)
    if use_cache and path is None and cache_key in _cache:
        return copy.deepcopy(_cache[cache_key])

    if not config_path.is_file():
        raise ConfigError(f"Config file not found: {config_path}")

    try:
        raw_text = config_path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"Cannot read config file {config_path}: {exc}") from exc

    try:
        raw = json.loads(raw_text)
    except json.JSONDecodeError as exc:
        raise ConfigError(
            f"Config file {config_path} is not valid JSON: {exc.msg} (line {exc.lineno})"
        ) from exc

    validated = validate_config(raw)
    if path is None:
        _cache[cache_key] = copy.deepcopy(validated)
    return validated


def validate_config(raw: dict[str, Any]) -> dict[str, Any]:
    """Validate a config object and return a deep-copied normalized dict.

    Inputs:
        raw: a decoded JSON object (or an equivalent dict).
    Outputs:
        A deep copy that passed every hard check. ``bluetooth.mock`` is set.
    Failure behavior:
        ``ConfigError`` with a key path on any hard failure. The input dict
        is not modified. Warnings are logged for unknown keys and the soft
        checks described in ``load_config``.
    """
    if not isinstance(raw, dict):
        raise ConfigError(
            f"Config root must be a JSON object, got {type(raw).__name__}"
        )

    data = copy.deepcopy(raw)
    _warn_unknown_keys("config", data, _KNOWN_TOP_LEVEL)
    _apply_mock_bt_alias(data)

    missing = [key for key in _REQUIRED_TOP_LEVEL if key not in data]
    if missing:
        raise ConfigError(f"Config is missing required keys: {', '.join(missing)}")

    for section, allowed in _SECTION_KEYS.items():
        if not isinstance(data[section], dict):
            raise ConfigError(
                f"{section} must be an object, got {type(data[section]).__name__}"
            )
        _warn_unknown_keys(section, data[section], allowed)

    _validate_grid(data["grid"])
    _validate_zones(data["zones"], data["grid"])
    _validate_priority(data["priority"])
    _validate_navigation(data["navigation"])
    _validate_controller(data["controller"])
    _validate_bluetooth(data["bluetooth"])
    _validate_vision(data["vision"])
    _validate_output(data["output"])
    return data


def clear_config_cache() -> None:
    """Drop the cached default config.

    Inputs: none.
    Outputs: none.
    Failure behavior: none. The next default ``load_config`` reads the file again.
    """
    _cache.clear()


def _apply_mock_bt_alias(data: dict[str, Any]) -> None:
    if "mock_bt" not in data:
        return
    alias = data["mock_bt"]
    if not isinstance(alias, bool):
        raise ConfigError(
            f"mock_bt must be a boolean, got {type(alias).__name__}"
        )
    bluetooth = data.get("bluetooth")
    if not isinstance(bluetooth, dict):
        raise ConfigError("bluetooth must be an object before mock_bt can be applied")
    if "mock" not in bluetooth:
        bluetooth["mock"] = alias
        logger.warning(
            "Top-level mock_bt is an alias; set bluetooth.mock=%s and prefer that key",
            alias,
        )
    elif bluetooth["mock"] != alias:
        logger.warning(
            "mock_bt=%s disagrees with bluetooth.mock=%s; keeping bluetooth.mock",
            alias,
            bluetooth["mock"],
        )
    del data["mock_bt"]


def _warn_unknown_keys(path: str, obj: dict[str, Any], allowed: frozenset[str]) -> None:
    unknown = sorted(key for key in obj if key not in allowed)
    if unknown:
        logger.warning("%s has unknown keys (kept, not fatal): %s", path, ", ".join(unknown))


def _validate_grid(grid: dict[str, Any]) -> None:
    for key in ("size", "cell_cm", "walls"):
        if key not in grid:
            raise ConfigError(f"grid.{key} is required")
    size = _as_int(grid["size"], "grid.size")
    if size not in (5, 6):
        raise ConfigError(f"grid.size must be 5 or 6, got {size}")
    cell_cm = _as_int(grid["cell_cm"], "grid.cell_cm")
    if cell_cm <= 0:
        raise ConfigError(f"grid.cell_cm must be positive, got {cell_cm}")
    expected_cm = _CELL_CM_FOR_SIZE[size]
    if cell_cm != expected_cm:
        logger.warning(
            "grid.cell_cm=%s does not match the example convention for a %sx%s grid (%s cm). "
            "Values are EXAMPLE_UNAPPROVED.",
            cell_cm,
            size,
            size,
            expected_cm,
        )
    walls = grid["walls"]
    if not isinstance(walls, list) or len(walls) != size:
        raise ConfigError(
            f"grid.walls must be a {size}x{size} matrix, got "
            f"{len(walls) if isinstance(walls, list) else type(walls).__name__} rows"
        )
    for row_index, row in enumerate(walls):
        if not isinstance(row, list) or len(row) != size:
            got = len(row) if isinstance(row, list) else type(row).__name__
            raise ConfigError(
                f"grid.walls[{row_index}] must have length {size}, got {got}"
            )
        for col_index, cell in enumerate(row):
            if type(cell) is not int or cell not in (0, 1):
                raise ConfigError(
                    f"grid.walls[{row_index}][{col_index}] must be 0 (free) or 1 (wall), got {cell!r}"
                )


def _validate_zones(zones: dict[str, Any], grid: dict[str, Any]) -> None:
    if "default" not in zones:
        raise ConfigError("zones.default is required")
    size = grid["size"]
    walls = grid["walls"]
    claimed: dict[tuple[int, int], str] = {}
    missing_names = [name for name in _NAMED_ZONES_EXPECTED if name not in zones]
    if missing_names:
        logger.warning(
            "zones is missing expected names (not fatal; team owns zone keys): %s",
            ", ".join(missing_names),
        )
    for name, zone in zones.items():
        path = f"zones.{name}"
        if not isinstance(zone, dict):
            raise ConfigError(f"{path} must be an object, got {type(zone).__name__}")
        _warn_unknown_keys(path, zone, _ZONE_KEYS)
        if "weight" not in zone or "water_allowed" not in zone:
            raise ConfigError(f"{path} requires weight and water_allowed")
        _as_number(zone["weight"], f"{path}.weight")
        if not isinstance(zone["water_allowed"], bool):
            raise ConfigError(
                f"{path}.water_allowed must be a boolean, got {type(zone['water_allowed']).__name__}"
            )
        cells = zone.get("cells")
        if name == "default":
            if cells:
                raise ConfigError("zones.default must not list cells; it covers unassigned free cells")
            continue
        if not isinstance(cells, list) or len(cells) == 0:
            raise ConfigError(f"{path}.cells must be a non-empty list of [row, col]")
        for index, cell in enumerate(cells):
            row, col = _parse_cell(cell, f"{path}.cells[{index}]", size)
            if walls[row][col] == 1:
                raise ConfigError(
                    f"{path}.cells[{index}] = [{row}, {col}] lies on a wall"
                )
            owner = claimed.get((row, col))
            if owner is not None:
                raise ConfigError(
                    f"{path}.cells[{index}] = [{row}, {col}] is already in zones.{owner}"
                )
            claimed[(row, col)] = name


def _parse_cell(cell: Any, path: str, size: int) -> tuple[int, int]:
    if (
        not isinstance(cell, list)
        or len(cell) != 2
        or type(cell[0]) is not int
        or type(cell[1]) is not int
    ):
        raise ConfigError(f"{path} must be [row, col] integers, got {cell!r}")
    row, col = cell
    if row < 0 or col < 0 or row >= size or col >= size:
        raise ConfigError(f"{path} = [{row}, {col}] is out of bounds on a {size}x{size} grid")
    return row, col


def _validate_priority(priority: dict[str, Any]) -> None:
    for key in ("w1", "w2", "w3"):
        if key not in priority:
            raise ConfigError(f"priority.{key} is required")
        _as_number(priority[key], f"priority.{key}")
    status = priority.get("_status")
    if status is not None and not isinstance(status, str):
        raise ConfigError("priority._status must be a string when present")


def _validate_navigation(navigation: dict[str, Any]) -> None:
    for key in (
        "approach_when_water_forbidden",
        "skip_water_forbidden_if_alternatives",
    ):
        if key not in navigation:
            raise ConfigError(f"navigation.{key} is required")
        if not isinstance(navigation[key], bool):
            raise ConfigError(f"navigation.{key} must be a boolean")
    if "min_fire_conf" not in navigation:
        raise ConfigError("navigation.min_fire_conf is required")
    conf = _as_number(navigation["min_fire_conf"], "navigation.min_fire_conf")
    if conf < 0 or conf > 1:
        raise ConfigError(
            f"navigation.min_fire_conf must be between 0 and 1, got {conf}"
        )


def _validate_controller(controller: dict[str, Any]) -> None:
    for key in ("settle_time_s", "tick_interval_s"):
        if key not in controller:
            raise ConfigError(f"controller.{key} is required")
        number = _as_number(controller[key], f"controller.{key}")
        if number < 0:
            raise ConfigError(f"controller.{key} must be >= 0, got {number}")
    for key in ("robot_lost_grace_frames", "max_obstacle_replans"):
        if key not in controller:
            raise ConfigError(f"controller.{key} is required")
        number = _as_int(controller[key], f"controller.{key}")
        if number < 0:
            raise ConfigError(f"controller.{key} must be >= 0, got {number}")
    for optional_pos_int in ("resync_frames", "blocked_cell_ttl_ticks"):
        if optional_pos_int in controller:
            val = _as_int(controller[optional_pos_int], f"controller.{optional_pos_int}")
            if val < 1:
                raise ConfigError(
                    f"controller.{optional_pos_int} must be >= 1, got {val}"
                )
    if "max_spray_s" in controller:
        spray_s = _as_number(controller["max_spray_s"], "controller.max_spray_s")
        if spray_s <= 0:
            raise ConfigError(f"controller.max_spray_s must be > 0, got {spray_s}")
    if "auto_reconnect" in controller:
        if not isinstance(controller["auto_reconnect"], bool):
            raise ConfigError("controller.auto_reconnect must be a boolean")


def _validate_bluetooth(bluetooth: dict[str, Any]) -> None:
    for key in ("enabled", "mock"):
        if key not in bluetooth:
            raise ConfigError(f"bluetooth.{key} is required")
        if not isinstance(bluetooth[key], bool):
            raise ConfigError(f"bluetooth.{key} must be a boolean")
    if "port" not in bluetooth or not isinstance(bluetooth["port"], str) or not bluetooth["port"]:
        raise ConfigError("bluetooth.port must be a non-empty string (example only, not a detected port)")
    if "baudrate" not in bluetooth:
        raise ConfigError("bluetooth.baudrate is required")
    baud = _as_int(bluetooth["baudrate"], "bluetooth.baudrate")
    if baud != 9600:
        logger.warning(
            "bluetooth.baudrate=%s; HC-05 data mode in this project is 9600",
            baud,
        )
    for key in ("timeout", "write_timeout"):
        if key not in bluetooth:
            raise ConfigError(f"bluetooth.{key} is required")
        number = _as_number(bluetooth[key], f"bluetooth.{key}")
        if number <= 0:
            raise ConfigError(f"bluetooth.{key} must be > 0, got {number}")
    acks = bluetooth.get("ack_timeout_s")
    if not isinstance(acks, dict):
        raise ConfigError("bluetooth.ack_timeout_s must be an object")
    unknown_cmds = sorted(key for key in acks if key not in _ACK_COMMANDS)
    if unknown_cmds:
        logger.warning(
            "bluetooth.ack_timeout_s has unknown command keys (kept, not fatal): %s",
            ", ".join(unknown_cmds),
        )
    missing = [cmd for cmd in _ACK_COMMANDS if cmd not in acks]
    if missing:
        raise ConfigError(
            "bluetooth.ack_timeout_s is missing timeouts for: " + ", ".join(missing)
        )
    for cmd in _ACK_COMMANDS:
        timeout = _as_number(acks[cmd], f"bluetooth.ack_timeout_s.{cmd}")
        if timeout <= 0:
            raise ConfigError(
                f"bluetooth.ack_timeout_s.{cmd} must be > 0, got {timeout}"
            )
    if "ack_commands" in bluetooth:
        ack_cmds = bluetooth["ack_commands"]
        if not isinstance(ack_cmds, list):
            raise ConfigError(
                f"bluetooth.ack_commands must be a list of command strings, got {type(ack_cmds).__name__}"
            )
        seen_ack_cmds: set[str] = set()
        for idx, item in enumerate(ack_cmds):
            if not isinstance(item, str) or item not in _ACK_COMMANDS:
                raise ConfigError(
                    f"bluetooth.ack_commands[{idx}] must be one of {', '.join(_ACK_COMMANDS)}; got {item!r}"
                )
            if item in seen_ack_cmds:
                raise ConfigError(
                    f"bluetooth.ack_commands contains duplicate command {item!r}"
                )
            seen_ack_cmds.add(item)
    if "command_log_size" in bluetooth:
        log_size = _as_int(bluetooth["command_log_size"], "bluetooth.command_log_size")
        if log_size <= 0:
            raise ConfigError(
                f"bluetooth.command_log_size must be > 0, got {log_size}"
            )


def _validate_vision(vision: dict[str, Any]) -> None:
    source = vision.get("source")
    if source not in ("mock", "detector"):
        raise ConfigError(
            'vision.source must be "mock" or "detector", got '
            f"{source!r}"
        )
    scenario = vision.get("scenario")
    if not isinstance(scenario, str) or not scenario:
        raise ConfigError("vision.scenario must be a non-empty string")


def _validate_output(output: dict[str, Any]) -> None:
    for key in ("state_path", "mirror_path"):
        value = output.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ConfigError(f"output.{key} must be a non-empty string")


def _as_int(value: Any, path: str) -> int:
    if type(value) is not int:
        raise ConfigError(f"{path} must be an integer, got {value!r}")
    return value


def _as_number(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{path} must be a number, got {type(value).__name__}")
    if not math.isfinite(float(value)):
        raise ConfigError(f"{path} must be a finite number, got {value!r}")
    return float(value)
