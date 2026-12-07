"""Config loader tests. Bad files must fail with ConfigError and a key path."""

from __future__ import annotations

import copy
import json
import logging
from pathlib import Path

import pytest

from shared.config_loader import ConfigError, clear_config_cache, load_config, validate_config
from shared.models import DECISION_KEYS, SCHEMA_VERSION, ActionState, Command, Decision, ErrorCode, FireCluster, Heading


def _write(tmp_path: Path, payload: dict) -> Path:
    path = tmp_path / "config.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


def _minimal(size: int = 6, cell_cm: int = 25) -> dict:
    row = [0] * size
    return {
        "_status": "EXAMPLE_UNAPPROVED",
        "grid": {"size": size, "cell_cm": cell_cm, "walls": [row[:] for _ in range(size)]},
        "zones": {
            "electrical_room": {
                "cells": [[0, size - 2], [0, size - 1]],
                "weight": 10,
                "water_allowed": False,
            },
            "food_court": {"cells": [[1, 0]], "weight": 6, "water_allowed": True},
            "main_exit": {"cells": [[size - 1, 0]], "weight": 8, "water_allowed": True},
            "default": {"weight": 1, "water_allowed": True},
        },
        "priority": {"_status": "EXAMPLE_UNAPPROVED", "w1": 3.0, "w2": 2.0, "w3": 1.0},
        "navigation": {
            "approach_when_water_forbidden": False,
            "skip_water_forbidden_if_alternatives": False,
            "min_fire_conf": 0.0,
        },
        "controller": {
            "settle_time_s": 0.5,
            "robot_lost_grace_frames": 3,
            "max_obstacle_replans": 3,
            "tick_interval_s": 0.5,
        },
        "bluetooth": {
            "enabled": True,
            "mock": True,
            "port": "COM5",
            "baudrate": 9600,
            "timeout": 1,
            "write_timeout": 1,
            "ack_timeout_s": {"F": 6, "L": 4, "R": 4, "S": 2, "W": 2, "X": 2},
        },
        "vision": {"source": "mock", "scenario": "one_fire"},
        "output": {
            "state_path": "shared/state.json",
            "mirror_path": "outputs/navigation_state.json",
        },
    }


def test_shipped_example_config_loads(example_config: dict) -> None:
    assert "EXAMPLE_UNAPPROVED" in example_config["_status"]
    assert example_config["grid"]["size"] == 6
    assert example_config["grid"]["cell_cm"] == 25
    assert len(example_config["grid"]["walls"]) == 6
    assert all(len(row) == 6 and set(row) == {0} for row in example_config["grid"]["walls"])
    assert example_config["zones"]["electrical_room"]["water_allowed"] is False
    assert example_config["bluetooth"]["mock"] is True
    assert example_config["bluetooth"]["baudrate"] == 9600
    assert example_config["output"]["state_path"] == "shared/state.json"
    assert example_config["priority"]["_status"] == "EXAMPLE_UNAPPROVED"


def test_load_config_returns_isolated_copies() -> None:
    clear_config_cache()
    first = load_config()
    first["bluetooth"]["port"] = "CHANGED"
    second = load_config()
    assert second["bluetooth"]["port"] == "COM5"


def test_five_by_five_config_loads() -> None:
    cfg = validate_config(_minimal(size=5, cell_cm=30))
    assert cfg["grid"]["size"] == 5
    assert len(cfg["grid"]["walls"]) == 5


def test_missing_file(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="not found"):
        load_config(tmp_path / "missing.json")


def test_invalid_json(tmp_path: Path) -> None:
    path = tmp_path / "config.json"
    path.write_text("{", encoding="utf-8")
    with pytest.raises(ConfigError, match="not valid JSON"):
        load_config(path)


def test_non_square_walls_raise() -> None:
    payload = _minimal()
    payload["grid"]["walls"][0] = [0, 0, 0]
    with pytest.raises(ConfigError, match=r"grid\.walls\[0\]"):
        validate_config(payload)


def test_wall_value_must_be_zero_or_one() -> None:
    payload = _minimal()
    payload["grid"]["walls"][1][1] = 2
    with pytest.raises(ConfigError, match=r"grid\.walls\[1\]\[1\]"):
        validate_config(payload)


def test_bool_wall_is_rejected() -> None:
    payload = _minimal()
    payload["grid"]["walls"][0][0] = True
    with pytest.raises(ConfigError, match="0 \\(free\\) or 1 \\(wall\\)"):
        validate_config(payload)


def test_size_must_be_five_or_six() -> None:
    payload = _minimal()
    payload["grid"]["size"] = 7
    with pytest.raises(ConfigError, match="grid.size must be 5 or 6"):
        validate_config(payload)


def test_zone_cell_out_of_bounds() -> None:
    payload = _minimal()
    payload["zones"]["food_court"]["cells"] = [[0, 9]]
    with pytest.raises(ConfigError, match="out of bounds"):
        validate_config(payload)


def test_zone_cell_on_wall() -> None:
    payload = _minimal()
    payload["grid"]["walls"][1][0] = 1
    with pytest.raises(ConfigError, match="lies on a wall"):
        validate_config(payload)


def test_overlapping_zone_cells() -> None:
    payload = _minimal()
    payload["zones"]["main_exit"]["cells"] = [[1, 0]]
    with pytest.raises(ConfigError, match="already in zones.food_court"):
        validate_config(payload)


def test_default_zone_cannot_list_cells() -> None:
    payload = _minimal()
    payload["zones"]["default"]["cells"] = [[4, 4]]
    with pytest.raises(ConfigError, match="zones.default must not list cells"):
        validate_config(payload)


def test_non_numeric_weight() -> None:
    payload = _minimal()
    payload["priority"]["w2"] = "high"
    with pytest.raises(ConfigError, match=r"priority\.w2 must be a number"):
        validate_config(payload)


def test_missing_section() -> None:
    payload = _minimal()
    del payload["controller"]
    with pytest.raises(ConfigError, match="missing required keys: controller"):
        validate_config(payload)


def test_min_fire_conf_range() -> None:
    payload = _minimal()
    payload["navigation"]["min_fire_conf"] = 1.5
    with pytest.raises(ConfigError, match="min_fire_conf"):
        validate_config(payload)


def test_baudrate_other_than_9600_warns(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal()
    payload["bluetooth"]["baudrate"] = 115200
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        cfg = validate_config(payload)
    assert cfg["bluetooth"]["baudrate"] == 115200
    assert "9600" in caplog.text


def test_cell_cm_convention_warns(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal(size=6, cell_cm=30)
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        cfg = validate_config(payload)
    assert cfg["grid"]["cell_cm"] == 30
    assert "EXAMPLE_UNAPPROVED" in caplog.text


def test_unknown_keys_warn_and_are_kept(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal()
    payload["team_note"] = "keep me"
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        cfg = validate_config(payload)
    assert cfg["team_note"] == "keep me"
    assert "unknown keys" in caplog.text
    assert "grid" in cfg and "zones" in cfg


def test_missing_expected_zone_name_warns(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal()
    del payload["zones"]["main_exit"]
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        validate_config(payload)
    assert "main_exit" in caplog.text


def test_mock_bt_alias_fills_bluetooth_mock(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal()
    del payload["bluetooth"]["mock"]
    payload["mock_bt"] = False
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        cfg = validate_config(payload)
    assert cfg["bluetooth"]["mock"] is False
    assert "mock_bt" not in cfg
    assert "alias" in caplog.text


def test_mock_bt_disagreement_keeps_canonical(caplog: pytest.LogCaptureFixture) -> None:
    payload = _minimal()
    payload["bluetooth"]["mock"] = True
    payload["mock_bt"] = False
    with caplog.at_level(logging.WARNING, logger="shared.config_loader"):
        cfg = validate_config(payload)
    assert cfg["bluetooth"]["mock"] is True
    assert "disagrees" in caplog.text


def test_validate_does_not_mutate_input() -> None:
    payload = _minimal()
    original = copy.deepcopy(payload)
    validate_config(payload)
    assert payload == original


def test_bad_config_from_disk_names_the_path(tmp_path: Path) -> None:
    payload = _minimal()
    payload["zones"]["electrical_room"]["cells"] = [[9, 0]]
    path = _write(tmp_path, payload)
    with pytest.raises(ConfigError, match="zones.electrical_room.cells"):
        load_config(path)


def test_decision_dict_always_has_schema_keys() -> None:
    payload = Decision().to_dict()
    assert list(payload) == list(DECISION_KEYS)
    assert payload["schema_version"] == SCHEMA_VERSION
    assert payload["action_state"] == ActionState.IDLE.value
    assert payload["error_code"] is None
    assert payload["warnings"] == []


def test_decision_serializes_error_code() -> None:
    payload = Decision(
        action_state=ActionState.PLANNING_ERROR,
        error_code=ErrorCode.ROBOT_NOT_DETECTED,
        error_message="robot not detected",
        next_command="S",
    ).to_dict()
    assert payload["action_state"] == "PLANNING_ERROR"
    assert payload["error_code"] == "ROBOT_NOT_DETECTED"
    assert payload["next_command"] == "S"


def test_command_parse_rejects_w1_and_w0() -> None:
    assert Command.parse("W") is Command.W
    assert Command.parse("X") is Command.X
    with pytest.raises(ValueError, match="W1/W0"):
        Command.parse("W1")
    with pytest.raises(ValueError, match="W1/W0"):
        Command.parse("W0")
    with pytest.raises(ValueError):
        Command.parse("f")


def test_heading_turns_clockwise() -> None:
    assert Heading.N.turned(1) is Heading.E
    assert Heading.N.turned(2) is Heading.S
    assert Heading.N.turned(-1) is Heading.W
    assert Heading.W.turned(1) is Heading.N


def test_fire_cluster_size_must_match_cells() -> None:
    with pytest.raises(ValueError, match="size"):
        FireCluster(id=0, cells=[], size=1, zone="default")
