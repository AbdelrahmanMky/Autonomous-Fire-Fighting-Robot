"""Domain model tests moved from ``test_config_loader.py`` (schema, commands, headings, clusters)."""

from __future__ import annotations

import pytest

from shared.models import (
    DECISION_KEYS,
    SCHEMA_VERSION,
    ActionState,
    Command,
    Decision,
    ErrorCode,
    FireCluster,
    Heading,
)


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
