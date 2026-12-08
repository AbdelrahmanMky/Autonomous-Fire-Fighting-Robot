"""Golden schema-v1 contract freeze tests for Member 3 dashboard hand-off."""

from __future__ import annotations

import json
from pathlib import Path

from shared.models import (
    DECISION_KEYS,
    SCHEMA_VERSION,
    AckResult,
    ActionState,
    Command,
    ErrorCode,
)

ROOT = Path(__file__).resolve().parents[1]
GOLDEN_PATH = ROOT / "tests" / "golden" / "schema_v1.json"
CONTRACTS_MD_PATH = ROOT / "docs" / "CONTRACTS.md"

_DRIFT_MSG = "bump schema_version and update the golden file and CONTRACTS.md"


def test_schema_v1_golden_file_matches_models_exactly() -> None:
    golden = json.loads(GOLDEN_PATH.read_text(encoding="utf-8"))

    assert golden["schema_version"] == SCHEMA_VERSION, _DRIFT_MSG
    assert golden["decision_keys"] == list(DECISION_KEYS), _DRIFT_MSG
    assert golden["action_states"] == [item.value for item in ActionState], _DRIFT_MSG
    assert golden["error_codes"] == [item.value for item in ErrorCode], _DRIFT_MSG
    assert golden["commands"] == [item.value for item in Command], _DRIFT_MSG
    assert golden["ack_results"] == [item.value for item in AckResult], _DRIFT_MSG


def test_contracts_md_mentions_every_golden_key_and_enum_value() -> None:
    golden = json.loads(GOLDEN_PATH.read_text(encoding="utf-8"))
    contracts_text = CONTRACTS_MD_PATH.read_text(encoding="utf-8")

    for key in golden["decision_keys"]:
        assert key in contracts_text, f"{key!r} missing from docs/CONTRACTS.md; {_DRIFT_MSG}"

    for state in golden["action_states"]:
        assert state in contracts_text, f"{state!r} missing from docs/CONTRACTS.md; {_DRIFT_MSG}"

    for code in golden["error_codes"]:
        assert code in contracts_text, f"{code!r} missing from docs/CONTRACTS.md; {_DRIFT_MSG}"

    for cmd in golden["commands"]:
        assert f"`{cmd}`" in contracts_text, f"{cmd!r} missing from docs/CONTRACTS.md; {_DRIFT_MSG}"
