"""Unit tests for ``controller/state_writer.py`` (M7 atomic JSON state writer)."""

from __future__ import annotations

import json
import logging
import os
from pathlib import Path
from typing import Any

import pytest

from controller.state_writer import AtomicStateWriter
from shared.models import DECISION_KEYS, ActionState, Decision


def test_atomic_write_creates_directories_writes_primary_and_mirror() -> None:
    # Covered with tmp_path in test below; verify empty path rejection here:
    with pytest.raises(ValueError, match="non-empty"):
        AtomicStateWriter("   ")


def test_atomic_write_primary_and_mirror_have_all_schema_keys(
    tmp_path: Path,
) -> None:
    primary = tmp_path / "nested" / "shared" / "state.json"
    mirror = tmp_path / "nested" / "outputs" / "navigation_state.json"
    cfg = {
        "output": {
            "state_path": str(primary),
            "mirror_path": str(mirror),
        }
    }
    writer = AtomicStateWriter.from_config(cfg)
    payload = Decision(
        timestamp="2026-12-08T05:35:00+00:00",
        action_state=ActionState.NAVIGATING,
        next_command="F",
        commands_queue=["F", "R", "F"],
    ).to_dict()

    assert writer.write(payload) is True
    assert primary.is_file()
    assert mirror.is_file()

    for path in (primary, mirror):
        decoded = json.loads(path.read_text(encoding="utf-8"))
        assert list(decoded.keys()) == list(DECISION_KEYS)
        assert decoded["action_state"] == "NAVIGATING"
        assert decoded["next_command"] == "F"


def test_concurrent_reader_never_sees_partial_file_during_replace(
    tmp_path: Path,
) -> None:
    primary = tmp_path / "state.json"
    initial = Decision(action_state=ActionState.IDLE, timestamp="t0").to_dict()
    updated = Decision(
        action_state=ActionState.SPRAYING,
        pump_on=True,
        timestamp="t1",
    ).to_dict()

    observed_during_replace: list[dict[str, Any]] = []
    temp_dirs_seen: list[Path] = []

    def observing_replace(src: Path, dst: Path) -> None:
        temp_dirs_seen.append(src.parent)
        # While temp file is already flushed and right BEFORE os.replace runs,
        # a concurrent reader reading `dst` MUST still see the complete old JSON
        # (never an empty/truncated file), and `src` MUST be in the SAME directory!
        if dst.exists():
            observed_during_replace.append(
                json.loads(dst.read_text(encoding="utf-8"))
            )
        src_decoded = json.loads(src.read_text(encoding="utf-8"))
        assert list(src_decoded.keys()) == list(DECISION_KEYS)
        os.replace(src, dst)

    writer = AtomicStateWriter(primary, replace_fn=observing_replace)
    assert writer.write(initial) is True
    assert writer.write(updated) is True

    assert all(parent == primary.parent for parent in temp_dirs_seen)
    assert len(observed_during_replace) == 1
    assert observed_during_replace[0]["action_state"] == "IDLE"
    assert observed_during_replace[0]["timestamp"] == "t0"

    final_decoded = json.loads(primary.read_text(encoding="utf-8"))
    assert final_decoded["action_state"] == "SPRAYING"
    assert final_decoded["timestamp"] == "t1"
    # No leftover .tmp files in directory:
    assert list(tmp_path.glob("*.tmp")) == []


def test_write_failure_and_nan_rejection_log_error_and_never_raise(
    tmp_path: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    primary = tmp_path / "state.json"

    def failing_replace(_src: Path, _dst: Path) -> None:
        raise PermissionError("simulated Windows file lock")

    writer = AtomicStateWriter(primary, replace_fn=failing_replace)
    payload = Decision(action_state=ActionState.IDLE).to_dict()

    with caplog.at_level(logging.ERROR, logger="fire_robot.controller"):
        ok_fs = writer.write(payload)
    assert ok_fs is False
    assert "Atomic state write failed" in caplog.text
    # Leftover temp file cleaned up in finally:
    assert list(tmp_path.glob("*.tmp")) == []

    # NaN in payload rejected by allow_nan=False without raising:
    bad_nan = dict(payload)
    bad_nan["priority_score"] = float("nan")
    writer_real = AtomicStateWriter(primary)
    with caplog.at_level(logging.ERROR, logger="fire_robot.controller"):
        ok_nan = writer_real.write(bad_nan)
    assert ok_nan is False
