"""Atomic JSON state file writer for Member 3 dashboard hand-off (M7).

Writes ``output.state_path`` (default ``shared/state.json``) and mirrors to
``output.mirror_path`` (default ``outputs/navigation_state.json``) by writing a
temporary file in the **same directory** as each target and calling
``os.replace`` so a concurrent dashboard reader never observes a partial file.

All serializations enforce ``allow_nan=False`` (strict RFC 8259 JSON). Any I/O
or serialization failure is logged at ``ERROR`` and swallowed so state-file
glitches can never crash the robot control loop.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
import json
import logging
import os
from pathlib import Path
import tempfile
import time
from typing import Any

logger = logging.getLogger("fire_robot.controller")

_REPLACE_RETRIES: int = 10
_REPLACE_RETRY_DELAY_S: float = 0.01


def _replace_with_retry(src: Path, dst: Path) -> None:
    """``os.replace`` that retries briefly on ``PermissionError``.

    On Windows the rename fails while another process (the Streamlit dashboard)
    has ``dst`` open for its short read. Retrying for at most ~0.1 s keeps every
    tick's state write instead of dropping it. Other errors propagate unchanged.
    """
    for attempt in range(_REPLACE_RETRIES):
        try:
            os.replace(src, dst)
            return
        except PermissionError:
            if attempt == _REPLACE_RETRIES - 1:
                raise
            time.sleep(_REPLACE_RETRY_DELAY_S)


class AtomicStateWriter:
    """Crash-safe atomic JSON writer for primary and mirror state files."""

    def __init__(
        self,
        state_path: Path | str,
        mirror_path: Path | str | None = None,
        *,
        replace_fn: Callable[[Path, Path], None] | None = None,
    ) -> None:
        """Initialize writer paths.

        Inputs:
            state_path: primary output file path (e.g. ``shared/state.json``).
            mirror_path: optional secondary mirror path (e.g.
                ``outputs/navigation_state.json``). Ignored if ``None`` or
                resolving to the same file as ``state_path``.
            replace_fn: optional ``(src_path, dst_path) -> None`` hook defaulting
                to ``os.replace`` with a short ``PermissionError`` retry for
                Windows readers (injectable in tests to observe pre-replace
                atomicity or simulate filesystem failures).
        Outputs:
            Configured ``AtomicStateWriter``.
        Failure behavior:
            ``ValueError`` if ``state_path`` is empty. Runtime ``write()``
            calls never raise.
        """
        if not str(state_path).strip():
            raise ValueError("state_path must be a non-empty path")
        self._state_path = Path(state_path)
        self._mirror_path = (
            Path(mirror_path)
            if mirror_path is not None and str(mirror_path).strip()
            else None
        )
        self._replace_fn: Callable[[Path, Path], None] = (
            replace_fn if replace_fn is not None else _replace_with_retry
        )

    @classmethod
    def from_config(
        cls,
        config: Mapping[str, Any],
        *,
        base_dir: Path | str | None = None,
        replace_fn: Callable[[Path, Path], None] | None = None,
    ) -> AtomicStateWriter:
        """Construct an ``AtomicStateWriter`` from ``config["output"]``.

        Inputs:
            config: shared config mapping with ``output.state_path`` and
                optional ``output.mirror_path``.
            base_dir: optional base directory used to resolve relative paths.
            replace_fn: optional replacement hook for tests.
        Outputs:
            ``AtomicStateWriter`` instance.
        Failure behavior:
            ``ValueError`` if ``config["output"]["state_path"]`` is missing/empty.
        """
        out_cfg = config.get("output")
        if not isinstance(out_cfg, Mapping) or "state_path" not in out_cfg:
            raise ValueError("config['output']['state_path'] is required")

        raw_primary = Path(str(out_cfg["state_path"]))
        raw_mirror_val = out_cfg.get("mirror_path")
        raw_mirror = (
            Path(str(raw_mirror_val))
            if isinstance(raw_mirror_val, str) and raw_mirror_val.strip()
            else None
        )

        if base_dir is not None:
            root = Path(base_dir)
            if not raw_primary.is_absolute():
                raw_primary = root / raw_primary
            if raw_mirror is not None and not raw_mirror.is_absolute():
                raw_mirror = root / raw_mirror

        return cls(raw_primary, raw_mirror, replace_fn=replace_fn)

    @property
    def state_path(self) -> Path:
        """Primary state JSON file path."""
        return self._state_path

    @property
    def mirror_path(self) -> Path | None:
        """Optional mirror state JSON file path."""
        return self._mirror_path

    def write(self, state: Mapping[str, Any]) -> bool:
        """Atomically serialize ``state`` to ``state_path`` (and ``mirror_path``).

        Inputs:
            state: schema-v1 state dictionary.
        Outputs:
            ``True`` if every configured target was written; ``False`` if
            serialization or any target write failed (logged at ``ERROR``).
        Failure behavior:
            **Never raises.** Logs errors and returns ``False`` on failure.
        """
        try:
            payload = json.dumps(dict(state), indent=2, allow_nan=False) + "\n"
        except (TypeError, ValueError) as exc:
            logger.error("Failed to serialize controller state as strict JSON: %s", exc)
            return False

        ok_primary = self._write_one_target(self._state_path, payload)
        ok_mirror = True
        if self._mirror_path is not None and not _same_target(
            self._state_path, self._mirror_path
        ):
            ok_mirror = self._write_one_target(self._mirror_path, payload)

        return ok_primary and ok_mirror

    def _write_one_target(self, target: Path, payload: str) -> bool:
        tmp_path: Path | None = None
        try:
            parent = target.parent
            parent.mkdir(parents=True, exist_ok=True)
            fd, raw_tmp = tempfile.mkstemp(
                prefix=f".{target.name}.",
                suffix=".tmp",
                dir=str(parent),
            )
            tmp_path = Path(raw_tmp)
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
                handle.write(payload)
                handle.flush()
            self._replace_fn(tmp_path, target)
            tmp_path = None
            return True
        except Exception as exc:
            logger.error("Atomic state write failed for %s: %s", target, exc)
            return False
        finally:
            if tmp_path is not None:
                try:
                    if tmp_path.exists():
                        tmp_path.unlink()
                except OSError:
                    pass


def _same_target(a: Path, b: Path) -> bool:
    try:
        return a.resolve() == b.resolve()
    except OSError:
        return a == b
