"""Unit tests for ``tools/bt_console.py`` using a fake ``serial`` module and scripted input.

No physical HC-05 or Arduino hardware is used.
"""

from __future__ import annotations

import copy
import io
import json
from pathlib import Path
import sys
import types
from typing import Any

import pytest

from tools.bt_console import (
    EXIT_COMM_ERROR,
    EXIT_OK,
    EXIT_USAGE_OR_CONFIG,
    main,
)


class _FakeClock:
    def __init__(self) -> None:
        self.now = 10.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, s: float) -> None:
        self.now += s


def _install_fake_serial(
    monkeypatch: pytest.MonkeyPatch,
    *,
    ack_bytes: bytes = b"K",
    drop_ack: bool = False,
) -> list[Any]:
    instances: list[Any] = []

    class FakeSerial:
        def __init__(
            self,
            port: str,
            baudrate: int,
            timeout: float,
            write_timeout: float,
        ) -> None:
            self.port = port
            self.baudrate = baudrate
            self.timeout = timeout
            self.write_timeout = write_timeout
            self.is_open = True
            self.rx = bytearray()
            self.in_waiting = 0
            self.written: list[bytes] = []
            self.closed = False
            instances.append(self)

        def reset_input_buffer(self) -> None:
            self.rx.clear()
            self.in_waiting = 0

        def write(self, data: bytes) -> int:
            self.written.append(data)
            if not drop_ack:
                self.rx.extend(ack_bytes)
                self.in_waiting = len(self.rx)
            return len(data)

        def read(self, size: int) -> bytes:
            out = bytes(self.rx[:size])
            del self.rx[:size]
            self.in_waiting = len(self.rx)
            return out

        def close(self) -> None:
            self.closed = True
            self.is_open = False

    fake_mod = types.ModuleType("serial")
    fake_mod.Serial = FakeSerial  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "serial", fake_mod)
    return instances


def _write_cfg(tmp_path: Path, walled_6x6_config: dict[str, Any]) -> Path:
    cfg = copy.deepcopy(walled_6x6_config)
    cfg["bluetooth"]["ack_timeout_s"] = {
        "F": 0.5,
        "L": 0.5,
        "R": 0.5,
        "S": 0.5,
        "W": 0.5,
        "X": 0.5,
    }
    p = tmp_path / "config.json"
    p.write_text(json.dumps(cfg), encoding="utf-8")
    return p


def test_bt_console_refuses_mock_flag(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg_path = _write_cfg(tmp_path, walled_6x6_config)
    err = io.StringIO()
    code = main(["--config", str(cfg_path), "--mock"], err=err)
    assert code == EXIT_USAGE_OR_CONFIG
    assert "Refusing --mock" in err.getvalue()


def test_bt_console_ping_ok_and_no_ack(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path = _write_cfg(tmp_path, walled_6x6_config)
    clock = _FakeClock()

    instances_ok = _install_fake_serial(monkeypatch, ack_bytes=b"K")
    out_ok = io.StringIO()
    code_ok = main(
        ["--config", str(cfg_path), "--port", "COM6", "--baud", "9600", "--ping"],
        out=out_ok,
        clock=clock,
        sleep=clock.sleep,
    )
    assert code_ok == EXIT_OK
    assert "PING OK" in out_ok.getvalue()
    assert instances_ok[0].written == [b"S"]
    assert instances_ok[0].closed is True

    _install_fake_serial(monkeypatch, drop_ack=True)
    out_fail = io.StringIO()
    code_fail = main(
        ["--config", str(cfg_path), "--timeout", "0.2", "--ping"],
        out=out_fail,
        clock=clock,
        sleep=clock.sleep,
    )
    assert code_fail == EXIT_COMM_ERROR
    assert "PING NO ACK" in out_fail.getvalue()


def test_bt_console_interactive_commands_pump_guard_status_log_and_quit_cleanup(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path = _write_cfg(tmp_path, walled_6x6_config)
    clock = _FakeClock()

    # 1. Without --allow-pump: W is refused, F succeeds, status/log work, quit sends S & X:
    instances = _install_fake_serial(monkeypatch, ack_bytes=b"KB")
    inp = io.StringIO("W\nF\nBAD\nstatus\nlog\nquit\n")
    out = io.StringIO()
    code = main(
        ["--config", str(cfg_path), "--port", "COM7"],
        inp=inp,
        out=out,
        clock=clock,
        sleep=clock.sleep,
    )
    assert code == EXIT_OK
    text = out.getvalue()
    assert "REFUSED: 'W' requires --allow-pump" in text
    assert "result=K events=['B']" in text
    assert "InvalidCommandError" in text
    assert "connected=True" in text
    assert instances[0].written == [b"F", b"S", b"X"]
    assert instances[0].closed is True

    # 2. With --allow-pump: loud warning printed, W permitted ONLY for W, then reset:
    instances_pump = _install_fake_serial(monkeypatch, ack_bytes=b"K")
    inp_p = io.StringIO("W\nstatus\nquit\n")
    out_p = io.StringIO()
    code_p = main(
        ["--config", str(cfg_path), "--port", "COM7", "--allow-pump"],
        inp=inp_p,
        out=out_p,
        clock=clock,
        sleep=clock.sleep,
    )
    assert code_p == EXIT_OK
    text_p = out_p.getvalue()
    assert "WARNING: --allow-pump is ENABLED" in text_p
    assert "pump_permitted=False" in text_p  # reset immediately after W!
    assert instances_pump[0].written == [b"W", b"S", b"X"]
    assert instances_pump[0].closed is True
