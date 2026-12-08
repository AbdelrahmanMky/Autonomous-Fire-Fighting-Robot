"""Dedicated single-purpose unit tests for the M5 Bluetooth layer.

Zero hardware and zero real ``time.sleep`` calls are used: all timing runs on a
deterministic ``FakeClock`` and real-mode serial paths run against a fake
monkeypatched ``serial`` module.
"""

from __future__ import annotations

import copy
import importlib
import logging
import sys
import types
from typing import Any, Literal

import pytest

import bluetooth
from bluetooth import bt_sender as bt_sender_mod
from bluetooth.bt_sender import (
    AckPendingError,
    AckResult,
    BluetoothConnectionError,
    BluetoothError,
    BluetoothSender,
    InvalidCommandError,
    PumpInterlockError,
    UncertainStateError,
)
from bluetooth.mock_arduino import MockArduinoTransport, MockFaults
from bluetooth.transport import PySerialTransport, Transport
import navigation.bt_sender as nav_bt_shim


class FakeClock:
    """Deterministic virtual monotonic clock + zero-wait sleep function."""

    def __init__(self, start: float = 100.0) -> None:
        self.now: float = start
        self.sleep_calls: list[float] = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        assert seconds >= 0
        self.sleep_calls.append(seconds)
        self.now += seconds


class RecordingTransport:
    """Minimal raw-bytes ``Transport`` spy for byte-exact assertions."""

    def __init__(self) -> None:
        self.is_open: bool = False
        self.written_chunks: list[bytes] = []
        self.rx_buffer: bytearray = bytearray()
        self.reset_calls: int = 0
        self.fail_on_write: bool = False
        self.fail_on_read: bool = False

    def open(self) -> None:
        self.is_open = True

    def close(self) -> None:
        self.is_open = False

    def reset_input_buffer(self) -> None:
        self.reset_calls += 1
        self.rx_buffer.clear()

    def write(self, data: bytes) -> int:
        if self.fail_on_write or not self.is_open:
            raise BluetoothConnectionError("simulated transport write failure")
        self.written_chunks.append(data)
        return len(data)

    def read_available(self) -> bytes:
        if self.fail_on_read or not self.is_open:
            raise BluetoothConnectionError("simulated transport read failure")
        out = bytes(self.rx_buffer)
        self.rx_buffer.clear()
        return out


class StubWorld:
    """Minimal ``WorldHook`` test double for M5 unit tests."""

    def __init__(
        self,
        *,
        outcome: Literal["OK", "OBSTACLE"] = "OK",
        flame: bool = False,
    ) -> None:
        self.outcome = outcome
        self.flame = flame
        self.applied: list[str] = []

    def apply(self, cmd: str) -> Literal["OK", "OBSTACLE"]:
        self.applied.append(cmd)
        return self.outcome

    def flame_ahead(self) -> bool:
        return self.flame


def _bt_cfg(
    walled_6x6_config: dict[str, Any],
    *,
    enabled: bool = True,
    mock: bool = True,
    port: str = "COM5",
    log_size: int | None = None,
) -> dict[str, Any]:
    cfg = copy.deepcopy(walled_6x6_config)
    cfg["bluetooth"]["enabled"] = enabled
    cfg["bluetooth"]["mock"] = mock
    cfg["bluetooth"]["port"] = port
    if log_size is not None:
        cfg["bluetooth"]["command_log_size"] = log_size
    return cfg


def test_playbook_import_shim_exposes_identical_objects() -> None:
    for symbol in (
        "BluetoothSender",
        "Transport",
        "PySerialTransport",
        "MockArduinoTransport",
        "MockFaults",
        "AckResult",
        "BluetoothError",
        "BluetoothConnectionError",
        "InvalidCommandError",
        "PumpInterlockError",
        "AckPendingError",
        "UncertainStateError",
    ):
        assert getattr(nav_bt_shim, symbol) is getattr(bluetooth, symbol)
    assert issubclass(BluetoothConnectionError, BluetoothError)


def test_lazy_pyserial_import_allows_importing_without_serial_installed(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    transport_mod = importlib.import_module("bluetooth.transport")
    assert "serial" not in vars(transport_mod)

    monkeypatch.setitem(sys.modules, "serial", None)
    transport = PySerialTransport(port="COM9")
    with pytest.raises(BluetoothConnectionError, match="COM9"):
        transport.open()


def test_valid_commands_each_write_single_ascii_byte(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    for valid_cmd in ("F", "L", "R", "S", "W", "X"):
        sender.send_command(valid_cmd)
        assert spy.written_chunks[-1] == valid_cmd.encode("ascii")
        assert len(spy.written_chunks[-1]) == 1
        spy.rx_buffer.extend(b"K")
        assert sender.wait_for_ack() is AckResult.K


@pytest.mark.parametrize(
    "bad_cmd",
    ["W1", "W0", "", "FF", "f", None, 5, b"F"],
)
def test_invalid_command_input_rejected_with_zero_bytes_written(
    bad_cmd: Any,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    with pytest.raises(InvalidCommandError):
        sender.send_command(bad_cmd)
    assert spy.written_chunks == []


def test_k_ack_after_each_movement_command(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, ack_delay_s=0.25)
    assert isinstance(mock, Transport)

    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    for move in ("F", "L", "R"):
        sender.send_command(move)
        assert sender.awaiting_ack == move
        assert sender.wait_for_ack() is AckResult.K
        assert sender.awaiting_ack is None
        assert sender.last_ack is AckResult.K


def test_o_obstacle_response_instead_of_k(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    world = StubWorld(outcome="OBSTACLE", flame=False)
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.O
    assert sender.awaiting_ack is None
    assert sender.pending_acks == []
    assert sender.last_ack is AckResult.O


def test_b_flame_recorded_in_flame_confirmed_and_event_queue(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    world = StubWorld(outcome="OK", flame=True)
    mock = MockArduinoTransport(clock=clock, world=world)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("L")
    assert sender.wait_for_ack() is AckResult.K
    assert sender.flame_confirmed is True
    assert sender.pop_events() == [AckResult.B]
    assert sender.pop_events() == []
    sender.reset_flame()
    assert sender.flame_confirmed is False


def test_coalesced_kb_parsed_in_single_read(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    spy.rx_buffer.extend(b"KB")
    assert sender.read_response() == [AckResult.K, AckResult.B]
    assert sender.pending_acks == []
    assert sender.flame_confirmed is True
    assert sender.pop_events() == [AckResult.B]


def test_b_arriving_between_k_waits_is_not_lost(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, ack_delay_s=0.5)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    # Command 1 completes normally:
    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.K

    # Asynchronous B arrives between commands (before Command 2's K at +0.5s):
    mock.inject_inbound_bytes(b"B", delay_s=0.05)
    sender.send_command("R")
    assert sender.wait_for_ack() is AckResult.K

    assert sender.flame_confirmed is True
    assert sender.pop_events() == [AckResult.B]


def test_o_beats_k_in_same_read(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    for coalesced in (b"KO", b"OK"):
        sender.send_command("F")
        spy.rx_buffer.extend(coalesced)
        assert sender.wait_for_ack() is AckResult.O
        assert sender.pending_acks == []


def test_duplicate_k_tolerated(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(duplicate_ack=True),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.K
    assert sender.pending_acks == []


def test_garbage_bytes_ignored_and_logged(
    walled_6x6_config: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(garbage_bytes=b"\r\n\xff?Z"),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    with caplog.at_level(logging.WARNING, logger="fire_robot.bluetooth"):
        sender.send_command("F")
        assert sender.wait_for_ack() is AckResult.K
    assert "unknown inbound Bluetooth byte" in caplog.text


def test_timeout_returns_timeout_sets_uncertain_and_never_resends(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(drop_ack_for={0}),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    t_before = clock.now
    sender.send_command("F")
    outcome = sender.wait_for_ack()

    assert outcome is AckResult.TIMEOUT
    assert clock.now - t_before >= 6.0
    assert sender.uncertain is True
    assert sender.pending_acks == []
    assert sender.last_ack is AckResult.TIMEOUT
    assert mock.received_commands == ["F"]


def test_uncertain_state_blocks_flr_but_allows_s_and_x(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(drop_ack_for={0}),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.TIMEOUT
    assert sender.uncertain is True

    for blocked_move in ("F", "L", "R"):
        with pytest.raises(UncertainStateError):
            sender.send_command(blocked_move)
    assert mock.received_commands == ["F"]

    sender.send_command("S")
    assert sender.wait_for_ack() is AckResult.K
    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["F", "S", "X"]


def test_clear_uncertain_reenables_movement_commands(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(drop_ack_for={0}),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.TIMEOUT
    assert sender.uncertain is True

    sender.clear_uncertain()
    assert sender.uncertain is False
    sender.send_command("R")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["F", "R"]


def test_ack_pending_blocks_second_movement_and_w(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, ack_delay_s=1.0)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    sender.send_command("F")
    for non_emergency in ("F", "L", "R", "W"):
        with pytest.raises(AckPendingError):
            sender.send_command(non_emergency)
    assert mock.received_commands == ["F"]


def test_x_allowed_while_w_is_pending(walled_6x6_config: dict[str, Any]) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    sender.send_command("W")
    sender.send_command("X")
    assert sender.pending_acks == ["W", "X"]
    assert spy.written_chunks == [b"W", b"X"]


def test_s_allowed_while_f_is_pending(walled_6x6_config: dict[str, Any]) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    sender.send_command("S")
    assert sender.pending_acks == ["F", "S"]
    assert spy.written_chunks == [b"F", b"S"]


def test_x_then_late_k_for_w_resolves_w_and_leaves_x_pending(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    sender.send_command("W")
    sender.send_command("X")
    spy.rx_buffer.extend(b"K")
    assert sender.read_response() == [AckResult.K]

    log = sender.command_log()
    assert log[0]["cmd"] == "W" and log[0]["ack"] == "K"
    assert log[1]["cmd"] == "X" and log[1]["ack"] is None
    assert sender.pending_acks == ["X"]


def test_two_ks_resolve_both_pending_commands_in_order(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock, ack_delay_s=0.2)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    sender.send_command("W")
    clock.sleep(0.05)
    sender.send_command("X")

    assert sender.wait_for_ack() is AckResult.K
    assert sender.pending_acks == []
    assert [(e["cmd"], e["ack"]) for e in sender.command_log()] == [
        ("W", "K"),
        ("X", "K"),
    ]


def test_stray_k_with_nothing_pending_is_logged_and_ignored(
    walled_6x6_config: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    spy.rx_buffer.extend(b"K")
    with caplog.at_level(logging.WARNING, logger="fire_robot.bluetooth"):
        events = sender.read_response()
    assert events == [AckResult.K]
    assert sender.pending_acks == []
    assert "unmatched/stray 'K'" in caplog.text


def test_f_rejected_while_x_is_pending(walled_6x6_config: dict[str, Any]) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("X")
    assert sender.pending_acks == ["X"]
    with pytest.raises(AckPendingError):
        sender.send_command("F")
    assert spy.written_chunks == [b"X"]


def test_pump_interlock_blocks_w_until_permitted_and_always_allows_x(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    assert sender.pump_permitted is False

    with pytest.raises(PumpInterlockError):
        sender.send_command("W")
    assert mock.received_commands == []
    assert mock.pump_on is False

    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["X"]

    sender.set_pump_permitted(True)
    sender.send_command("W")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.pump_on is True

    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.pump_on is False


def test_mock_disconnect_after_fault(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(
        clock=clock,
        faults=MockFaults(disconnect_after=2),
    )
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.K

    sender.send_command("L")
    assert sender.wait_for_ack() is AckResult.DISCONNECTED
    assert sender.is_connected() is False
    assert sender.last_ack is AckResult.DISCONNECTED


def test_transport_failure_on_write_raises_and_marks_disconnected(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    spy.fail_on_write = True

    with pytest.raises(BluetoothConnectionError):
        sender.send_command("F")
    assert sender.is_connected() is False


def test_transport_failure_on_read_returns_disconnected_and_marks_disconnected(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.send_command("F")
    spy.fail_on_read = True

    assert sender.wait_for_ack() is AckResult.DISCONNECTED
    assert sender.is_connected() is False

    spy.fail_on_read = False
    sender.connect()
    spy.fail_on_read = True
    with pytest.raises(BluetoothConnectionError):
        sender.read_response()
    assert sender.is_connected() is False


def _install_fake_serial(
    monkeypatch: pytest.MonkeyPatch,
    *,
    open_error: Exception | None = None,
    partial_write: bool = False,
    close_error: bool = False,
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
            if open_error is not None:
                raise open_error
            self.port = port
            self.baudrate = baudrate
            self.timeout = timeout
            self.write_timeout = write_timeout
            self.is_open = True
            self.in_waiting = 1
            self.rx = bytearray(b"K")
            self.written: list[bytes] = []
            self.reset_calls = 0
            self.close_calls = 0
            instances.append(self)

        def reset_input_buffer(self) -> None:
            self.reset_calls += 1
            self.rx.clear()
            self.in_waiting = 0

        def write(self, data: bytes) -> int:
            if partial_write:
                return 0
            self.written.append(data)
            self.rx.extend(b"K")
            self.in_waiting = len(self.rx)
            return len(data)

        def read(self, size: int) -> bytes:
            out = bytes(self.rx[:size])
            del self.rx[:size]
            self.in_waiting = len(self.rx)
            return out

        def close(self) -> None:
            self.close_calls += 1
            self.is_open = False
            if close_error:
                raise OSError("close glitch")

    fake_serial_module = types.ModuleType("serial")
    fake_serial_module.Serial = FakeSerial  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "serial", fake_serial_module)
    return instances


def test_real_mode_fake_serial_args_write_flush_and_idempotent_close(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    instances = _install_fake_serial(monkeypatch, close_error=True)
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, mock=False, port="COM7"),
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()

    assert len(instances) == 1
    inst = instances[0]
    assert (inst.port, inst.baudrate, inst.timeout, inst.write_timeout) == (
        "COM7",
        9600,
        1.0,
        1.0,
    )
    assert inst.reset_calls == 1

    sender.send_command("F")
    assert inst.written == [b"F"]
    assert sender.wait_for_ack() is AckResult.K

    sender.disconnect()
    sender.disconnect()
    assert inst.close_calls == 1
    assert sender.is_connected() is False


def test_real_mode_serial_exception_on_open_names_port(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class FakeSerialException(Exception):
        pass

    _install_fake_serial(monkeypatch, open_error=FakeSerialException("Access denied"))
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, mock=False, port="COM7"),
        clock=clock,
        sleep=clock.sleep,
    )
    with pytest.raises(BluetoothConnectionError, match="COM7"):
        sender.connect()
    assert sender.is_connected() is False


def test_real_mode_partial_write_raises_connection_error(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _install_fake_serial(monkeypatch, partial_write=True)
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, mock=False, port="COM7"),
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    with pytest.raises(BluetoothConnectionError, match="Partial write.*COM7"):
        sender.send_command("F")
    assert sender.is_connected() is False


def test_no_silent_mock_fallback_when_real_open_fails(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def forbid_mock_instantiation(*_a: Any, **_kw: Any) -> Any:
        pytest.fail("MockArduinoTransport must NEVER be instantiated as a fallback")

    monkeypatch.setattr(bt_sender_mod, "MockArduinoTransport", forbid_mock_instantiation)
    _install_fake_serial(monkeypatch, open_error=OSError("Port COM42 not found"))

    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, enabled=True, mock=False, port="COM42"),
        clock=clock,
        sleep=clock.sleep,
    )
    with pytest.raises(BluetoothConnectionError, match="COM42"):
        sender.connect()
    assert sender.is_connected() is False


def test_bluetooth_disabled_in_config_raises_and_never_mocks(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def forbid_mock_instantiation(*_a: Any, **_kw: Any) -> Any:
        pytest.fail("MockArduinoTransport must NEVER be instantiated when disabled")

    monkeypatch.setattr(bt_sender_mod, "MockArduinoTransport", forbid_mock_instantiation)
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, enabled=False, mock=True),
        clock=clock,
        sleep=clock.sleep,
    )
    with pytest.raises(BluetoothConnectionError, match="disabled in config"):
        sender.connect()
    assert sender.is_connected() is False


def test_mock_mode_command_echo_goes_through_logger(
    walled_6x6_config: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, mock=True),
        clock=clock,
        sleep=clock.sleep,
    )
    with caplog.at_level(logging.INFO, logger="fire_robot.bluetooth"):
        with sender:
            sender.send_command("F")
            assert sender.wait_for_ack() is AckResult.K
    assert "[MOCK ARDUINO] echo command #0: F" in caplog.text


def test_with_context_manager_closes_transport_on_exception(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    mock = MockArduinoTransport(clock=clock)
    with pytest.raises(RuntimeError, match="caller crash"):
        with BluetoothSender(
            _bt_cfg(walled_6x6_config, mock=True),
            transport=mock,
            clock=clock,
            sleep=clock.sleep,
        ) as sender:
            sender.send_command("F")
            assert sender.wait_for_ack() is AckResult.K
            raise RuntimeError("caller crash")
    assert mock.is_open is False


def test_command_log_is_bounded_and_records_acks(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config, mock=True, log_size=3),
        clock=clock,
        sleep=clock.sleep,
    )
    with sender:
        for cmd in ("F", "L", "R", "S", "X"):
            sender.send_command(cmd)
            assert sender.wait_for_ack() is AckResult.K
        log_snapshot = sender.command_log()

    assert len(log_snapshot) == 3
    assert [entry["cmd"] for entry in log_snapshot] == ["R", "S", "X"]
    assert all(
        entry["ack"] == "K" and isinstance(entry["t"], float)
        for entry in log_snapshot
    )


def test_ack_commands_subset_sends_swx_without_pending_ack_while_f_still_blocks(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    cfg = _bt_cfg(walled_6x6_config)
    cfg["bluetooth"]["ack_commands"] = ["F", "L", "R"]

    sender = BluetoothSender(
        cfg,
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender.connect()
    sender.set_pump_permitted(True)

    assert sender.expects_ack("F") is True
    assert sender.expects_ack("S") is False
    assert sender.expects_ack("W") is False
    assert sender.expects_ack("X") is False

    # S, W, X are transmitted without entering pending_acks:
    for non_acked in ("S", "W", "X"):
        sender.send_command(non_acked)
        assert sender.pending_acks == []
        assert sender.awaiting_ack is None
    assert spy.written_chunks == [b"S", b"W", b"X"]
    assert all(e["ack"] == "NO_ACK_EXPECTED" for e in sender.command_log())

    # F is still in ack_commands -> enters pending_acks and blocks a second F!
    sender.send_command("F")
    assert sender.pending_acks == ["F"]
    with pytest.raises(AckPendingError):
        sender.send_command("F")

    spy.rx_buffer.extend(b"K")
    assert sender.wait_for_ack() is AckResult.K
    assert sender.pending_acks == []


def test_ack_commands_default_includes_all_six_commands(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    assert sender.ack_commands == frozenset({"F", "L", "R", "S", "W", "X"})
    for cmd in ("F", "L", "R", "S", "W", "X"):
        assert sender.expects_ack(cmd) is True


def test_wait_for_ack_when_disconnected_or_empty_pending_returns_cleanly(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    spy = RecordingTransport()
    sender = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    # Disconnected pre-check -> DISCONNECTED:
    assert sender.wait_for_ack(timeout=0.1) is AckResult.DISCONNECTED

    sender.connect()
    with pytest.raises(ValueError, match="timeout"):
        sender.wait_for_ack(timeout=-1.0)

    # Empty pending_acks with an explicit timeout still resolves inbound K/O:
    spy.rx_buffer.extend(b"K")
    assert sender.wait_for_ack(timeout=0.5) is AckResult.K
    spy.rx_buffer.extend(b"O")
    assert sender.wait_for_ack(timeout=0.5) is AckResult.O
