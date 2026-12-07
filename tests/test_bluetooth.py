"""Unit tests for M5 Bluetooth layer (``transport``, ``mock_arduino``, ``bt_sender``).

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
    """Minimal ``WorldHook`` test double before M6 ``SimulatedWorld`` exists."""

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

    # Setting sys.modules["serial"] = None makes lazy `importlib.import_module("serial")`
    # inside PySerialTransport.open() raise ModuleNotFoundError -> BluetoothConnectionError.
    monkeypatch.setitem(sys.modules, "serial", None)
    transport = PySerialTransport(port="COM9")
    with pytest.raises(BluetoothConnectionError, match="COM9"):
        transport.open()


def test_command_validation_writes_single_byte_and_rejects_invalid_inputs(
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

    written_before = list(spy.written_chunks)
    for bad_cmd in ("W1", "W0", "", "FF", "f", None, 5, b"F"):
        with pytest.raises(InvalidCommandError):
            sender.send_command(bad_cmd)  # type: ignore[arg-type]
    assert spy.written_chunks == written_before


def test_k_ack_o_obstacle_b_flame_and_world_hook(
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

    # WorldHook obstacle -> replies O only (no K), flame_ahead -> emits B as well.
    world = StubWorld(outcome="OBSTACLE", flame=True)
    mock_world = MockArduinoTransport(clock=clock, world=world)
    sender_w = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock_world,
        clock=clock,
        sleep=clock.sleep,
    )
    sender_w.connect()
    sender_w.send_command("F")
    assert sender_w.wait_for_ack() is AckResult.O
    assert sender_w.awaiting_ack is None
    assert sender_w.flame_confirmed is True
    assert sender_w.pop_events() == [AckResult.B]
    assert sender_w.pop_events() == []
    sender_w.reset_flame()
    assert sender_w.flame_confirmed is False


def test_coalesced_kb_async_b_o_beats_k_duplicate_k_and_garbage_bytes(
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

    # 1. Coalesced "KB" in read_response() and wait_for_ack():
    spy.rx_buffer.extend(b"KB")
    assert sender.read_response() == [AckResult.K, AckResult.B]
    assert sender.flame_confirmed is True
    assert sender.pop_events() == [AckResult.B]
    sender.reset_flame()

    # 2. Async "B" arriving BEFORE "K" does not prematurely end wait_for_ack and is not lost:
    mock = MockArduinoTransport(
        clock=clock,
        ack_delay_s=0.5,
        faults=MockFaults(
            garbage_bytes=b"\r\n\xff?",
            duplicate_ack=True,
        ),
    )
    sender_m = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=mock,
        clock=clock,
        sleep=clock.sleep,
    )
    sender_m.connect()
    # Inject an early async B at t+0.1s while K arrives at t+0.5s:
    mock.inject_inbound_bytes(b"B", delay_s=0.1)
    with caplog.at_level(logging.WARNING, logger="fire_robot.bluetooth"):
        sender_m.send_command("F")
        ack = sender_m.wait_for_ack()
    assert ack is AckResult.K
    assert sender_m.flame_confirmed is True
    assert sender_m.pop_events() == [AckResult.B]
    assert "unknown inbound Bluetooth byte" in caplog.text

    # 3. Both "O" and "K" in the same read ("KO" and "OK") -> O ALWAYS wins!
    for coalesced in (b"KO", b"OK"):
        sender.send_command("F")
        spy.rx_buffer.extend(coalesced)
        assert sender.wait_for_ack() is AckResult.O
        assert sender.awaiting_ack is None


def test_timeout_sets_uncertain_never_resends_blocks_moves_allows_s_and_x(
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
    assert clock.now - t_before >= 6.0  # F default ack_timeout_s = 6s on FakeClock
    assert sender.uncertain is True
    assert sender.awaiting_ack is None
    assert sender.last_ack is AckResult.TIMEOUT
    # Invariant S6: NO automatic retry — mock received exactly ONE command!
    assert mock.received_commands == ["F"]

    # F, L, R must raise UncertainStateError and write nothing:
    for blocked_move in ("F", "L", "R"):
        with pytest.raises(UncertainStateError):
            sender.send_command(blocked_move)
    assert mock.received_commands == ["F"]

    # S and X remain allowed while uncertain:
    sender.send_command("S")
    assert sender.wait_for_ack() is AckResult.K
    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["F", "S", "X"]

    # Explicit clear_uncertain() after fresh vision pose re-enables movement:
    sender.clear_uncertain()
    assert sender.uncertain is False
    sender.send_command("R")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["F", "S", "X", "R"]


def test_ack_pending_blocks_second_command_but_allows_emergency_s(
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
    assert sender.awaiting_ack == "F"

    for non_emergency in ("F", "L", "R", "W"):
        with pytest.raises(AckPendingError):
            sender.send_command(non_emergency)
    assert mock.received_commands == ["F"]

    # Emergency stop S IS allowed immediately even while F's ack is pending!
    sender.send_command("S")
    assert mock.received_commands == ["F", "S"]
    assert sender.wait_for_ack() is AckResult.K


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
    assert sender.pending_acks == ["W"]
    # X (pump off) MUST be allowed immediately even while W's ack is still pending:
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
    assert sender.pending_acks == ["F"]
    sender.send_command("S")
    assert sender.pending_acks == ["F", "S"]
    assert spy.written_chunks == [b"F", b"S"]


def test_x_then_late_k_for_w_leaves_x_pending_and_blocks_f(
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
    assert sender.pending_acks == ["W", "X"]

    # Late K arrives for W (the OLDEST pending entry):
    spy.rx_buffer.extend(b"K")
    assert sender.read_response() == [AckResult.K]

    log_after_one_k = sender.command_log()
    assert log_after_one_k[0]["cmd"] == "W" and log_after_one_k[0]["ack"] == "K"
    assert log_after_one_k[1]["cmd"] == "X" and log_after_one_k[1]["ack"] is None
    assert sender.pending_acks == ["X"]

    # F must STILL be rejected while X's ack is pending!
    with pytest.raises(AckPendingError):
        sender.send_command("F")


def test_two_ks_resolve_both_pending_commands_in_fifo_order(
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
    assert sender.pending_acks == ["W", "X"]

    # wait_for_ack() waits until X (the command it was called for) is resolved:
    assert sender.wait_for_ack() is AckResult.K
    assert sender.pending_acks == []
    log = sender.command_log()
    assert [(e["cmd"], e["ack"]) for e in log] == [("W", "K"), ("X", "K")]

    # Now F is permitted again!
    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.K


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
    assert sender.pending_acks == []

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


def test_sender_pump_interlock_blocks_w_until_permitted_and_allows_x(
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

    # W blocked when pump_permitted is False; nothing written:
    with pytest.raises(PumpInterlockError):
        sender.send_command("W")
    assert mock.received_commands == []
    assert mock.pump_on is False

    # X is always allowed even when pump_permitted is False:
    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.received_commands == ["X"]

    # Once permitted by controller, W succeeds and sets mock.pump_on = True:
    sender.set_pump_permitted(True)
    sender.send_command("W")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.pump_on is True

    sender.send_command("X")
    assert sender.wait_for_ack() is AckResult.K
    assert mock.pump_on is False


def test_disconnect_after_and_transport_read_write_errors(
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    # 1. Mock disconnect_after=2: cmd #0 succeeds (K), cmd #1 writes then link drops on read -> DISCONNECTED,
    #    and cmd #2 fails on write with BluetoothConnectionError.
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
    assert sender.is_connected() is True

    sender.send_command("F")
    assert sender.wait_for_ack() is AckResult.K

    sender.send_command("L")
    assert sender.wait_for_ack() is AckResult.DISCONNECTED
    assert sender.is_connected() is False
    assert sender.last_ack is AckResult.DISCONNECTED

    with pytest.raises(BluetoothConnectionError):
        sender.send_command("R")

    # 2. Direct write failure and direct read_response() failure on spy transport:
    spy = RecordingTransport()
    sender_spy = BluetoothSender(
        _bt_cfg(walled_6x6_config),
        transport=spy,
        clock=clock,
        sleep=clock.sleep,
    )
    sender_spy.connect()
    spy.fail_on_write = True
    with pytest.raises(BluetoothConnectionError):
        sender_spy.send_command("F")
    assert sender_spy.is_connected() is False

    spy.fail_on_write = False
    sender_spy.connect()
    spy.fail_on_read = True
    with pytest.raises(BluetoothConnectionError):
        sender_spy.read_response()
    assert sender_spy.is_connected() is False


def test_real_mode_with_fake_serial_module_constructor_io_and_errors(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class FakeSerialException(Exception):
        """Fake serial.SerialException."""

    created_instances: list[FakeSerial] = []
    open_should_fail: bool = False
    partial_write_mode: bool = False
    close_should_raise: bool = False

    class FakeSerial:
        def __init__(
            self,
            port: str,
            baudrate: int,
            timeout: float,
            write_timeout: float,
        ) -> None:
            if open_should_fail:
                raise FakeSerialException("Access is denied")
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
            created_instances.append(self)

        def reset_input_buffer(self) -> None:
            self.reset_calls += 1
            self.rx.clear()
            self.in_waiting = 0

        def write(self, data: bytes) -> int:
            if partial_write_mode:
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
            if close_should_raise:
                raise OSError("close glitch")

    fake_serial_module = types.ModuleType("serial")
    fake_serial_module.Serial = FakeSerial  # type: ignore[attr-defined]
    fake_serial_module.SerialException = FakeSerialException  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "serial", fake_serial_module)

    clock = FakeClock()
    cfg = _bt_cfg(walled_6x6_config, mock=False, port="COM7")
    sender = BluetoothSender(cfg, clock=clock, sleep=clock.sleep)
    sender.connect()

    assert len(created_instances) == 1
    inst = created_instances[0]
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

    # Idempotent disconnect even when close() raises internally:
    close_should_raise = True
    sender.disconnect()
    sender.disconnect()
    assert inst.close_calls == 1
    assert sender.is_connected() is False
    close_should_raise = False

    # Partial write -> BluetoothConnectionError:
    sender_pw = BluetoothSender(cfg, clock=clock, sleep=clock.sleep)
    sender_pw.connect()
    partial_write_mode = True
    with pytest.raises(BluetoothConnectionError, match="Partial write.*COM7"):
        sender_pw.send_command("F")
    assert sender_pw.is_connected() is False
    partial_write_mode = False

    # SerialException on open -> BluetoothConnectionError naming port:
    open_should_fail = True
    sender_fail = BluetoothSender(cfg, clock=clock, sleep=clock.sleep)
    with pytest.raises(BluetoothConnectionError, match="COM7"):
        sender_fail.connect()


def test_no_silent_mock_fallback_on_real_failure_or_disabled_bluetooth(
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def forbid_mock_instantiation(*_a: Any, **_kw: Any) -> Any:
        pytest.fail("MockArduinoTransport must NEVER be instantiated as a fallback")

    monkeypatch.setattr(
        bt_sender_mod,
        "MockArduinoTransport",
        forbid_mock_instantiation,
    )

    fake_serial_module = types.ModuleType("serial")

    def failing_serial(**_kw: Any) -> Any:
        raise OSError("Port COM42 not found")

    fake_serial_module.Serial = failing_serial  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "serial", fake_serial_module)

    clock = FakeClock()
    real_cfg = _bt_cfg(walled_6x6_config, enabled=True, mock=False, port="COM42")
    sender_real = BluetoothSender(real_cfg, clock=clock, sleep=clock.sleep)
    with pytest.raises(BluetoothConnectionError, match="COM42"):
        sender_real.connect()
    assert sender_real.is_connected() is False

    disabled_cfg = _bt_cfg(walled_6x6_config, enabled=False, mock=True)
    sender_disabled = BluetoothSender(disabled_cfg, clock=clock, sleep=clock.sleep)
    with pytest.raises(BluetoothConnectionError, match="disabled in config"):
        sender_disabled.connect()
    assert sender_disabled.is_connected() is False


def test_mock_logger_echo_context_manager_cleanup_and_bounded_command_log(
    walled_6x6_config: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    clock = FakeClock()
    cfg = _bt_cfg(walled_6x6_config, mock=True, log_size=3)
    mock = MockArduinoTransport(clock=clock)

    with caplog.at_level(logging.INFO, logger="fire_robot.bluetooth"):
        with pytest.raises(RuntimeError, match="simulated caller crash"):
            with BluetoothSender(
                cfg,
                transport=mock,
                clock=clock,
                sleep=clock.sleep,
            ) as sender:
                for cmd in ("F", "L", "R", "S", "X"):
                    sender.send_command(cmd)
                    assert sender.wait_for_ack() is AckResult.K
                log_snapshot = sender.command_log()
                raise RuntimeError("simulated caller crash")

    # Context manager closed transport despite RuntimeError:
    assert mock.is_open is False
    # Mock echo went through fire_robot.bluetooth logger:
    assert "[MOCK ARDUINO] echo command" in caplog.text
    # Command log bounded to maxlen=3 and carries {t, cmd, ack}:
    assert len(log_snapshot) == 3
    assert [entry["cmd"] for entry in log_snapshot] == ["R", "S", "X"]
    assert all(entry["ack"] == "K" and isinstance(entry["t"], float) for entry in log_snapshot)
