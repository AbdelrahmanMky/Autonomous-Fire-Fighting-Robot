"""Bluetooth command sender, pending-ack queue, and safety interlocks (M5).

Enforces Member 2's sender-level safety invariants:
- Protocol validation: only single-byte ``F, L, R, S, W, X`` are valid
  (``W1``/``W0``, lowercase, multi-char, ``None``, ``bytes``, ints ->
  ``InvalidCommandError``, nothing written; S9).
- Emergency / safety commands always permitted: ``S`` (emergency motor stop) and
  ``X`` (pump OFF) may **always** be sent, even while one or more acks are
  pending or while ``uncertain`` is ``True``.
- In-flight serialization via FIFO pending-ack queue: ``F, L, R, W`` raise
  ``AckPendingError`` whenever ``pending_acks`` is non-empty (S5). Each inbound
  ``K`` resolves the **oldest** pending entry in ``pending_acks``; an inbound
  ``O`` resolves/clears the pending movement entry (or oldest pending entry);
  extra unmatched ``K`` bytes with nothing pending are logged at ``WARNING`` and
  ignored (never raise).
- Two-pending-acks ``wait_for_ack()`` semantics: ``wait_for_ack()`` captures a
  reference to the ``_PendingAck`` entry of the **most recently sent command**
  (the command ``wait_for_ack()`` was called for) and polls until *that* target
  entry is resolved by FIFO inbound ``K``/``O`` processing (or times out /
  disconnects), returning the ``AckResult`` for that target command while any
  earlier pending entry (e.g. a ``W`` superseded by ``X``) is resolved first in
  order as its earlier ``K`` arrives.
- Timeout safety: ``TIMEOUT`` on a movement command (``F/L/R``) marks
  ``uncertain = True`` and **never** triggers an automatic retry; subsequent
  ``F/L/R`` raise ``UncertainStateError`` until ``clear_uncertain()`` is called
  after fresh vision confirmation, while ``S`` and ``X`` remain allowed (S6).
- Sender-level pump interlock: ``W`` requires ``pump_permitted == True``, else
  ``PumpInterlockError`` with zero bytes written (sender layer of S2 & S3).
- No silent mock fallback: when ``bluetooth.mock`` is ``False`` or
  ``bluetooth.enabled`` is ``False``, connection failures raise
  ``BluetoothConnectionError`` and never instantiate ``MockArduinoTransport`` (S8).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass
import logging
import time
from typing import Any

from bluetooth.mock_arduino import MockArduinoTransport
from bluetooth.transport import (
    BluetoothConnectionError,
    BluetoothError,
    PySerialTransport,
    Transport,
)
from shared.models import AckResult, Command

logger = logging.getLogger("fire_robot.bluetooth")

DEFAULT_COMMAND_LOG_SIZE: int = 50
DEFAULT_ACK_COMMANDS: tuple[Command, ...] = (
    Command.F,
    Command.L,
    Command.R,
    Command.S,
    Command.W,
    Command.X,
)
_MOVEMENT_COMMANDS: frozenset[Command] = frozenset({Command.F, Command.L, Command.R})
_ALWAYS_ALLOWED_WHILE_PENDING: frozenset[Command] = frozenset({Command.S, Command.X})


class InvalidCommandError(BluetoothError):
    """Raised when ``send_command`` receives anything outside ``{F, L, R, S, W, X}``."""


class PumpInterlockError(BluetoothError):
    """Raised when ``W`` is requested while ``pump_permitted`` is ``False``."""


class AckPendingError(BluetoothError):
    """Raised when ``F``, ``L``, ``R``, or ``W`` is sent while any ack is pending."""


class UncertainStateError(BluetoothError):
    """Raised when ``F``/``L``/``R`` is sent after a movement timeout before ``clear_uncertain()``."""


@dataclass
class _PendingAck:
    """Internal FIFO entry tracking one transmitted command awaiting its Arduino ack."""

    cmd: Command
    log_entry: dict[str, Any]
    resolved: AckResult | None = None


class BluetoothSender:
    """HC-05 / mock Bluetooth protocol client with FIFO pending-ack queue and interlocks."""

    def __init__(
        self,
        config: Mapping[str, Any],
        transport: Transport | None = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        """Initialize ``BluetoothSender`` from the validated shared config.

        Inputs:
            config: shared config mapping containing ``config["bluetooth"]``.
            transport: optional explicit ``Transport`` injection. When ``None``,
                ``connect()`` builds ``MockArduinoTransport`` if
                ``bluetooth.mock`` is ``True`` or ``PySerialTransport`` if
                ``bluetooth.mock`` is ``False`` (never falling back to mock).
            clock: monotonic clock callable ``() -> float`` (injected in tests).
            sleep: sleep callable ``(seconds: float) -> None`` (injected in tests).
        Outputs:
            Disconnected ``BluetoothSender`` instance.
        Failure behavior:
            ``ValueError``/``TypeError`` if ``config["bluetooth"]`` is missing
            or lacks required fields.
        """
        if not isinstance(config, Mapping) or not isinstance(
            config.get("bluetooth"), Mapping
        ):
            raise ValueError("config['bluetooth'] mapping is required")

        bt_cfg = config["bluetooth"]
        self._enabled: bool = bool(bt_cfg["enabled"])
        self._mock: bool = bool(bt_cfg["mock"])
        self._port: str = str(bt_cfg["port"])
        self._baudrate: int = int(bt_cfg["baudrate"])
        self._timeout: float = float(bt_cfg["timeout"])
        self._write_timeout: float = float(bt_cfg["write_timeout"])
        self._ack_timeouts: dict[str, float] = {
            cmd: float(val) for cmd, val in dict(bt_cfg["ack_timeout_s"]).items()
        }
        self._ack_commands: frozenset[Command] = _parse_ack_commands(
            bt_cfg.get("ack_commands")
        )

        raw_log_size = bt_cfg.get("command_log_size", DEFAULT_COMMAND_LOG_SIZE)
        if type(raw_log_size) is not int or raw_log_size <= 0:
            raise ValueError(
                f"bluetooth.command_log_size must be a positive int, got {raw_log_size!r}"
            )

        self._clock = clock
        self._sleep = sleep
        self._injected_transport = transport
        self._transport: Transport | None = transport

        self._connected: bool = False
        self._pending_acks: deque[_PendingAck] = deque()
        self._last_ack: AckResult | None = None
        self._uncertain: bool = False
        self._pump_permitted: bool = False
        self._flame_confirmed: bool = False

        self._event_queue: deque[AckResult] = deque()
        self._command_log: deque[dict[str, Any]] = deque(maxlen=raw_log_size)

    def __enter__(self) -> BluetoothSender:
        """Connect on entering a ``with`` block and return ``self``.

        Inputs: none.
        Outputs: connected ``BluetoothSender``.
        Failure behavior: ``BluetoothConnectionError`` if ``connect()`` fails.
        """
        if not self.is_connected():
            self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> bool:
        """Always disconnect on leaving a ``with`` block, even on exception.

        Inputs: standard context-manager exception triplet.
        Outputs: ``False`` so exceptions are never suppressed.
        Failure behavior: never raises during cleanup.
        """
        self.disconnect()
        return False

    @property
    def last_ack(self) -> AckResult | None:
        """Most recent ``AckResult`` resolved for a command, or ``None``."""
        return self._last_ack

    @property
    def awaiting_ack(self) -> Command | None:
        """Oldest command currently awaiting an ack, or ``None`` when queue is empty."""
        return self._pending_acks[0].cmd if self._pending_acks else None

    @property
    def pending_acks(self) -> list[Command]:
        """Ordered list (oldest -> newest) of commands whose acks are outstanding."""
        return [item.cmd for item in self._pending_acks]

    @property
    def uncertain(self) -> bool:
        """Whether a movement timeout left the robot's physical state uncertain."""
        return self._uncertain

    @property
    def pump_permitted(self) -> bool:
        """Whether the controller currently permits sending ``W``."""
        return self._pump_permitted

    @property
    def flame_confirmed(self) -> bool:
        """Whether an inbound ``B`` byte has been observed since the last ``reset_flame()``."""
        return self._flame_confirmed

    @property
    def transport(self) -> Transport | None:
        """Underlying ``Transport`` instance (``None`` when disconnected without injection)."""
        return self._transport

    @property
    def ack_commands(self) -> frozenset[str]:
        """Set of command strings configured to expect an Arduino ``K``/``O`` ack."""
        return frozenset(cmd.value for cmd in self._ack_commands)

    def expects_ack(self, cmd: str | Command) -> bool:
        """Return ``True`` iff ``cmd`` is configured in ``bluetooth.ack_commands``.

        Inputs:
            cmd: protocol command character or ``Command``.
        Outputs:
            ``True`` when ``send_command(cmd)`` queues a pending ack entry.
        Failure behavior:
            ``InvalidCommandError`` if ``cmd`` is not a valid protocol command.
        """
        parsed = _validate_command(cmd)
        return parsed in self._ack_commands

    def mark_uncertain(self) -> None:
        """Mark movement execution state uncertain (e.g. after reconnect before resync).

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        self._uncertain = True

    def set_pump_permitted(self, permitted: bool) -> None:
        """Set the sender-level ``W`` interlock flag.

        Inputs:
            permitted: strict ``bool`` set by the controller.
        Outputs: none.
        Failure behavior:
            ``TypeError`` if ``permitted`` is not a ``bool``.
        """
        if type(permitted) is not bool:
            raise TypeError(
                f"permitted must be a bool, got {type(permitted).__name__}"
            )
        self._pump_permitted = permitted

    def clear_uncertain(self) -> None:
        """Clear ``uncertain`` once the controller has verified a fresh vision pose.

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        self._uncertain = False
        logger.info("Cleared Bluetooth uncertain movement state after pose refresh")

    def reset_flame(self) -> None:
        """Reset ``flame_confirmed`` to ``False``.

        Inputs: none.
        Outputs: none.
        Failure behavior: none.
        """
        self._flame_confirmed = False

    def command_log(self) -> list[dict[str, Any]]:
        """Return a snapshot copy of the bounded ``{t, cmd, ack}`` command log.

        Inputs: none.
        Outputs: new list of shallow-copied log dicts.
        Failure behavior: none.
        """
        return [dict(entry) for entry in self._command_log]

    def pop_events(self) -> list[AckResult]:
        """Drain and return queued asynchronous ``O`` / ``B`` events in FIFO order.

        Inputs: none.
        Outputs: list of ``AckResult`` events accumulated during reads/waits.
        Failure behavior: none.
        """
        drained = list(self._event_queue)
        self._event_queue.clear()
        return drained

    def is_connected(self) -> bool:
        """Return ``True`` iff the sender is connected and the transport is open.

        Inputs: none.
        Outputs: ``bool`` reflecting live transport state.
        Failure behavior: never raises.
        """
        if not self._connected or self._transport is None:
            return False
        if not self._transport.is_open:
            self._connected = False
            return False
        return True

    def connect(self) -> None:
        """Open the configured transport and flush stale input bytes.

        Inputs: none.
        Outputs: none.
        Failure behavior:
            ``BluetoothConnectionError`` if ``bluetooth.enabled`` is ``False``
            or opening/flushing the transport fails. **Never** falls back to
            ``MockArduinoTransport`` when ``bluetooth.mock`` is ``False``.
        """
        if not self._enabled:
            raise BluetoothConnectionError("bluetooth disabled in config")

        if self._transport is None:
            if self._mock:
                self._transport = MockArduinoTransport(clock=self._clock)
            else:
                self._transport = PySerialTransport(
                    port=self._port,
                    baudrate=self._baudrate,
                    timeout=self._timeout,
                    write_timeout=self._write_timeout,
                )

        try:
            self._transport.open()
            self._transport.reset_input_buffer()
        except BluetoothConnectionError:
            self._mark_disconnected()
            raise
        except Exception as exc:
            self._mark_disconnected()
            raise BluetoothConnectionError(
                f"Failed to connect Bluetooth transport on {self._port!r}: {exc}"
            ) from exc

        self._connected = True
        self._pending_acks.clear()
        mode = (
            "MOCK"
            if isinstance(self._transport, MockArduinoTransport)
            else f"REAL ({self._port} @ {self._baudrate})"
        )
        logger.info("BluetoothSender connected [%s]", mode)

    def disconnect(self) -> None:
        """Idempotently close the transport; safe to call unconditionally in ``finally``.

        Inputs: none.
        Outputs: none.
        Failure behavior: never raises.
        """
        was_connected = self._connected
        self._mark_disconnected()
        if was_connected:
            logger.info("BluetoothSender disconnected")

    def send_command(self, cmd: str | Command) -> None:
        """Validate safety interlocks and transmit a single protocol ASCII byte.

        ``S`` (emergency stop) and ``X`` (pump off) are **always** allowed even
        while ``pending_acks`` is non-empty or ``uncertain`` is ``True``.
        ``F``, ``L``, ``R``, and ``W`` are rejected with ``AckPendingError``
        whenever any command is still awaiting its ack.

        Inputs:
            cmd: single-character protocol command in ``{F, L, R, S, W, X}``.
        Outputs: none.
        Failure behavior:
            - ``InvalidCommandError`` if ``cmd`` is not a ``str``/``Command`` in
              ``{F, L, R, S, W, X}`` (rejects ``W1``, ``W0``, ``bytes``, ``None``,
              ints, lowercase, multi-char; zero bytes written).
            - ``BluetoothConnectionError`` if disconnected or transport write fails
              (marks sender disconnected; never retries).
            - ``AckPendingError`` if ``pending_acks`` is non-empty and
              ``cmd`` is in ``{F, L, R, W}``.
            - ``UncertainStateError`` if ``uncertain`` is ``True`` and
              ``cmd`` is in ``{F, L, R}``.
            - ``PumpInterlockError`` if ``cmd == "W"`` and ``pump_permitted`` is ``False``.
        """
        parsed = _validate_command(cmd)

        if not self.is_connected() or self._transport is None:
            raise BluetoothConnectionError("BluetoothSender is not connected")

        if parsed not in _ALWAYS_ALLOWED_WHILE_PENDING and self._pending_acks:
            pending_names = [item.cmd.value for item in self._pending_acks]
            raise AckPendingError(
                f"Cannot send {parsed.value!r} while awaiting ack(s) for {pending_names}"
            )

        if self._uncertain and parsed in _MOVEMENT_COMMANDS:
            raise UncertainStateError(
                f"Cannot send movement command {parsed.value!r} while state is uncertain; "
                "call clear_uncertain() after confirming a fresh vision pose"
            )

        if parsed is Command.W and not self._pump_permitted:
            raise PumpInterlockError(
                "Pump interlock blocked 'W': sender.pump_permitted is False"
            )

        raw_byte = parsed.value.encode("ascii")
        try:
            self._transport.write(raw_byte)
        except BluetoothConnectionError:
            self._mark_disconnected()
            raise
        except Exception as exc:
            self._mark_disconnected()
            raise BluetoothConnectionError(
                f"Transport write error while sending {parsed.value!r}: {exc}"
            ) from exc

        entry: dict[str, Any] = {
            "t": float(self._clock()),
            "cmd": parsed.value,
            "ack": None if parsed in self._ack_commands else "NO_ACK_EXPECTED",
        }
        self._command_log.append(entry)
        if parsed in self._ack_commands:
            self._pending_acks.append(_PendingAck(cmd=parsed, log_entry=entry))
        logger.info(
            "Sent Bluetooth command: %s (expects_ack=%s)",
            parsed.value,
            parsed in self._ack_commands,
        )

    def read_response(self) -> list[AckResult]:
        """Read all available inbound bytes, parse ``K/O/B``, and resolve FIFO pending acks.

        - Ignores ``\\r`` and ``\\n``; logs unknown bytes at ``WARNING``.
        - Each ``K`` resolves the **oldest** entry in ``pending_acks``; if
          ``pending_acks`` is empty, the stray ``K`` is logged at ``WARNING``
          and ignored (never raises).
        - ``O`` resolves/clears the pending movement command (or oldest pending
          entry); if nothing is pending, ``O`` is also appended to ``pop_events()``.
        - ``B`` sets ``flame_confirmed = True`` and is appended to ``pop_events()``.

        Inputs: none.
        Outputs:
            List of ``AckResult`` values parsed in wire order (e.g. ``b"KB"``
            yields ``[AckResult.K, AckResult.B]``).
        Failure behavior:
            ``BluetoothConnectionError`` (and marks disconnected) if not
            connected or transport read fails.
        """
        return self._read_and_parse(in_wait_for_ack=False)

    def wait_for_ack(self, timeout: float | None = None) -> AckResult:
        """Wait for the ack of the command ``wait_for_ack`` was called for.

        **Behavior with two (or more) pending acks** (e.g. ``W`` still pending
        when emergency ``X`` is sent):
        - ``wait_for_ack()`` targets the **most recently sent** pending entry
          (``self._pending_acks[-1]``, i.e. ``X``).
        - As bytes arrive, each ``K``/``O`` resolves the **oldest** entry in
          ``self._pending_acks`` first (so a late ``K`` for ``W`` marks ``W``'s
          log entry ``"K"`` while ``X`` stays pending).
        - ``wait_for_ack()`` continues polling until ``target`` itself is
          resolved, returning ``target.resolved`` (or ``TIMEOUT`` /
          ``DISCONNECTED`` if the deadline expires or the link drops before
          ``target`` is resolved).
        - When only a single command is pending and both ``O`` and ``K`` arrive
          in the same read chunk, ``O`` takes priority over ``K``.

        Inputs:
            timeout: optional override in seconds. When ``None``, uses
                ``config["bluetooth"]["ack_timeout_s"][target.cmd]`` (or
                ``bluetooth.timeout`` when ``pending_acks`` is empty).
        Outputs:
            ``AckResult.K``, ``AckResult.O``, ``AckResult.TIMEOUT``, or
            ``AckResult.DISCONNECTED``.
        Failure behavior:
            ``ValueError`` if ``timeout < 0``. Transport errors return
            ``AckResult.DISCONNECTED`` rather than raising.
        """
        if timeout is not None and timeout < 0:
            raise ValueError(f"timeout must be >= 0, got {timeout}")

        target: _PendingAck | None = (
            self._pending_acks[-1] if self._pending_acks else None
        )

        if timeout is not None:
            effective_timeout = float(timeout)
        elif target is not None:
            effective_timeout = self._ack_timeouts.get(target.cmd.value, self._timeout)
        else:
            effective_timeout = self._timeout

        if not self.is_connected():
            self._resolve_all_pending(AckResult.DISCONNECTED)
            return AckResult.DISCONNECTED

        deadline = self._clock() + effective_timeout
        poll_step = (
            min(0.01, max(0.001, effective_timeout / 20.0))
            if effective_timeout > 0
            else 0.0
        )

        while True:
            try:
                events = self._read_and_parse(in_wait_for_ack=True)
            except BluetoothConnectionError as exc:
                logger.error("Bluetooth link lost while waiting for ack: %s", exc)
                self._resolve_all_pending(AckResult.DISCONNECTED)
                return AckResult.DISCONNECTED

            if target is not None:
                if target.resolved is not None:
                    return target.resolved
            else:
                if AckResult.O in events:
                    self._last_ack = AckResult.O
                    return AckResult.O
                if AckResult.K in events:
                    self._last_ack = AckResult.K
                    return AckResult.K

            now = self._clock()
            if now >= deadline:
                movement_timed_out = self._timeout_pending_through(target)
                if movement_timed_out:
                    self._uncertain = True
                logger.error(
                    "Ack timeout after %.3fs waiting for command %r (uncertain=%s); "
                    "no retry will be attempted",
                    effective_timeout,
                    target.cmd.value if target is not None else None,
                    self._uncertain,
                )
                self._last_ack = AckResult.TIMEOUT
                return AckResult.TIMEOUT

            self._sleep(min(poll_step, deadline - now))

    def _read_and_parse(self, *, in_wait_for_ack: bool) -> list[AckResult]:
        if not self.is_connected() or self._transport is None:
            self._mark_disconnected()
            raise BluetoothConnectionError("BluetoothSender is not connected")

        try:
            raw = self._transport.read_available()
        except BluetoothConnectionError:
            self._mark_disconnected()
            raise
        except Exception as exc:
            self._mark_disconnected()
            raise BluetoothConnectionError(
                f"Transport read error on {self._port!r}: {exc}"
            ) from exc

        events: list[AckResult] = []
        for byte_val in raw:
            if byte_val in (0x0D, 0x0A):
                continue
            if byte_val == ord("K"):
                events.append(AckResult.K)
            elif byte_val == ord("O"):
                events.append(AckResult.O)
            elif byte_val == ord("B"):
                logger.info("Received Bluetooth flame confirmation event: B")
                self._flame_confirmed = True
                events.append(AckResult.B)
                self._event_queue.append(AckResult.B)
            else:
                logger.warning(
                    "Ignoring unknown inbound Bluetooth byte 0x%02x (%r)",
                    byte_val,
                    bytes([byte_val]),
                )

        # Special coalesced rule when 1 command is pending and BOTH 'O' and 'K'
        # arrive in the same read: 'O' wins over 'K' for that command.
        if (
            len(self._pending_acks) == 1
            and AckResult.O in events
            and AckResult.K in events
        ):
            logger.warning("Both 'O' and 'K' arrived in one read; 'O' takes priority")
            self._resolve_entry(self._pending_acks.popleft(), AckResult.O)
            extra_k = events.count(AckResult.K)
            if extra_k:
                logger.warning(
                    "Ignored %d redundant 'K' byte(s) superseded by 'O'",
                    extra_k,
                )
            return events

        for event in events:
            if event is AckResult.K:
                if self._pending_acks:
                    resolved = self._pending_acks.popleft()
                    logger.info(
                        "Received Bluetooth ack 'K' for command %s",
                        resolved.cmd.value,
                    )
                    self._resolve_entry(resolved, AckResult.K)
                else:
                    logger.warning(
                        "Ignoring unmatched/stray 'K' byte with no command pending"
                    )
            elif event is AckResult.O:
                logger.warning("Received Bluetooth obstacle event: O")
                mov_entry = self._pop_oldest_movement_or_first_pending()
                if mov_entry is not None:
                    self._resolve_entry(mov_entry, AckResult.O)
                elif not in_wait_for_ack:
                    self._event_queue.append(AckResult.O)

        return events

    def _pop_oldest_movement_or_first_pending(self) -> _PendingAck | None:
        if not self._pending_acks:
            return None
        for idx, item in enumerate(self._pending_acks):
            if item.cmd in _MOVEMENT_COMMANDS:
                del self._pending_acks[idx]
                return item
        return self._pending_acks.popleft()

    def _resolve_entry(self, entry: _PendingAck, outcome: AckResult) -> None:
        entry.resolved = outcome
        entry.log_entry["ack"] = outcome.value
        self._last_ack = outcome

    def _timeout_pending_through(self, target: _PendingAck | None) -> bool:
        movement_timed_out = False
        if target is None:
            return False
        while self._pending_acks:
            item = self._pending_acks.popleft()
            if item.cmd in _MOVEMENT_COMMANDS:
                movement_timed_out = True
            self._resolve_entry(item, AckResult.TIMEOUT)
            if item is target:
                break
        return movement_timed_out

    def _resolve_all_pending(self, outcome: AckResult) -> None:
        while self._pending_acks:
            self._resolve_entry(self._pending_acks.popleft(), outcome)
        self._last_ack = outcome

    def _mark_disconnected(self) -> None:
        self._connected = False
        self._pending_acks.clear()
        if self._transport is not None:
            try:
                self._transport.close()
            except Exception as exc:  # pragma: no cover - defensive
                logger.warning("Transport close error ignored: %s", exc)
            if self._injected_transport is None:
                self._transport = None


def _validate_command(cmd: Any) -> Command:
    if isinstance(cmd, Command):
        return cmd
    if type(cmd) is not str:
        raise InvalidCommandError(
            f"Command must be a single-character str in F, L, R, S, W, X; got {cmd!r}"
        )
    try:
        return Command.parse(cmd)
    except ValueError as exc:
        raise InvalidCommandError(str(exc)) from exc


def _parse_ack_commands(raw: Any) -> frozenset[Command]:
    if raw is None:
        return frozenset(DEFAULT_ACK_COMMANDS)
    if not isinstance(raw, (list, tuple, set, frozenset)):
        raise ValueError(
            f"bluetooth.ack_commands must be a sequence of command strings, got {type(raw).__name__}"
        )
    parsed: set[Command] = set()
    for item in raw:
        if type(item) is not str and not isinstance(item, Command):
            raise ValueError(
                f"bluetooth.ack_commands entries must be valid commands, got {item!r}"
            )
        try:
            cmd = item if isinstance(item, Command) else Command.parse(item)
        except ValueError as exc:
            raise ValueError(
                f"Invalid command {item!r} in bluetooth.ack_commands"
            ) from exc
        if cmd in parsed:
            raise ValueError(
                f"Duplicate command {cmd.value!r} in bluetooth.ack_commands"
            )
        parsed.add(cmd)
    return frozenset(parsed)
