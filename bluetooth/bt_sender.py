"""Bluetooth command sender, ack state machine, and safety interlocks (M5).

Enforces Member 2's sender-level safety invariants:
- Protocol validation: only single-byte ``F, L, R, S, W, X`` are valid
  (``W1``/``W0``, lowercase, multi-char, ``None``, ``bytes``, ints ->
  ``InvalidCommandError``, nothing written; S9).
- In-flight serialization: only one un-acked command at a time, except ``S``
  which may always be sent immediately (``AckPendingError``; S5).
- Timeout safety: ``TIMEOUT`` on ``F/L/R`` marks ``uncertain = True`` and
  **never** triggers an automatic retry; subsequent ``F/L/R`` raise
  ``UncertainStateError`` until ``clear_uncertain()`` is called after fresh
  vision confirmation, while ``S`` and ``X`` remain allowed (S6).
- Sender-level pump interlock: ``W`` requires ``pump_permitted == True``, else
  ``PumpInterlockError`` with zero bytes written; ``X`` is always allowed
  (sender layer of S2 & S3).
- No silent mock fallback: when ``bluetooth.mock`` is ``False`` or
  ``bluetooth.enabled`` is ``False``, connection failures raise
  ``BluetoothConnectionError`` and never instantiate ``MockArduinoTransport`` (S8).
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Mapping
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
_MOVEMENT_COMMANDS: frozenset[Command] = frozenset({Command.F, Command.L, Command.R})


class InvalidCommandError(BluetoothError):
    """Raised when ``send_command`` receives anything outside ``{F, L, R, S, W, X}``."""


class PumpInterlockError(BluetoothError):
    """Raised when ``W`` is requested while ``pump_permitted`` is ``False``."""


class AckPendingError(BluetoothError):
    """Raised when a non-``S`` command is sent before the previous command is acked."""


class UncertainStateError(BluetoothError):
    """Raised when ``F``/``L``/``R`` is sent after a movement timeout before ``clear_uncertain()``."""


class BluetoothSender:
    """HC-05 / mock Bluetooth protocol client with bounded command logging and interlocks."""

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
        self._awaiting_ack: Command | None = None
        self._last_ack: AckResult | None = None
        self._uncertain: bool = False
        self._pump_permitted: bool = False
        self._flame_confirmed: bool = False

        self._event_queue: deque[AckResult] = deque()
        self._command_log: deque[dict[str, Any]] = deque(maxlen=raw_log_size)
        self._pending_log_entry: dict[str, Any] | None = None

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
        """Most recent ``AckResult`` recorded by ``wait_for_ack``, or ``None``."""
        return self._last_ack

    @property
    def awaiting_ack(self) -> Command | None:
        """Command currently awaiting an ack, or ``None``."""
        return self._awaiting_ack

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
        self._awaiting_ack = None
        self._pending_log_entry = None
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

        Inputs:
            cmd: single-character protocol command in ``{F, L, R, S, W, X}``.
        Outputs: none.
        Failure behavior:
            - ``InvalidCommandError`` if ``cmd`` is not a ``str``/``Command`` in
              ``{F, L, R, S, W, X}`` (rejects ``W1``, ``W0``, ``bytes``, ``None``,
              ints, lowercase, multi-char; zero bytes written).
            - ``BluetoothConnectionError`` if disconnected or transport write fails
              (marks sender disconnected; never retries).
            - ``AckPendingError`` if an ack is pending and ``cmd != "S"``.
            - ``UncertainStateError`` if ``uncertain`` is ``True`` and
              ``cmd`` is in ``{F, L, R}``.
            - ``PumpInterlockError`` if ``cmd == "W"`` and ``pump_permitted`` is ``False``.
        """
        parsed = _validate_command(cmd)

        if not self.is_connected() or self._transport is None:
            raise BluetoothConnectionError("BluetoothSender is not connected")

        if parsed is not Command.S and self._awaiting_ack is not None:
            raise AckPendingError(
                f"Cannot send {parsed.value!r} while awaiting ack for {self._awaiting_ack.value!r}"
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
            "ack": None,
        }
        self._command_log.append(entry)
        self._pending_log_entry = entry
        self._awaiting_ack = parsed
        logger.info("Sent Bluetooth command: %s", parsed.value)

    def read_response(self) -> list[AckResult]:
        """Read all available inbound bytes and parse ``K``, ``O``, and ``B`` events.

        Ignores ``\\r`` and ``\\n``, logs any other unknown byte at ``WARNING``,
        records ``B`` in ``flame_confirmed`` + the internal event queue, and
        queues ``O`` when called outside ``wait_for_ack``.

        Inputs: none.
        Outputs:
            List of ``AckResult`` values parsed in wire order (e.g. ``b"KB"``
            yields ``[AckResult.K, AckResult.B]``).
        Failure behavior:
            ``BluetoothConnectionError`` (and marks disconnected) if not
            connected or transport read fails.
        """
        return self._read_and_parse(queue_obstacles=True)

    def wait_for_ack(self, timeout: float | None = None) -> AckResult:
        """Poll for ``K`` or ``O`` using the injected ``clock`` and ``sleep``.

        - ``O`` takes priority over ``K`` if both arrive in the same read; after
          ``O`` the pending ack is cleared and no ``K`` is expected.
        - ``B`` alone does not finish the wait (it sets ``flame_confirmed`` and
          is stored in the event queue for ``pop_events()``).
        - On ``TIMEOUT``: sets ``uncertain = True`` if the pending command was
          ``F``, ``L``, or ``R``, clears ``awaiting_ack``, logs the timeout, and
          **never** resends any command.
        - On transport failure: marks disconnected and returns ``AckResult.DISCONNECTED``.

        Inputs:
            timeout: optional override in seconds. When ``None``, uses
                ``config["bluetooth"]["ack_timeout_s"][cmd]`` (or ``bluetooth.timeout``).
        Outputs:
            ``AckResult.K``, ``AckResult.O``, ``AckResult.TIMEOUT``, or
            ``AckResult.DISCONNECTED``.
        Failure behavior:
            ``ValueError`` if an explicit negative ``timeout`` is passed.
            Transport failures return ``AckResult.DISCONNECTED`` rather than raising.
        """
        if timeout is not None and timeout < 0:
            raise ValueError(f"timeout must be >= 0, got {timeout}")

        pending_cmd = self._awaiting_ack
        if timeout is not None:
            effective_timeout = float(timeout)
        elif pending_cmd is not None:
            effective_timeout = self._ack_timeouts.get(pending_cmd.value, self._timeout)
        else:
            effective_timeout = self._timeout

        if not self.is_connected():
            self._finalize_ack(AckResult.DISCONNECTED)
            return AckResult.DISCONNECTED

        deadline = self._clock() + effective_timeout
        poll_step = (
            min(0.01, max(0.001, effective_timeout / 20.0))
            if effective_timeout > 0
            else 0.0
        )

        while True:
            try:
                events = self._read_and_parse(queue_obstacles=False)
            except BluetoothConnectionError as exc:
                logger.error("Bluetooth link lost while waiting for ack: %s", exc)
                self._finalize_ack(AckResult.DISCONNECTED)
                return AckResult.DISCONNECTED

            if AckResult.O in events:
                if events.count(AckResult.K) > 0:
                    logger.warning(
                        "Both 'O' and 'K' arrived in one read; 'O' takes priority"
                    )
                self._finalize_ack(AckResult.O)
                return AckResult.O

            if AckResult.K in events:
                if events.count(AckResult.K) > 1:
                    logger.warning("Duplicate 'K' byte tolerated in single read")
                self._finalize_ack(AckResult.K)
                return AckResult.K

            now = self._clock()
            if now >= deadline:
                if pending_cmd in _MOVEMENT_COMMANDS:
                    self._uncertain = True
                logger.error(
                    "Ack timeout after %.3fs waiting for command %r (uncertain=%s); "
                    "no retry will be attempted",
                    effective_timeout,
                    pending_cmd.value if pending_cmd is not None else None,
                    self._uncertain,
                )
                self._finalize_ack(AckResult.TIMEOUT)
                return AckResult.TIMEOUT

            self._sleep(min(poll_step, deadline - now))

    def _read_and_parse(self, *, queue_obstacles: bool) -> list[AckResult]:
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
                if self._awaiting_ack is None and queue_obstacles:
                    logger.warning("Received unsolicited/duplicate 'K' with no ack pending")
                else:
                    logger.info("Received Bluetooth event: K")
                events.append(AckResult.K)
            elif byte_val == ord("O"):
                logger.warning("Received Bluetooth obstacle event: O")
                events.append(AckResult.O)
                if queue_obstacles:
                    self._event_queue.append(AckResult.O)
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
        return events

    def _finalize_ack(self, outcome: AckResult) -> None:
        self._awaiting_ack = None
        self._last_ack = outcome
        if self._pending_log_entry is not None:
            self._pending_log_entry["ack"] = outcome.value
            self._pending_log_entry = None

    def _mark_disconnected(self) -> None:
        self._connected = False
        self._awaiting_ack = None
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
