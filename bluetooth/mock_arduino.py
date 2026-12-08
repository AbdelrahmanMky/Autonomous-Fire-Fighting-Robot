"""Deterministic simulated Arduino transport for automated software tests (M5).

**SOFTWARE TEST TOOL ONLY**: ``MockArduinoTransport`` is **NOT** the Member 4
Arduino firmware and **proves nothing about the physical robot, HC-05 radio,
motor calibration, ultrasonic sensor, or water pump**. It exists solely so
Member 2 and Member 3 can exercise the Bluetooth protocol, fault handling, and
closed-loop simulation without hardware.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
import logging
import time
from typing import Literal, Protocol, runtime_checkable

from bluetooth.transport import BluetoothConnectionError

logger = logging.getLogger("fire_robot.bluetooth")

_VALID_COMMAND_BYTES: frozenset[str] = frozenset({"F", "L", "R", "S", "W", "X"})


@runtime_checkable
class WorldHook(Protocol):
    """Optional virtual-arena hook implemented by ``simulation/world.py`` in M6."""

    def apply(self, cmd: str) -> Literal["OK", "OBSTACLE"]:
        """Apply ``cmd`` to the virtual robot and return ``"OK"`` or ``"OBSTACLE"``."""

    def flame_ahead(self) -> bool:
        """Return ``True`` when an active fire cell lies directly in front of the nozzle."""


@dataclass
class MockFaults:
    """Deterministic fault-injection script for ``MockArduinoTransport``.

    All step indices are 0-based counts of valid commands received by the mock:
    - ``drop_ack_for``: command indices for which no ``K``/``O`` reply is emitted.
    - ``obstacle_at_step``: command index (or set of indices) returning ``O`` instead of ``K``.
    - ``flame_at_step``: command index (or set of indices) also emitting ``B``.
    - ``disconnect_after``: after ``N`` commands have been written, every subsequent
      read or write raises ``BluetoothConnectionError`` (``0`` fails on the first write).
    - ``garbage_bytes``: raw bytes injected once ahead of the next scheduled reply.
    - ``duplicate_ack``: emit ``KK`` instead of ``K`` on normal acknowledgements.
    - ``ack_delay_s``: optional override for ``MockArduinoTransport.ack_delay_s``.
    """

    drop_ack_for: set[int] = field(default_factory=set)
    obstacle_at_step: int | set[int] | None = None
    flame_at_step: int | set[int] | None = None
    disconnect_after: int | None = None
    garbage_bytes: bytes = b""
    duplicate_ack: bool = False
    ack_delay_s: float | None = None


class MockArduinoTransport:
    """Deterministic in-memory ``Transport`` emulating the Arduino byte protocol.

    **SOFTWARE TEST TOOL ONLY**: This class is **NOT** the real firmware and
    proves nothing about physical hardware operation.
    """

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        ack_delay_s: float = 0.0,
        world: WorldHook | None = None,
        faults: MockFaults | None = None,
    ) -> None:
        """Initialize the mock transport (closed until ``open()`` is called).

        Inputs:
            clock: monotonic clock callable returning seconds (fakeable in tests).
            ack_delay_s: virtual delay before a reply becomes readable.
            world: optional ``WorldHook`` for closed-loop obstacle/flame feedback.
            faults: optional ``MockFaults`` deterministic fault script.
        Outputs:
            Configured ``MockArduinoTransport``.
        Failure behavior:
            ``ValueError`` if ``ack_delay_s < 0``.
        """
        if ack_delay_s < 0:
            raise ValueError(f"ack_delay_s must be >= 0, got {ack_delay_s}")

        self._clock = clock
        self._ack_delay_s = float(ack_delay_s)
        self._world = world
        self._faults = faults if faults is not None else MockFaults()
        self._pending_garbage: bytes = bytes(self._faults.garbage_bytes)

        self._is_open: bool = False
        self._disconnected_by_fault: bool = False
        self._scheduled_rx: list[tuple[float, bytes]] = []
        self._command_step: int = 0

        self.pump_on: bool = False
        self.received_commands: list[str] = []

    @property
    def is_open(self) -> bool:
        """Whether the mock transport is currently open and not fault-disconnected."""
        return self._is_open and not self._disconnected_by_fault

    def open(self) -> None:
        """Open the mock transport.

        Inputs: none.
        Outputs: none.
        Failure behavior: none (unless reset after a disconnect fault).
        """
        self._is_open = True
        self._disconnected_by_fault = False

    def close(self) -> None:
        """Idempotently close the mock transport.

        Inputs: none.
        Outputs: none.
        Failure behavior: never raises.
        """
        self._is_open = False

    def reset_input_buffer(self) -> None:
        """Clear any unread scheduled inbound bytes.

        Inputs: none.
        Outputs: none.
        Failure behavior:
            ``BluetoothConnectionError`` if the transport is closed.
        """
        if not self.is_open:
            raise BluetoothConnectionError("MockArduinoTransport is not open")
        self._scheduled_rx.clear()

    def inject_inbound_bytes(self, data: bytes, *, delay_s: float = 0.0) -> None:
        """Schedule raw inbound bytes (e.g. coalesced ``b'KB'`` or async ``b'B'``) for tests.

        Inputs:
            data: raw bytes to place into the mock inbound stream.
            delay_s: virtual seconds from ``clock()`` until ``data`` becomes readable.
        Outputs: none.
        Failure behavior:
            ``TypeError`` if ``data`` is not ``bytes``; ``ValueError`` if ``delay_s < 0``.
        """
        if not isinstance(data, bytes):
            raise TypeError(f"data must be bytes, got {type(data).__name__}")
        if delay_s < 0:
            raise ValueError(f"delay_s must be >= 0, got {delay_s}")
        self._scheduled_rx.append((self._clock() + delay_s, data))

    def write(self, data: bytes) -> int:
        """Process outbound laptop->Arduino bytes and schedule deterministic replies.

        Inputs:
            data: raw outbound bytes.
        Outputs:
            ``len(data)``.
        Failure behavior:
            ``TypeError`` if ``data`` is not ``bytes``;
            ``BluetoothConnectionError`` if closed or ``disconnect_after`` fault fires.
        """
        if not isinstance(data, bytes):
            raise TypeError(f"data must be bytes, got {type(data).__name__}")
        self._check_open_and_disconnect_fault()

        for byte_val in data:
            self._check_open_and_disconnect_fault()
            ch = chr(byte_val)
            if ch not in _VALID_COMMAND_BYTES:
                logger.warning(
                    "[MOCK ARDUINO] ignoring unknown outbound byte 0x%02x (%r)",
                    byte_val,
                    bytes([byte_val]),
                )
                continue

            step_idx = self._command_step
            self._command_step += 1
            self.received_commands.append(ch)
            logger.info("[MOCK ARDUINO] echo command #%d: %s", step_idx, ch)

            if ch == "W":
                self.pump_on = True
            elif ch == "X":
                self.pump_on = False

            self._schedule_reply_for_command(ch, step_idx)

        return len(data)

    def read_available(self) -> bytes:
        """Return all scheduled reply bytes whose delivery timestamp has arrived.

        Inputs: none.
        Outputs:
            Concatenated ready ``bytes`` (``b""`` when nothing is ready yet).
        Failure behavior:
            ``BluetoothConnectionError`` if closed or ``disconnect_after`` fault fires.
        """
        self._check_open_and_disconnect_fault()

        now = self._clock()
        ready_chunks: list[bytes] = []
        remaining: list[tuple[float, bytes]] = []

        for ready_at, payload in self._scheduled_rx:
            if ready_at <= now:
                ready_chunks.append(payload)
            else:
                remaining.append((ready_at, payload))

        self._scheduled_rx = remaining
        return b"".join(ready_chunks)

    def _check_open_and_disconnect_fault(self) -> None:
        if not self._is_open or self._disconnected_by_fault:
            raise BluetoothConnectionError("MockArduinoTransport link is disconnected")
        limit = self._faults.disconnect_after
        if limit is not None and self._command_step >= limit:
            self._disconnected_by_fault = True
            self._is_open = False
            raise BluetoothConnectionError(
                f"Simulated disconnect after {limit} command(s)"
            )

    def _schedule_reply_for_command(self, cmd: str, step_idx: int) -> None:
        delay = (
            float(self._faults.ack_delay_s)
            if self._faults.ack_delay_s is not None
            else self._ack_delay_s
        )
        deliver_at = self._clock() + delay

        if self._pending_garbage:
            self._scheduled_rx.append((deliver_at, self._pending_garbage))
            self._pending_garbage = b""

        outcome: Literal["OK", "OBSTACLE"] = "OK"
        flame_detected = False
        forced_obstacle = _step_matches(self._faults.obstacle_at_step, step_idx)
        if self._world is not None:
            if not forced_obstacle:
                outcome = self._world.apply(cmd)
            flame_detected = bool(self._world.flame_ahead())

        if forced_obstacle:
            outcome = "OBSTACLE"
        if _step_matches(self._faults.flame_at_step, step_idx):
            flame_detected = True

        reply = bytearray()
        if step_idx not in self._faults.drop_ack_for:
            if outcome == "OBSTACLE":
                reply.extend(b"O")
            elif self._faults.duplicate_ack:
                reply.extend(b"KK")
            else:
                reply.extend(b"K")

        if flame_detected:
            reply.extend(b"B")

        if reply:
            self._scheduled_rx.append((deliver_at, bytes(reply)))


def _step_matches(spec: int | set[int] | None, step_idx: int) -> bool:
    if spec is None:
        return False
    if isinstance(spec, int):
        return step_idx == spec
    return step_idx in spec
