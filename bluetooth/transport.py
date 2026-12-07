"""Serial transport protocol and lazy ``pyserial`` HC-05 wrapper (M5).

``pyserial`` (``serial``) is imported lazily inside ``PySerialTransport.open()``
so importing ``bluetooth`` never fails on machines without ``pyserial`` installed
and tests can monkeypatch ``sys.modules["serial"]`` or ``serial.Serial`` cleanly.
"""

from __future__ import annotations

import importlib
import logging
from typing import Any, Protocol, runtime_checkable

logger = logging.getLogger("fire_robot.bluetooth")


class BluetoothError(Exception):
    """Base exception for all Bluetooth transport and sender errors."""


class BluetoothConnectionError(BluetoothError):
    """Raised when opening, reading, or writing the Bluetooth link fails."""


@runtime_checkable
class Transport(Protocol):
    """Byte-stream transport interface shared by real HC-05 and mock Arduino."""

    def open(self) -> None:
        """Open the underlying link."""

    def close(self) -> None:
        """Idempotently close the underlying link."""

    def write(self, data: bytes) -> int:
        """Write all bytes in ``data`` and return the count written."""

    def read_available(self) -> bytes:
        """Non-blockingly return all currently waiting inbound bytes."""

    @property
    def is_open(self) -> bool:
        """Whether the transport is currently open and usable."""

    def reset_input_buffer(self) -> None:
        """Discard any unread bytes currently queued in the input buffer."""


class PySerialTransport:
    """Real HC-05 serial transport (8N1) backed by ``serial.Serial``.

    Note: Not verified on physical hardware in automated tests. Any failure to
    open, read, or write raises ``BluetoothConnectionError`` and never falls
    back to mock transport.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 9600,
        timeout: float = 1.0,
        write_timeout: float = 1.0,
    ) -> None:
        """Configure a ``PySerialTransport`` without opening the port yet.

        Inputs:
            port: OS serial port name (e.g. ``"COM5"``).
            baudrate: link speed in baud (9600 for HC-05 data mode).
            timeout: read timeout in seconds passed to ``serial.Serial``.
            write_timeout: write timeout in seconds passed to ``serial.Serial``.
        Outputs:
            Closed ``PySerialTransport`` ready for ``open()``.
        Failure behavior:
            ``ValueError`` if ``port`` is empty or baudrate/timeouts are <= 0.
        """
        if not isinstance(port, str) or not port.strip():
            raise ValueError(f"port must be a non-empty string, got {port!r}")
        if type(baudrate) is not int or baudrate <= 0:
            raise ValueError(f"baudrate must be a positive int, got {baudrate!r}")
        if timeout <= 0 or write_timeout <= 0:
            raise ValueError("timeout and write_timeout must be > 0")

        self._port = port
        self._baudrate = baudrate
        self._timeout = float(timeout)
        self._write_timeout = float(write_timeout)
        self._serial: Any = None

    @property
    def port(self) -> str:
        """Configured serial port name."""
        return self._port

    @property
    def is_open(self) -> bool:
        """Whether the underlying ``serial.Serial`` handle is currently open."""
        return bool(self._serial is not None and getattr(self._serial, "is_open", True))

    def open(self) -> None:
        """Lazily import ``serial`` and open the 8N1 HC-05 port.

        Inputs: none.
        Outputs: none.
        Failure behavior:
            ``BluetoothConnectionError`` (always naming ``self.port``) if
            ``pyserial`` is unavailable or ``serial.Serial`` raises any OS /
            serial error (port missing, busy, access denied, etc.).
        """
        if self.is_open:
            return

        try:
            serial_mod = importlib.import_module("serial")
        except ImportError as exc:
            raise BluetoothConnectionError(
                f"Cannot open Bluetooth port {self._port!r}: pyserial is not installed ({exc})"
            ) from exc

        try:
            self._serial = serial_mod.Serial(
                port=self._port,
                baudrate=self._baudrate,
                timeout=self._timeout,
                write_timeout=self._write_timeout,
            )
        except Exception as exc:
            self._serial = None
            raise BluetoothConnectionError(
                f"Failed to open Bluetooth port {self._port!r}: {exc}"
            ) from exc

    def close(self) -> None:
        """Idempotently close the serial handle, swallowing and logging errors.

        Inputs: none.
        Outputs: none.
        Failure behavior:
            Never raises; any error from ``Serial.close()`` is logged at WARNING.
        """
        ser = self._serial
        self._serial = None
        if ser is None:
            return
        try:
            ser.close()
        except Exception as exc:
            logger.warning(
                "Error while closing Bluetooth serial port %r (ignored): %s",
                self._port,
                exc,
            )

    def write(self, data: bytes) -> int:
        """Write ``data`` to the open serial port.

        Inputs:
            data: raw bytes to transmit.
        Outputs:
            Number of bytes written (always ``== len(data)``).
        Failure behavior:
            ``TypeError`` if ``data`` is not ``bytes``;
            ``BluetoothConnectionError`` (and closes transport) if the port is
            closed, ``Serial.write`` raises, or fewer than ``len(data)`` bytes
            were written.
        """
        if not isinstance(data, bytes):
            raise TypeError(f"data must be bytes, got {type(data).__name__}")
        if not self.is_open or self._serial is None:
            raise BluetoothConnectionError(
                f"Cannot write to closed Bluetooth port {self._port!r}"
            )

        try:
            written = self._serial.write(data)
        except Exception as exc:
            self.close()
            raise BluetoothConnectionError(
                f"Write failed on Bluetooth port {self._port!r}: {exc}"
            ) from exc

        if written is None or int(written) < len(data):
            self.close()
            raise BluetoothConnectionError(
                f"Partial write on Bluetooth port {self._port!r}: "
                f"wrote {written!r} of {len(data)} bytes"
            )
        return int(written)

    def read_available(self) -> bytes:
        """Read all bytes currently waiting in ``in_waiting`` without blocking.

        Inputs: none.
        Outputs:
            Waiting bytes (``b""`` when ``in_waiting == 0``).
        Failure behavior:
            ``BluetoothConnectionError`` (and closes transport) if the port is
            closed or reading ``in_waiting`` / ``read`` fails.
        """
        if not self.is_open or self._serial is None:
            raise BluetoothConnectionError(
                f"Cannot read from closed Bluetooth port {self._port!r}"
            )

        try:
            waiting = int(getattr(self._serial, "in_waiting", 0))
            if waiting <= 0:
                return b""
            chunk = self._serial.read(waiting)
        except Exception as exc:
            self.close()
            raise BluetoothConnectionError(
                f"Read failed on Bluetooth port {self._port!r}: {exc}"
            ) from exc

        if not isinstance(chunk, (bytes, bytearray)):
            self.close()
            raise BluetoothConnectionError(
                f"Unexpected non-bytes read result on port {self._port!r}: {type(chunk).__name__}"
            )
        return bytes(chunk)

    def reset_input_buffer(self) -> None:
        """Flush stale bytes in the serial input buffer.

        Inputs: none.
        Outputs: none.
        Failure behavior:
            ``BluetoothConnectionError`` (and closes transport) if closed or if
            ``Serial.reset_input_buffer()`` fails.
        """
        if not self.is_open or self._serial is None:
            raise BluetoothConnectionError(
                f"Cannot reset input buffer on closed Bluetooth port {self._port!r}"
            )
        try:
            self._serial.reset_input_buffer()
        except Exception as exc:
            self.close()
            raise BluetoothConnectionError(
                f"Failed to reset input buffer on Bluetooth port {self._port!r}: {exc}"
            ) from exc
