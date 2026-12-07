"""Bluetooth communication layer: ``BluetoothSender``, transports, and mock Arduino.

``pyserial`` is loaded lazily inside ``PySerialTransport.open()`` so importing
this package does not require hardware or ``pyserial`` at import time.
"""

from __future__ import annotations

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
from bluetooth.mock_arduino import MockArduinoTransport, MockFaults, WorldHook
from bluetooth.transport import PySerialTransport, Transport

__all__ = [
    "AckPendingError",
    "AckResult",
    "BluetoothConnectionError",
    "BluetoothError",
    "BluetoothSender",
    "InvalidCommandError",
    "MockArduinoTransport",
    "MockFaults",
    "PumpInterlockError",
    "PySerialTransport",
    "Transport",
    "UncertainStateError",
    "WorldHook",
]
