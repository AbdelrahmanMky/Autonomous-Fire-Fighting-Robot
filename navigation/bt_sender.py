"""Thin Playbook-compatible re-export shim for ``bluetooth.bt_sender`` (D2).

The Team Playbook lists ``navigation/bt_sender.py`` as Member 2's Bluetooth
module path, whereas our clean architecture isolates transport/serial code under
``bluetooth/``. This shim re-exports the exact same class and exception objects.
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
