"""Manual real-link HC-05 Bluetooth bring-up console (Member 2, M9).

Uses ``BluetoothSender`` in **real mode only** (``bluetooth.mock = False``).
Mock mode is explicitly refused so hardware bring-up tests never silently talk
to ``MockArduinoTransport``.

**NOT VERIFIED AGAINST A REAL HC-05.** Tested only with a fake monkeypatched
``serial`` module in ``tests/test_bt_console.py``.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Sequence
import copy
from pathlib import Path
import sys
import time
from typing import Any, TextIO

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
from shared.config_loader import ConfigError, DEFAULT_CONFIG_PATH, load_config, validate_config

EXIT_OK: int = 0
EXIT_USAGE_OR_CONFIG: int = 2
EXIT_COMM_ERROR: int = 3


class _ConsoleUsageError(Exception):
    """Raised on invalid CLI arguments or config errors (exit 2)."""


class _ConsoleArgParser(argparse.ArgumentParser):
    def error(self, message: str) -> None:  # type: ignore[override]
        raise _ConsoleUsageError(message)


def build_parser() -> argparse.ArgumentParser:
    """Build the ``bt_console.py`` CLI parser.

    Inputs: none.
    Outputs: configured ``argparse.ArgumentParser``.
    Failure behavior: parse errors raise ``_ConsoleUsageError``.
    """
    parser = _ConsoleArgParser(
        prog="bt_console.py",
        description="Manual real-link HC-05 Bluetooth console (NOT verified on hardware)",
    )
    parser.add_argument(
        "--config",
        default=str(DEFAULT_CONFIG_PATH),
        help="Path to shared config JSON (default: shared/config.json).",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Override bluetooth.port (e.g. COM5).",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=None,
        help="Override bluetooth.baudrate (HC-05 data mode is 9600).",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="Override serial read/write timeout and ack wait timeout (seconds).",
    )
    parser.add_argument(
        "--allow-pump",
        action="store_true",
        help="Allow typing 'W' to energize the pump (prints a loud safety warning).",
    )
    parser.add_argument(
        "--ping",
        action="store_true",
        help="Non-interactive link check: connect, send 'S', check ack, print latency, exit.",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Explicitly refused: bt_console.py only talks to a real HC-05 link.",
    )
    return parser


def _load_real_bt_config(args: argparse.Namespace) -> dict[str, Any]:
    if args.mock:
        raise _ConsoleUsageError(
            "Refusing --mock: bt_console.py is a real-hardware bring-up tool and never runs mock mode."
        )

    try:
        cfg = copy.deepcopy(load_config(Path(args.config), use_cache=False))
    except ConfigError as exc:
        raise _ConsoleUsageError(str(exc)) from exc

    cfg["bluetooth"]["enabled"] = True
    cfg["bluetooth"]["mock"] = False

    if args.port is not None:
        cfg["bluetooth"]["port"] = str(args.port)
    if args.baud is not None:
        cfg["bluetooth"]["baudrate"] = int(args.baud)
    if args.timeout is not None:
        if args.timeout <= 0:
            raise _ConsoleUsageError("--timeout must be > 0")
        cfg["bluetooth"]["timeout"] = float(args.timeout)
        cfg["bluetooth"]["write_timeout"] = float(args.timeout)
        for cmd in list(cfg["bluetooth"]["ack_timeout_s"]):
            cfg["bluetooth"]["ack_timeout_s"][cmd] = float(args.timeout)

    try:
        return validate_config(cfg)
    except ConfigError as exc:
        raise _ConsoleUsageError(str(exc)) from exc


def _send_cleanup_stop_and_pump_off(sender: BluetoothSender, out: TextIO) -> None:
    try:
        sender.set_pump_permitted(False)
    except Exception as exc:
        out.write(f"[cleanup warning] set_pump_permitted(False) failed: {exc}\n")
    if sender.is_connected():
        for cmd in ("S", "X"):
            try:
                sender.send_command(cmd)
                if sender.expects_ack(cmd):
                    sender.wait_for_ack()
            except BluetoothError as exc:
                out.write(f"[cleanup warning] {cmd} failed: {exc}\n")
    sender.disconnect()


def _run_ping(
    sender: BluetoothSender,
    *,
    clock: Callable[[], float],
    out: TextIO,
) -> int:
    t0 = clock()
    try:
        sender.send_command("S")
        ack = sender.wait_for_ack() if sender.expects_ack("S") else AckResult.K
    except BluetoothError as exc:
        out.write(f"PING FAILED: {exc}\n")
        return EXIT_COMM_ERROR

    latency_ms = (clock() - t0) * 1000.0
    if ack is not AckResult.K:
        out.write(f"PING NO ACK: result={ack.value} latency_ms={latency_ms:.2f}\n")
        return EXIT_COMM_ERROR

    out.write(f"PING OK: ack=K latency_ms={latency_ms:.2f}\n")
    return EXIT_OK


def _run_interactive(
    sender: BluetoothSender,
    *,
    allow_pump: bool,
    inp: TextIO,
    out: TextIO,
) -> int:
    out.write(
        "Real HC-05 console ready. Commands: F L R S W X | status | log | quit\n"
    )
    if allow_pump:
        out.write(
            "WARNING: --allow-pump is ENABLED! Typing 'W' will energize the physical pump!\n"
        )

    while True:
        out.write("bt> ")
        out.flush()
        line = inp.readline()
        if line == "":
            out.write("\nEOF received; shutting down...\n")
            return EXIT_OK

        text = line.strip()
        if not text:
            continue

        lower = text.lower()
        if lower in ("quit", "exit"):
            return EXIT_OK

        if lower == "status":
            out.write(
                f"connected={sender.is_connected()} "
                f"awaiting_ack={sender.awaiting_ack.value if sender.awaiting_ack else None} "
                f"uncertain={sender.uncertain} "
                f"pump_permitted={sender.pump_permitted} "
                f"flame_confirmed={sender.flame_confirmed} "
                f"last_ack={sender.last_ack.value if sender.last_ack else None}\n"
            )
            continue

        if lower == "log":
            for entry in sender.command_log():
                out.write(f"  {entry}\n")
            continue

        if text == "W":
            if not allow_pump:
                out.write("REFUSED: 'W' requires --allow-pump flag.\n")
                continue
            out.write("WARNING: sending 'W' (PUMP ON) to real hardware!\n")
            sender.set_pump_permitted(True)

        try:
            sender.send_command(text)
            if text == "W":
                sender.set_pump_permitted(False)

            if sender.expects_ack(text):
                ack = sender.wait_for_ack()
                events = sender.pop_events()
                out.write(
                    f"result={ack.value} events={[e.value for e in events]}\n"
                )
            else:
                events = sender.pop_events()
                out.write(
                    f"sent={text} (no ack expected per config.ack_commands) "
                    f"events={[e.value for e in events]}\n"
                )
        except (
            InvalidCommandError,
            PumpInterlockError,
            AckPendingError,
            UncertainStateError,
            BluetoothConnectionError,
        ) as exc:
            if text == "W":
                sender.set_pump_permitted(False)
            out.write(f"ERROR ({type(exc).__name__}): {exc}\n")
            if isinstance(exc, BluetoothConnectionError):
                return EXIT_COMM_ERROR


def main(
    argv: Sequence[str] | None = None,
    *,
    inp: TextIO | None = None,
    out: TextIO | None = None,
    err: TextIO | None = None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> int:
    """Run ``bt_console.py`` in ``--ping`` or interactive mode.

    Inputs:
        argv: optional CLI argument list.
        inp/out/err: injectable text streams for scripted testing.
        clock/sleep: injectable monotonic clock and sleep callables.
    Outputs:
        Exit code: ``0`` ok, ``2`` usage/config error, ``3`` no ack / comm error.
    Failure behavior:
        Never falls back to mock transport; always disconnects (and sends
        ``S``/``X`` in interactive mode) in ``finally``.
    """
    in_stream = inp if inp is not None else sys.stdin
    out_stream = out if out is not None else sys.stdout
    err_stream = err if err is not None else sys.stderr

    parser = build_parser()
    try:
        args = parser.parse_args(list(argv) if argv is not None else None)
    except SystemExit as exc:
        return EXIT_OK if exc.code in (0, None) else EXIT_USAGE_OR_CONFIG
    except _ConsoleUsageError as exc:
        err_stream.write(f"Usage error: {exc}\n")
        return EXIT_USAGE_OR_CONFIG

    try:
        cfg = _load_real_bt_config(args)
    except _ConsoleUsageError as exc:
        err_stream.write(f"Config/usage error: {exc}\n")
        return EXIT_USAGE_OR_CONFIG

    sender = BluetoothSender(cfg, clock=clock, sleep=sleep)
    try:
        sender.connect()
    except BluetoothConnectionError as exc:
        err_stream.write(f"Bluetooth connect failed: {exc}\n")
        return EXIT_COMM_ERROR

    try:
        if args.ping:
            return _run_ping(sender, clock=clock, out=out_stream)
        return _run_interactive(
            sender,
            allow_pump=bool(args.allow_pump),
            inp=in_stream,
            out=out_stream,
        )
    finally:
        if args.ping:
            sender.disconnect()
        else:
            _send_cleanup_stop_and_pump_off(sender, out_stream)


if __name__ == "__main__":
    raise SystemExit(main())
