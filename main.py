"""Entry point and stack builder for Member 2 (Navigation, Priority & Bluetooth, M7).

Production isolation rule (Ground Rule 5):
- This file has **no** top-level imports from ``simulation/``.
- ``simulation/`` is imported lazily *only* inside ``_wire_mock_simulation`` (and
  ``--list-scenarios``) when explicitly running in mock mode.
- ``--real-bt`` combined with ``vision.source == "mock"`` is refused with exit
  code ``2``.
- ``--vision-source detector`` lazily imports ``vision.detector.get_vision_state``
  (and ``cv2`` when no ``frame_provider`` is injected); missing modules or real
  Bluetooth failures exit non-zero and **never** fall back to mock.
- ``controller.shutdown()`` (sending ``X``, ``S``, and ``disconnect()``) always
  runs in ``finally`` and on ``KeyboardInterrupt`` / ``SIGTERM`` (S11).

Note: Neither the physical HC-05/Arduino link nor a real OpenCV camera has been
verified on hardware.
"""

from __future__ import annotations

import argparse
from collections.abc import Callable, Mapping, Sequence
import copy
from datetime import datetime, timezone
import importlib
import logging
from pathlib import Path
import signal
import sys
import time
from typing import Any

from bluetooth.bt_sender import BluetoothConnectionError, BluetoothSender
from bluetooth.transport import Transport
from controller.state_machine import RobotController
from controller.state_writer import AtomicStateWriter
from navigation.planner import compute_decision
from shared.config_loader import ConfigError, DEFAULT_CONFIG_PATH, load_config, validate_config
from shared.models import ActionState

logger = logging.getLogger("fire_robot.main")

EXIT_OK: int = 0
EXIT_RUNTIME_ERROR: int = 1
EXIT_CLI_OR_CONFIG_ERROR: int = 2
EXIT_COMM_ERROR: int = 3
EXIT_SAFETY_HOLD: int = 4


class CLIUsageError(Exception):
    """Raised on invalid CLI combinations, config errors, or missing detector modules (exit 2)."""


def _default_utc_now() -> datetime:
    return datetime.now(timezone.utc)


class _ArgumentParser(argparse.ArgumentParser):
    """ArgumentParser raising ``CLIUsageError`` so ``main()`` controls exit code 2 cleanly."""

    def error(self, message: str) -> None:  # type: ignore[override]
        raise CLIUsageError(message)


def build_arg_parser() -> argparse.ArgumentParser:
    """Create the ``main.py`` command-line parser.

    Inputs: none.
    Outputs: configured ``argparse.ArgumentParser``.
    Failure behavior: parse errors raise ``CLIUsageError`` (mapped to exit code 2).
    """
    parser = _ArgumentParser(
        prog="main.py",
        description="Member 2 — Autonomous Fire-Fighting Robot Navigation & Bluetooth Controller",
    )
    parser.add_argument(
        "--config",
        default=str(DEFAULT_CONFIG_PATH),
        help="Path to shared config JSON (default: shared/config.json).",
    )
    parser.add_argument(
        "--scenario",
        default=None,
        help="Mock scenario name (merges scenario grid/zones/priority/navigation with --config).",
    )
    parser.add_argument(
        "--list-scenarios",
        action="store_true",
        help="Print available mock scenario names and exit 0.",
    )
    parser.add_argument(
        "--vision-source",
        choices=("mock", "detector"),
        default=None,
        help="Override config vision.source ('mock' or 'detector').",
    )

    bt_group = parser.add_mutually_exclusive_group()
    bt_group.add_argument(
        "--mock-bt",
        action="store_true",
        help="Force bluetooth.mock = true.",
    )
    bt_group.add_argument(
        "--real-bt",
        action="store_true",
        help="Force bluetooth.mock = false (refused if vision.source is 'mock').",
    )

    parser.add_argument(
        "--port",
        default=None,
        help="Override bluetooth.port (e.g. COM5).",
    )
    parser.add_argument(
        "--camera-index",
        type=int,
        default=0,
        help="Camera index for cv2.VideoCapture when vision.source is 'detector' (default: 0).",
    )
    parser.add_argument(
        "--max-ticks",
        type=int,
        default=None,
        help="Stop after at most N controller ticks.",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="Execute exactly one controller tick (step()) and exit.",
    )
    parser.add_argument(
        "--tick-interval",
        type=float,
        default=None,
        help="Override controller.tick_interval_s (default 0 in full-mock mode).",
    )
    parser.add_argument(
        "--settle-time",
        type=float,
        default=None,
        help="Override controller.settle_time_s (default 0 in full-mock mode).",
    )
    parser.add_argument(
        "--state-path",
        default=None,
        help="Override output.state_path.",
    )
    parser.add_argument(
        "--log-level",
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        default="INFO",
        help="Logging verbosity (default: INFO).",
    )
    return parser


class _OpenCVFrameProvider:
    """Lazy OpenCV ``VideoCapture`` wrapper (NOT verified on a physical camera)."""

    def __init__(self, camera_index: int) -> None:
        if type(camera_index) is not int or camera_index < 0:
            raise CLIUsageError(f"camera_index must be a non-negative int, got {camera_index!r}")
        try:
            cv2 = importlib.import_module("cv2")
        except ImportError as exc:
            raise CLIUsageError(
                f"Cannot use vision.source='detector' without a frame_provider: "
                f"OpenCV (cv2) is not installed ({exc})"
            ) from exc

        cap = cv2.VideoCapture(camera_index)
        if cap is None or not cap.isOpened():
            if cap is not None and hasattr(cap, "release"):
                cap.release()
            raise CLIUsageError(
                f"Failed to open camera index {camera_index} via cv2.VideoCapture"
            )
        self._cap = cap
        self._camera_index = camera_index

    def __call__(self) -> Any:
        ok, frame = self._cap.read()
        if not ok:
            raise RuntimeError(
                f"cv2.VideoCapture({self._camera_index}).read() failed to grab a frame"
            )
        return frame

    def close(self) -> None:
        if self._cap is not None and hasattr(self._cap, "release"):
            try:
                self._cap.release()
            except Exception as exc:
                logger.warning("Ignoring error releasing VideoCapture: %s", exc)
            self._cap = None


def build_controller(
    args_or_options: argparse.Namespace | Mapping[str, Any] | Sequence[str] | None = None,
    *,
    frame_provider: Callable[[], Any] | None = None,
    transport: Transport | None = None,
    planner: Callable[..., dict[str, Any]] = compute_decision,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    now: Callable[[], datetime] = _default_utc_now,
    state_writer: AtomicStateWriter | None = None,
    connect_sender: bool = True,
) -> RobotController:
    """Construct and connect a ``RobotController`` stack from CLI args or an options dict.

    Usable both by ``main()`` and programmatically by tests or Member 3's
    Simulation Mode without invoking the CLI.

    Inputs:
        args_or_options: ``argparse.Namespace``, CLI argv list of strings,
            mapping of option overrides (supports ``config`` dict or
            ``config_path``, ``scenario``, ``vision_source``, ``mock_bt``,
            ``real_bt``, ``port``, ``camera_index``, ``tick_interval``,
            ``settle_time``, ``state_path``, ``mirror_path``), or ``None``.
        frame_provider: optional zero-arg frame callable for ``detector`` mode.
        transport: optional explicit Bluetooth ``Transport``.
        planner: pure planner function (defaults to ``compute_decision``).
        clock: monotonic clock callable.
        sleep: sleep callable.
        now: UTC datetime callable.
        state_writer: optional explicit ``AtomicStateWriter``.
        connect_sender: when ``True`` (default), connects ``BluetoothSender``
            before returning.
    Outputs:
        Configured ``RobotController`` (with ``sender`` connected when
        ``connect_sender=True``).
    Failure behavior:
        - ``CLIUsageError`` on bad config, unknown scenario, ``--real-bt`` with
          mock vision, or missing ``vision.detector`` / ``cv2`` modules.
        - ``BluetoothConnectionError`` if ``connect_sender=True`` and opening
          Bluetooth fails (never falls back to mock).
    """
    opts = _normalize_options(args_or_options)
    merged_config, scenario_obj = _build_merged_config(opts)

    vision_source = merged_config["vision"]["source"]
    bt_mock = merged_config["bluetooth"]["mock"]

    # Hard safety check: real hardware cannot be driven by scripted mock vision!
    if not bt_mock and vision_source == "mock":
        raise CLIUsageError(
            "Refusing to run real Bluetooth (--real-bt / bluetooth.mock=false) with "
            "mock vision (vision.source='mock'): scripted vision cannot see the real robot."
        )

    on_tick: Callable[[], None] | None = None
    owned_resource_closer: Callable[[], None] | None = None
    effective_transport = transport

    if vision_source == "mock":
        vision_provider, mock_transport, on_tick = _wire_mock_simulation(
            merged_config=merged_config,
            scenario_obj=scenario_obj,
            clock=clock,
        )
        if effective_transport is None:
            effective_transport = mock_transport
    else:
        vision_provider, owned_resource_closer = _wire_detector_vision(
            camera_index=opts["camera_index"],
            frame_provider=frame_provider,
        )
        if bt_mock and effective_transport is None:
            # Camera demo without hardware: only --mock-bt + VISION_VIRTUAL_ROBOT. Never real BT.
            effective_transport, owned_resource_closer = _wire_virtual_robot(
                clock=clock,
                closer=owned_resource_closer,
            )

    sender = BluetoothSender(
        merged_config,
        transport=effective_transport,
        clock=clock,
        sleep=sleep,
    )

    if connect_sender:
        try:
            sender.connect()
        except Exception:
            if owned_resource_closer is not None:
                owned_resource_closer()
            raise

    writer = (
        state_writer
        if state_writer is not None
        else AtomicStateWriter.from_config(merged_config)
    )
    controller = RobotController(
        merged_config,
        sender,
        vision_provider,
        planner=planner,
        clock=clock,
        sleep=sleep,
        now=now,
        state_writer=writer,
        on_tick=on_tick,
    )
    if owned_resource_closer is not None:
        _attach_resource_closer_to_shutdown(controller, owned_resource_closer)
    return controller


def main(
    argv: Sequence[str] | None = None,
    *,
    frame_provider: Callable[[], Any] | None = None,
    transport: Transport | None = None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    now: Callable[[], datetime] = _default_utc_now,
) -> int:
    """Run the Member 2 CLI and return a documented process exit code.

    Exit codes:
        - ``0``: success / completed (or ``--list-scenarios``).
        - ``1``: runtime error (or terminal ``PLANNING_ERROR`` / ``OBSTACLE_BLOCKED``).
        - ``2``: CLI / config / incompatible-mode / missing-detector error.
        - ``3``: ``COMMUNICATION_ERROR`` (including initial Bluetooth connect failure).
        - ``4``: ``SAFETY_HOLD`` terminal state.

    Inputs:
        argv: optional argument list (defaults to ``sys.argv[1:]``).
        frame_provider: optional frame source for detector tests.
        transport: optional transport override for tests.
        clock: monotonic clock callable.
        sleep: sleep callable.
        now: UTC datetime callable.
    Outputs:
        Integer exit code in ``{0, 1, 2, 3, 4}``.
    Failure behavior:
        Never leaves Bluetooth open: ``controller.shutdown()`` runs in ``finally``
        and on ``KeyboardInterrupt`` / ``SIGTERM``.
    """
    parser = build_arg_parser()
    try:
        args = parser.parse_args(list(argv) if argv is not None else None)
    except SystemExit as exc:
        # --help exits 0; argparse errors raise CLIUsageError via _ArgumentParser.
        return EXIT_OK if exc.code in (0, None) else EXIT_CLI_OR_CONFIG_ERROR
    except CLIUsageError as exc:
        sys.stderr.write(f"CLI error: {exc}\n")
        return EXIT_CLI_OR_CONFIG_ERROR

    _configure_logging(args.log_level)

    if args.list_scenarios:
        scenarios_mod = importlib.import_module("simulation.scenarios")
        for name in scenarios_mod.list_scenarios():
            sys.stdout.write(f"{name}\n")
        return EXIT_OK

    if args.max_ticks is not None and args.max_ticks <= 0:
        logger.error("--max-ticks must be a positive integer, got %s", args.max_ticks)
        return EXIT_CLI_OR_CONFIG_ERROR

    try:
        controller = build_controller(
            args,
            frame_provider=frame_provider,
            transport=transport,
            clock=clock,
            sleep=sleep,
            now=now,
            connect_sender=True,
        )
    except CLIUsageError as exc:
        logger.error("%s", exc)
        return EXIT_CLI_OR_CONFIG_ERROR
    except BluetoothConnectionError as exc:
        logger.error("Bluetooth connection failed (no mock fallback): %s", exc)
        return EXIT_COMM_ERROR
    except Exception as exc:
        logger.exception("Unexpected startup failure: %s", exc)
        return EXIT_RUNTIME_ERROR

    final_state: dict[str, Any] | None = None
    interrupted = False
    previous_sigterm = signal.getsignal(signal.SIGTERM)

    def _sigterm_handler(_signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt("SIGTERM received")

    try:
        signal.signal(signal.SIGTERM, _sigterm_handler)
    except (ValueError, OSError):
        # signal.signal only works in the main thread; ignore if called in worker thread.
        previous_sigterm = None

    try:
        if args.once:
            final_state = controller.step()
        else:
            final_state = controller.run(max_ticks=args.max_ticks)
    except KeyboardInterrupt:
        logger.info("Interrupted; shutting down controller cleanly")
        interrupted = True
    except Exception as exc:
        logger.exception("Runtime error during controller execution: %s", exc)
        return EXIT_RUNTIME_ERROR
    finally:
        if previous_sigterm is not None:
            try:
                signal.signal(signal.SIGTERM, previous_sigterm)
            except (ValueError, OSError):
                pass
        controller.shutdown()

    if interrupted:
        state_name = controller.state.value
        cmds_sent = len(controller.sender.command_log())
        sys.stdout.write(
            f"Summary: state={state_name} ticks={controller.ticks} commands_sent={cmds_sent} (interrupted)\n"
        )
        return EXIT_OK

    assert final_state is not None
    state_name = str(final_state.get("action_state", controller.state.value))
    # Count operational commands sent prior to shutdown's X/S cleanup if available:
    cmds_in_state = len(final_state.get("command_log") or [])
    sys.stdout.write(
        f"Summary: state={state_name} ticks={controller.ticks} commands_sent={cmds_in_state}\n"
    )
    return _exit_code_for_state(state_name, once=bool(args.once))


def _exit_code_for_state(state_name: str, *, once: bool) -> int:
    if state_name == ActionState.COMMUNICATION_ERROR.value:
        return EXIT_COMM_ERROR
    if state_name == ActionState.SAFETY_HOLD.value:
        return EXIT_SAFETY_HOLD
    if state_name in (
        ActionState.PLANNING_ERROR.value,
        ActionState.OBSTACLE_BLOCKED.value,
    ):
        return EXIT_RUNTIME_ERROR
    if once or state_name in (
        ActionState.IDLE.value,
        ActionState.COMPLETED.value,
        ActionState.NAVIGATING.value,
        ActionState.ARRIVED.value,
        ActionState.SPRAYING.value,
    ):
        return EXIT_OK
    return EXIT_RUNTIME_ERROR


def _normalize_options(
    args_or_options: argparse.Namespace | Mapping[str, Any] | Sequence[str] | None,
) -> dict[str, Any]:
    if args_or_options is None:
        parsed = build_arg_parser().parse_args([])
        return vars(parsed)
    if isinstance(args_or_options, argparse.Namespace):
        return dict(vars(args_or_options))
    if isinstance(args_or_options, (list, tuple)):
        parsed = build_arg_parser().parse_args(list(args_or_options))
        return vars(parsed)
    if isinstance(args_or_options, Mapping):
        defaults = vars(build_arg_parser().parse_args([]))
        merged = dict(defaults)
        merged.update(dict(args_or_options))
        if "config_path" in merged and merged["config_path"] is not None:
            merged["config"] = merged["config_path"]
        return merged
    raise CLIUsageError(
        f"Unsupported args_or_options type: {type(args_or_options).__name__}"
    )


def _build_merged_config(opts: Mapping[str, Any]) -> tuple[dict[str, Any], Any]:
    raw_cfg_opt = opts.get("config", str(DEFAULT_CONFIG_PATH))
    try:
        if isinstance(raw_cfg_opt, Mapping):
            base_config = validate_config(dict(raw_cfg_opt))
            cfg_source_label = "<in-memory config>"
        else:
            base_config = load_config(Path(str(raw_cfg_opt)), use_cache=False)
            cfg_source_label = str(raw_cfg_opt)
    except ConfigError as exc:
        raise CLIUsageError(str(exc)) from exc

    merged = copy.deepcopy(base_config)
    scenario_obj: Any = None
    explicit_scenario = opts.get("scenario")

    if explicit_scenario is not None:
        scenarios_mod = importlib.import_module("simulation.scenarios")
        try:
            scenario_obj = scenarios_mod.get_scenario(str(explicit_scenario))
        except ValueError as exc:
            raise CLIUsageError(str(exc)) from exc

        for sim_section in ("grid", "zones", "priority", "navigation"):
            merged[sim_section] = copy.deepcopy(scenario_obj.config[sim_section])
        merged["vision"]["scenario"] = scenario_obj.name
        logger.info(
            "Config merge: sections [grid, zones, priority, navigation] loaded from "
            "scenario %r; sections [bluetooth, controller, output] loaded from %s",
            scenario_obj.name,
            cfg_source_label,
        )

    if opts.get("vision_source") is not None:
        merged["vision"]["source"] = str(opts["vision_source"])

    if opts.get("mock_bt") and opts.get("real_bt"):
        raise CLIUsageError("Cannot specify both --mock-bt and --real-bt")
    if opts.get("mock_bt"):
        merged["bluetooth"]["mock"] = True
    elif opts.get("real_bt"):
        merged["bluetooth"]["mock"] = False

    if opts.get("port") is not None:
        merged["bluetooth"]["port"] = str(opts["port"])

    if opts.get("state_path") is not None:
        merged["output"]["state_path"] = str(opts["state_path"])
    if opts.get("mirror_path") is not None:
        merged["output"]["mirror_path"] = str(opts["mirror_path"])

    # In full-mock mode (mock vision + mock BT), default tick_interval_s and
    # settle_time_s to 0.0 so closed-loop runs execute with zero real sleeps,
    # unless explicitly overridden by the caller/CLI.
    full_mock = (
        merged["vision"]["source"] == "mock" and merged["bluetooth"]["mock"] is True
    )
    if opts.get("tick_interval") is not None:
        merged["controller"]["tick_interval_s"] = float(opts["tick_interval"])
    elif full_mock:
        merged["controller"]["tick_interval_s"] = 0.0

    if opts.get("settle_time") is not None:
        merged["controller"]["settle_time_s"] = float(opts["settle_time"])
    elif full_mock:
        merged["controller"]["settle_time_s"] = 0.0

    try:
        validated = validate_config(merged)
    except ConfigError as exc:
        raise CLIUsageError(str(exc)) from exc

    return validated, scenario_obj


def _wire_mock_simulation(
    *,
    merged_config: dict[str, Any],
    scenario_obj: Any,
    clock: Callable[[], float],
) -> tuple[Callable[..., dict[str, Any]], Transport, Callable[[], None]]:
    """Lazily import ``simulation/`` and wire ``SimulatedWorld`` + mock providers."""
    scenarios_mod = importlib.import_module("simulation.scenarios")
    mock_vision_mod = importlib.import_module("simulation.mock_vision")
    world_mod = importlib.import_module("simulation.world")
    mock_arduino_mod = importlib.import_module("bluetooth.mock_arduino")

    if scenario_obj is None:
        scenario_name = merged_config["vision"]["scenario"]
        try:
            scenario_obj = scenarios_mod.get_scenario(scenario_name)
        except ValueError as exc:
            raise CLIUsageError(str(exc)) from exc

    world = world_mod.SimulatedWorld(
        merged_config["grid"]["walls"],
        zones=merged_config["zones"],
        fires=scenario_obj.fires,
        robot_cell=scenario_obj.robot_pose.cell,
        robot_heading=scenario_obj.robot_pose.heading,
        robot_visible=scenario_obj.robot_visible,
        hidden_obstacles=scenario_obj.hidden_obstacles,
        smoke=scenario_obj.smoke,
    )
    vision_provider = mock_vision_mod.MockVisionProvider(world)
    mock_transport = mock_arduino_mod.MockArduinoTransport(clock=clock, world=world)
    return vision_provider, mock_transport, world.tick


def _wire_detector_vision(
    *,
    camera_index: int,
    frame_provider: Callable[[], Any] | None,
) -> tuple[Callable[[], dict[str, Any]], Callable[[], None] | None]:
    """Lazily import Member 1's ``vision.detector.get_vision_state`` (no mock fallback)."""
    try:
        detector_mod = importlib.import_module("vision.detector")
    except ImportError as exc:
        raise CLIUsageError(
            f"vision.source='detector' failed to import 'vision.detector' "
            f"(no fallback to mock): {exc}"
        ) from exc

    get_vision_state = getattr(detector_mod, "get_vision_state", None)
    if not callable(get_vision_state):
        raise CLIUsageError(
            "vision.detector does not expose a callable get_vision_state(frame)"
        )

    closer: Callable[[], None] | None = None
    if frame_provider is None:
        cv_provider = _OpenCVFrameProvider(camera_index)
        active_frame_provider: Callable[[], Any] = cv_provider
        closer = cv_provider.close
    else:
        active_frame_provider = frame_provider
        if hasattr(frame_provider, "close") and callable(frame_provider.close):
            closer = frame_provider.close

    def _detector_callable() -> dict[str, Any]:
        frame = active_frame_provider()
        return dict(get_vision_state(frame))

    return _detector_callable, closer


def _wire_virtual_robot(
    *,
    clock: Callable[[], float],
    closer: Callable[[], None] | None,
) -> tuple[Transport | None, Callable[[], None] | None]:
    """Moving virtual robot for ``--vision-source detector --mock-bt`` camera demos.

    When ``VISION_VIRTUAL_ROBOT`` is set, ``vision.detector.start_virtual_robot()``
    returns a ``WorldHook`` whose pose follows every acknowledged ``F``/``L``/``R``
    and is reported back by ``get_vision_state()``. It is wired into a
    ``MockArduinoTransport``. Returns ``(None, closer)`` (unchanged behavior) when
    the variable is unset or the detector has no virtual-robot support. Never
    called for ``--real-bt``.
    """
    detector_mod = importlib.import_module("vision.detector")
    start = getattr(detector_mod, "start_virtual_robot", None)
    world = start() if callable(start) else None
    if world is None:
        return None, closer
    mock_arduino_mod = importlib.import_module("bluetooth.mock_arduino")
    logger.info("Camera demo: virtual robot follows acknowledged mock Bluetooth commands")

    def _close() -> None:
        detector_mod.stop_virtual_robot()
        if closer is not None:
            closer()

    return mock_arduino_mod.MockArduinoTransport(clock=clock, world=world), _close


def _attach_resource_closer_to_shutdown(
    controller: RobotController,
    closer: Callable[[], None],
) -> None:
    original_shutdown = controller.shutdown

    def _wrapped_shutdown() -> None:
        try:
            original_shutdown()
        finally:
            try:
                closer()
            except Exception as exc:
                logger.warning("Resource cleanup error ignored: %s", exc)

    controller.shutdown = _wrapped_shutdown  # type: ignore[method-assign]


def _configure_logging(level_name: str) -> None:
    level = getattr(logging, level_name.upper(), logging.INFO)
    logging.basicConfig(
        level=level,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )


if __name__ == "__main__":
    raise SystemExit(main())
