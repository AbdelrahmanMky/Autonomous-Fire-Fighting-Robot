"""Unit and closed-loop smoke tests for ``main.py`` CLI and ``build_controller`` (M7).

Zero hardware and zero real sleeps are used. Real-BT and detector error paths
are verified with monkeypatched modules and spy classes confirming zero silent
mock fallback.
"""

from __future__ import annotations

import ast
import copy
import json
import logging
from pathlib import Path
import signal
import sys
import types
from typing import Any

import pytest

from bluetooth import bt_sender as bt_sender_mod
from bluetooth.mock_arduino import MockArduinoTransport
import main as main_mod
from main import (
    CLIUsageError,
    EXIT_CLI_OR_CONFIG_ERROR,
    EXIT_COMM_ERROR,
    EXIT_OK,
    EXIT_RUNTIME_ERROR,
    EXIT_SAFETY_HOLD,
    build_arg_parser,
    build_controller,
    main,
)
from shared.models import DECISION_KEYS


class FakeClock:
    """Zero-sleep virtual monotonic clock."""

    def __init__(self) -> None:
        self.now: float = 500.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


def _write_temp_config(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    *,
    port: str = "COM9",
) -> tuple[Path, Path, Path]:
    state_path = tmp_path / "shared" / "state.json"
    mirror_path = tmp_path / "outputs" / "navigation_state.json"
    cfg = copy.deepcopy(walled_6x6_config)
    cfg["bluetooth"]["port"] = port
    cfg["output"]["state_path"] = str(state_path)
    cfg["output"]["mirror_path"] = str(mirror_path)
    cfg_path = tmp_path / "config.json"
    cfg_path.write_text(json.dumps(cfg), encoding="utf-8")
    return cfg_path, state_path, mirror_path


def test_main_has_no_top_level_simulation_imports() -> None:
    main_file = Path(main_mod.__file__).resolve()
    tree = ast.parse(main_file.read_text(encoding="utf-8"), filename=str(main_file))
    top_level_sim_imports: list[str] = []
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "simulation" or alias.name.startswith("simulation."):
                    top_level_sim_imports.append(alias.name)
        elif isinstance(node, ast.ImportFrom) and node.module:
            if node.module == "simulation" or node.module.startswith("simulation."):
                top_level_sim_imports.append(node.module)
    assert top_level_sim_imports == []


def test_arg_parser_parses_all_cli_flags() -> None:
    parser = build_arg_parser()
    ns = parser.parse_args(
        [
            "--config",
            "custom.json",
            "--scenario",
            "one_fire",
            "--vision-source",
            "mock",
            "--mock-bt",
            "--port",
            "COM8",
            "--camera-index",
            "2",
            "--max-ticks",
            "15",
            "--once",
            "--tick-interval",
            "0.25",
            "--state-path",
            "out.json",
            "--log-level",
            "DEBUG",
        ]
    )
    assert ns.config == "custom.json"
    assert ns.scenario == "one_fire"
    assert ns.mock_bt is True
    assert ns.real_bt is False
    assert ns.port == "COM8"
    assert ns.camera_index == 2
    assert ns.max_ticks == 15
    assert ns.once is True
    assert ns.tick_interval == 0.25
    assert ns.state_path == "out.json"
    assert ns.log_level == "DEBUG"

    with pytest.raises(CLIUsageError):
        parser.parse_args(["--mock-bt", "--real-bt"])


def test_list_scenarios_prints_names_and_exits_zero(
    capsys: pytest.CaptureFixture[str],
) -> None:
    code = main(["--list-scenarios"])
    assert code == EXIT_OK
    out = capsys.readouterr().out.splitlines()
    assert "one_fire" in out
    assert "five_by_five_grid" in out


def test_scenario_and_config_merge_keeps_file_bt_output_controller_and_logs_sources(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    caplog: pytest.LogCaptureFixture,
) -> None:
    cfg_path, state_path, _mirror = _write_temp_config(
        tmp_path,
        walled_6x6_config,
        port="COM19",
    )
    clock = FakeClock()
    with caplog.at_level(logging.INFO, logger="fire_robot.main"):
        ctrl = build_controller(
            [
                "--config",
                str(cfg_path),
                "--scenario",
                "five_by_five_grid",
                "--mock-bt",
            ],
            clock=clock,
            sleep=clock.sleep,
        )
    try:
        # grid/zones/priority/navigation came from 5x5 scenario; bluetooth/output came from cfg_path!
        assert ctrl.config["grid"]["size"] == 5
        assert ctrl.config["grid"]["cell_cm"] == 30
        assert ctrl.config["bluetooth"]["port"] == "COM19"
        assert ctrl.config["output"]["state_path"] == str(state_path)
        assert "Config merge:" in caplog.text
    finally:
        ctrl.shutdown()


def test_real_bt_with_mock_vision_is_refused_with_exit_code_2(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    code = main(["--config", str(cfg_path), "--scenario", "one_fire", "--real-bt"])
    assert code == EXIT_CLI_OR_CONFIG_ERROR


def test_detector_import_failure_exits_nonzero_with_no_mock_fallback(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    monkeypatch.setitem(sys.modules, "vision", None)
    monkeypatch.setitem(sys.modules, "vision.detector", None)

    def forbid_mock_vision(*_a: Any, **_kw: Any) -> Any:
        pytest.fail("MockVisionProvider must NEVER be used when vision.source='detector'")

    import simulation.mock_vision as mv_mod

    monkeypatch.setattr(mv_mod, "MockVisionProvider", forbid_mock_vision)

    code = main(
        ["--config", str(cfg_path), "--vision-source", "detector", "--mock-bt"],
    )
    assert code == EXIT_CLI_OR_CONFIG_ERROR


def test_detector_mode_works_with_fake_detector_module_and_fake_frame_provider(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path, state_path, _mp = _write_temp_config(tmp_path, walled_6x6_config)

    seen_frames: list[Any] = []
    fake_vision_pkg = types.ModuleType("vision")
    fake_detector_mod = types.ModuleType("vision.detector")

    def fake_get_vision_state(frame: Any) -> dict[str, Any]:
        seen_frames.append(frame)
        return {
            "status": "SAFE",
            "fire_cells": [],
            "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
        }

    fake_detector_mod.get_vision_state = fake_get_vision_state  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "vision", fake_vision_pkg)
    monkeypatch.setitem(sys.modules, "vision.detector", fake_detector_mod)

    clock = FakeClock()
    code = main(
        [
            "--config",
            str(cfg_path),
            "--vision-source",
            "detector",
            "--mock-bt",
            "--once",
        ],
        frame_provider=lambda: "FAKE_CAMERA_FRAME_0",
        clock=clock,
        sleep=clock.sleep,
    )
    assert code == EXIT_OK
    assert seen_frames == ["FAKE_CAMERA_FRAME_0"]
    written = json.loads(state_path.read_text(encoding="utf-8"))
    assert list(written.keys()) == list(DECISION_KEYS)


def test_real_bt_connect_failure_exits_3_and_never_instantiates_mock_arduino(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config, port="COM55")

    def forbid_mock(*_a: Any, **_kw: Any) -> Any:
        pytest.fail("MockArduinoTransport must NEVER be instantiated in --real-bt mode")

    monkeypatch.setattr(bt_sender_mod, "MockArduinoTransport", forbid_mock)

    # Provide fake vision.detector so mode validation passes, and failing serial.Serial:
    fake_vision_pkg = types.ModuleType("vision")
    fake_detector_mod = types.ModuleType("vision.detector")
    fake_detector_mod.get_vision_state = lambda _f=None: {  # type: ignore[attr-defined]
        "status": "SAFE",
        "fire_cells": [],
        "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
    }
    monkeypatch.setitem(sys.modules, "vision", fake_vision_pkg)
    monkeypatch.setitem(sys.modules, "vision.detector", fake_detector_mod)

    fake_serial_mod = types.ModuleType("serial")

    def failing_serial(**_kw: Any) -> Any:
        raise OSError("COM55 not found")

    fake_serial_mod.Serial = failing_serial  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "serial", fake_serial_mod)

    code = main(
        [
            "--config",
            str(cfg_path),
            "--vision-source",
            "detector",
            "--real-bt",
        ],
        frame_provider=lambda: "FRAME",
    )
    assert code == EXIT_COMM_ERROR


def test_once_flag_executes_exactly_one_tick(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    capsys: pytest.CaptureFixture[str],
) -> None:
    cfg_path, state_path, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    clock = FakeClock()
    code = main(
        ["--config", str(cfg_path), "--scenario", "one_fire", "--mock-bt", "--once"],
        clock=clock,
        sleep=clock.sleep,
    )
    assert code == EXIT_OK
    out = capsys.readouterr().out
    assert "Summary:" in out and "ticks=1" in out
    assert state_path.is_file()


def test_cli_exit_codes_for_completed_safety_hold_and_planning_error(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    clock = FakeClock()

    assert (
        main(
            ["--config", str(cfg_path), "--scenario", "one_fire", "--mock-bt"],
            clock=clock,
            sleep=clock.sleep,
        )
        == EXIT_OK
    )
    assert (
        main(
            [
                "--config",
                str(cfg_path),
                "--scenario",
                "electrical_room_fire",
                "--mock-bt",
                "--max-ticks",
                "3",
            ],
            clock=clock,
            sleep=clock.sleep,
        )
        == EXIT_SAFETY_HOLD
    )
    assert (
        main(
            [
                "--config",
                str(cfg_path),
                "--scenario",
                "unreachable_fire",
                "--mock-bt",
                "--max-ticks",
                "2",
            ],
            clock=clock,
            sleep=clock.sleep,
        )
        == EXIT_RUNTIME_ERROR
    )


def test_finally_shutdown_always_sends_x_s_and_disconnects_when_run_raises(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    clock = FakeClock()
    captured_mock: list[MockArduinoTransport] = []
    real_build = main_mod.build_controller

    def spy_build(*args: Any, **kwargs: Any) -> Any:
        ctrl = real_build(*args, **kwargs)
        assert isinstance(ctrl.sender.transport, MockArduinoTransport)
        captured_mock.append(ctrl.sender.transport)

        def boom_run(*_a: Any, **_kw: Any) -> dict[str, Any]:
            raise RuntimeError("boom inside run()")

        ctrl.run = boom_run  # type: ignore[method-assign]
        return ctrl

    monkeypatch.setattr(main_mod, "build_controller", spy_build)
    code = main(
        ["--config", str(cfg_path), "--scenario", "one_fire", "--mock-bt"],
        clock=clock,
        sleep=clock.sleep,
    )
    assert code == EXIT_RUNTIME_ERROR
    assert len(captured_mock) == 1
    mock = captured_mock[0]
    assert mock.is_open is False
    assert mock.received_commands[-2:] == ["X", "S"]


def test_sigterm_handler_triggers_clean_shutdown(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cfg_path, _sp, _mp = _write_temp_config(tmp_path, walled_6x6_config)
    clock = FakeClock()
    captured_handlers: dict[int, Any] = {}
    captured_mock: list[MockArduinoTransport] = []
    real_signal = signal.signal
    real_build = main_mod.build_controller

    def fake_signal(sig_num: int, handler: Any) -> Any:
        captured_handlers[sig_num] = handler
        return signal.SIG_DFL

    def spy_build(*args: Any, **kwargs: Any) -> Any:
        ctrl = real_build(*args, **kwargs)
        assert isinstance(ctrl.sender.transport, MockArduinoTransport)
        captured_mock.append(ctrl.sender.transport)

        def sigterm_mid_run(*_a: Any, **_kw: Any) -> dict[str, Any]:
            ctrl.step()
            # Invoke the registered SIGTERM handler synchronously (no real OS kill):
            captured_handlers[signal.SIGTERM](signal.SIGTERM, None)
            return {}  # pragma: no cover

        ctrl.run = sigterm_mid_run  # type: ignore[method-assign]
        return ctrl

    monkeypatch.setattr(signal, "signal", fake_signal)
    monkeypatch.setattr(main_mod, "build_controller", spy_build)

    code = main(
        ["--config", str(cfg_path), "--scenario", "one_fire", "--mock-bt"],
        clock=clock,
        sleep=clock.sleep,
    )
    assert real_signal is not None
    assert signal.SIGTERM in captured_handlers
    assert code == EXIT_OK
    assert len(captured_mock) == 1
    mock = captured_mock[0]
    assert mock.is_open is False
    assert mock.received_commands[-2:] == ["X", "S"]


# ---------------------------------------------------------------------------
# Mock closed-loop smoke tests through build_controller
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "scenario_name",
    [
        "one_fire",
        "large_cluster",
        "blocked_corridor",
        "two_separate_fires",
        "different_zone_weights",
    ],
)
def test_build_controller_closed_loop_extinguishes_fires_cleanly_to_idle(
    scenario_name: str,
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    cfg_path, state_path, mirror_path = _write_temp_config(tmp_path, walled_6x6_config)
    clock = FakeClock()
    ctrl = build_controller(
        {"config_path": str(cfg_path), "scenario": scenario_name, "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    world = ctrl.vision_provider.world  # type: ignore[attr-defined]
    mock = ctrl.sender.transport
    assert isinstance(mock, MockArduinoTransport)

    try:
        final = ctrl.run(max_ticks=80)
        assert final["action_state"] == "IDLE"
        assert world.fires == []
        assert world.violations == []
        assert world.wasted_spray == []
        # Verify in world.history that pump was ONLY on when fire was ahead (no wasted spray)
        # and that X is the last pump command:
        assert any(entry["cmd"] == "W" for entry in world.history)
        pump_cmds = [c for c in mock.received_commands if c in ("W", "X")]
        assert pump_cmds and pump_cmds[-1] == "X"
        assert state_path.is_file() and mirror_path.is_file()
    finally:
        ctrl.shutdown()


def test_build_controller_smoke_electrical_room_fire_ends_safety_hold_without_w(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    cfg_e, _, _ = _write_temp_config(tmp_path, walled_6x6_config)
    ctrl_e = build_controller(
        {"config_path": str(cfg_e), "scenario": "electrical_room_fire", "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    mock_e = ctrl_e.sender.transport
    assert isinstance(mock_e, MockArduinoTransport)
    try:
        res_e = ctrl_e.run(max_ticks=5)
        assert res_e["action_state"] == "SAFETY_HOLD"
        assert "W" not in mock_e.received_commands
    finally:
        ctrl_e.shutdown()


def test_build_controller_smoke_obstacle_mid_path_recovers_around_obstacle(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    cfg_o, _, _ = _write_temp_config(tmp_path, walled_6x6_config)
    ctrl_o = build_controller(
        {"config_path": str(cfg_o), "scenario": "obstacle_mid_path", "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    world_o = ctrl_o.vision_provider.world  # type: ignore[attr-defined]
    try:
        res_o = ctrl_o.run(max_ticks=60)
        assert res_o["action_state"] == "IDLE"
        assert world_o.fires == []
        assert world_o.violations == []
    finally:
        ctrl_o.shutdown()


def test_build_controller_smoke_missing_robot_never_moves(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    cfg_m, _, _ = _write_temp_config(tmp_path, walled_6x6_config)
    ctrl_m = build_controller(
        {"config_path": str(cfg_m), "scenario": "missing_robot", "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    mock_m = ctrl_m.sender.transport
    assert isinstance(mock_m, MockArduinoTransport)
    try:
        res_m = ctrl_m.run(max_ticks=6)
        assert res_m["action_state"] == "PLANNING_ERROR"
        assert res_m["error_code"] == "ROBOT_NOT_DETECTED"
        assert not any(c in ("F", "L", "R", "W") for c in mock_m.received_commands)
    finally:
        ctrl_m.shutdown()


def test_build_controller_smoke_unreachable_fire_ends_planning_error(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    cfg_u, _, _ = _write_temp_config(tmp_path, walled_6x6_config)
    ctrl_u = build_controller(
        {"config_path": str(cfg_u), "scenario": "unreachable_fire", "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    try:
        res_u = ctrl_u.run(max_ticks=3)
        assert res_u["action_state"] == "PLANNING_ERROR"
        assert res_u["error_code"] == "NO_REACHABLE_STANDOFF"
    finally:
        ctrl_u.shutdown()


def test_build_controller_smoke_fire_clears_mid_run_sends_x(
    tmp_path: Path,
    walled_6x6_config: dict[str, Any],
) -> None:
    clock = FakeClock()
    cfg_c, _, _ = _write_temp_config(tmp_path, walled_6x6_config)
    ctrl_c = build_controller(
        {"config_path": str(cfg_c), "scenario": "fire_clears_mid_run", "mock_bt": True},
        clock=clock,
        sleep=clock.sleep,
    )
    world_c = ctrl_c.vision_provider.world  # type: ignore[attr-defined]
    mock_c = ctrl_c.sender.transport
    assert isinstance(mock_c, MockArduinoTransport)
    try:
        ctrl_c.run(max_ticks=20, stop_when=lambda s: s["action_state"] == "SPRAYING")
        assert ctrl_c.pump_may_be_on is True
        world_c.remove_fire((2, 3))
        s_cleared = ctrl_c.step()
        assert s_cleared["action_state"] == "COMPLETED"
        assert mock_c.received_commands[-1] == "X"
    finally:
        ctrl_c.shutdown()
