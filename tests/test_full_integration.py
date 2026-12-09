"""
End-to-end integration: Member 2 controller <-> vision <-> dashboard <-> RAG co-pilot <-> launcher.

Runs Member 2's real scenarios through main.build_controller (mock BT), feeds every produced
schema_v1 state through dashboard/live_feed.py and rag/copilot.py, checks the vision/detector.py
contract against main.py's detector wiring, and checks run_system.py argument parsing and
command building. Nothing here touches the real shared/state.json or shared/latest_frame.jpg.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "dashboard"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import main  # noqa: E402
import run_system  # noqa: E402
from live_feed import V1_ACTION_STATES, active_map_path, load_live_state  # noqa: E402
from navigation.planner import compute_decision  # noqa: E402
from rag import copilot  # noqa: E402
from shared import config_loader, dashboard_config  # noqa: E402
from shared.schemas import ACTION_STATES, validate_navigation_decision, validate_vision_state  # noqa: E402
from simulation.scenarios import get_scenario  # noqa: E402
from simulator import MallMap, MallSimulator  # noqa: E402

MEMBER2_CONFIG = ROOT / "shared" / "config.json"
BAD_ISSUE_MARKERS = ("dropped", "outside the grid", "unknown action_state", "SAFETY VIOLATION",
                     "invalid", "adapter error", "unknown zone")


@pytest.fixture(autouse=True)
def _real_config(monkeypatch):
    """Use Member 2's real shared/config.json (the vision unit tests pin a demo map fixture)."""
    monkeypatch.delenv("MALL_CONFIG_PATH", raising=False)
    monkeypatch.delenv("VISION_VIRTUAL_ROBOT", raising=False)
    monkeypatch.setenv("VISION_EXPORT_FRAME", "0")
    copilot.set_api_key("")
    yield


def run_scenario(name: str, tmp_path: Path, max_ticks: int = 60) -> list:
    """Run Member 2's controller on a scenario and return every state dict it produced."""
    states: list = []
    ctl = main.build_controller({"scenario": name, "mock_bt": True,
                                 "state_path": str(tmp_path / "state.json"),
                                 "mirror_path": str(tmp_path / "mirror.json")})
    try:
        ctl.run(max_ticks=max_ticks, stop_when=lambda st: states.append(json.loads(json.dumps(st))) and False)
    finally:
        ctl.shutdown()
    return states


def feed_dashboard(state: dict, shared_dir: Path, mall: MallMap) -> dict:
    shared_dir.mkdir(exist_ok=True)
    (shared_dir / "state.json").write_text(json.dumps(state), encoding="utf-8")
    return load_live_state(shared_dir, mall)


# ============================================================== config split
def test_member2_config_loader_is_intact_and_dashboard_view_is_compatible():
    cfg = config_loader.load_config(MEMBER2_CONFIG, use_cache=False)        # Member 2's strict validator
    assert cfg["grid"]["size"] == 6 and "default" in cfg["zones"]
    assert {"ConfigError", "load_config", "validate_config", "clear_config_cache",
            "DEFAULT_CONFIG_PATH"} <= set(dir(config_loader))

    view = dashboard_config.load_config(MEMBER2_CONFIG)                    # our lenient render view
    assert (view["rows"], view["cols"]) == (6, 6) and view["walls"] == cfg["grid"]["walls"]
    assert view["default_zone"] == "default" and view["zones"]["default"]["cells"] == "default"
    for name, zone in cfg["zones"].items():
        if name != "default":
            assert view["zones"][name]["cells"] == zone["cells"]
            assert view["zones"][name]["water_allowed"] is zone["water_allowed"]
    assert view["exits"] == {"Main Exit": cfg["zones"]["main_exit"]["cells"][0]}   # fallback when 'exits' is absent
    assert view["bluetooth"] == {"port": "COM5", "baud_rate": 9600}               # reads Member 2's 'baudrate'


def test_simulation_mode_and_copilot_on_member2_config():
    sim = MallSimulator(dashboard_config.load_config(MEMBER2_CONFIG))
    for name in sim.SCENARIOS:
        cells = sim.scenario_cells(name)
        sim.load_scenario(name)
        if name == "Food Court Fire":
            assert {sim.map.zone_of[c] for c in cells["FIRE"]} == {"food_court"}
        if name == "Electrical Room Fire - Safety Gate":
            assert sim.decision["action_state"] == "SAFETY_HOLD" and sim.decision["water_allowed"] is False
        for _ in range(80):
            assert validate_navigation_decision(sim.decision) == []
            assert validate_vision_state(sim.vision_state()) == []
            if sim.is_settled():
                break
            sim.step()
    plan = copilot.get_emergency_plan("electrical_room", "FIRE", False, [[0, 4], [0, 5]])
    assert plan["water_allowed"] is False and "SOP-02" in plan["retrieved_sources"]
    assert plan["evacuation_steps"] and plan["nearest_exits"] == ["Main Exit"]


# ============================================================== Member 2 scenarios -> dashboard + RAG
SCENARIO_EXPECTATIONS = {
    "one_fire": {"NAVIGATING", "SPRAYING", "COMPLETED"},
    "electrical_room_fire": {"SAFETY_HOLD"},
    "two_separate_fires": {"NAVIGATING", "SPRAYING", "COMPLETED"},
    "obstacle_mid_path": {"OBSTACLE_BLOCKED", "SPRAYING", "COMPLETED"},
    "unreachable_fire": {"PLANNING_ERROR"},
    "five_by_five_grid": {"NAVIGATING", "SPRAYING", "COMPLETED"},
}


@pytest.mark.parametrize("scenario", sorted(SCENARIO_EXPECTATIONS))
def test_member2_scenario_states_render_in_live_mode(scenario, tmp_path):
    states = run_scenario(scenario, tmp_path)
    assert states, "controller produced no state"
    seen = {s["action_state"] for s in states}
    assert SCENARIO_EXPECTATIONS[scenario] <= seen, seen

    sc = get_scenario(scenario)
    mall = MallMap(dashboard_config.normalize_config(sc.config))     # the map main.py actually runs on
    for st in [*states, json.loads((tmp_path / "state.json").read_text(encoding="utf-8"))]:
        out = feed_dashboard(st, tmp_path / "shared", mall)
        assert out["source"] == "state.json" and out["schema"] == "schema_v1"
        assert out["mission_state"] == st["action_state"] in V1_ACTION_STATES
        bad = [i for i in out["issues"] if any(m in i for m in BAD_ISSUE_MARKERS)]
        assert not bad, (st["action_state"], bad)

        nav = out["navigation"]
        assert validate_navigation_decision(nav) == [] and nav["action_state"] in ACTION_STATES
        assert validate_vision_state(out["vision"]) == []
        if st["robot_position"] is not None:
            rb = out["vision"]["robot"]
            assert [rb["row"], rb["col"]] == st["robot_position"] and rb["heading"] == st["robot_heading"]
        cluster_cells = {tuple(c) for cl in st["fire_clusters"] for c in cl["cells"]}
        if st["selected_fire_cluster"]:
            cluster_cells |= {tuple(c) for c in st["selected_fire_cluster"]["cells"]}
        assert {(f["row"], f["col"]) for f in out["vision"]["fire_cells"]} == cluster_cells
        tel = out["telemetry"]
        for key in ("bluetooth_connected", "pump_on", "flame_confirmed", "obstacle_detected"):
            assert tel[key] == st[key], key
        assert tel["last_ack"] == (st["last_ack"] or "-")
        if st["water_allowed"] is False:
            assert nav["water_allowed"] is False
        if st["action_state"] == "SAFETY_HOLD":
            assert nav["next_command"] != "W"

        zone = nav["selected_fire_zone"]
        if zone:
            plan = copilot.get_emergency_plan(zone, "FIRE", nav["water_allowed"], nav["fire_cluster_cells"])
            assert plan["evacuation_steps"] and plan["retrieved_sources"]
            if zone == "electrical_room":
                assert plan["water_allowed"] is False and "SOP-02" in plan["retrieved_sources"]
                assert "no water" in plan["safety_warning"].lower()


def test_demo_active_map_sidecar_matches_scenario(tmp_path, monkeypatch):
    monkeypatch.setattr(run_system, "SHARED", tmp_path)
    monkeypatch.setattr(run_system, "ACTIVE_MAP", tmp_path / "active_map.json")
    monkeypatch.setattr(run_system, "RUNTIME_FILES", (tmp_path / "state.json", tmp_path / "latest_frame.jpg",
                                                      tmp_path / "active_map.json"))
    (tmp_path / "state.json").write_text("{}", encoding="utf-8")            # stale file from an older run
    (tmp_path / "latest_frame.jpg").write_bytes(b"old")

    plan = run_system.build_plan(run_system.build_parser().parse_args(["demo", "--scenario", "five_by_five_grid"]))
    run_system.prepare_runtime_files(plan)
    assert not (tmp_path / "state.json").exists() and not (tmp_path / "latest_frame.jpg").exists()

    path = active_map_path(tmp_path)
    assert path is not None
    mall = MallMap(dashboard_config.load_config(path))
    sc = get_scenario("five_by_five_grid").config
    assert (mall.rows, mall.cols) == (5, 5) and mall.walls == sc["grid"]["walls"]

    camera = run_system.build_plan(run_system.build_parser().parse_args(["camera"]))
    run_system.prepare_runtime_files(camera)
    assert active_map_path(tmp_path) is None                               # camera/hardware use shared/config.json


# ============================================================== vision contract with main.py
def test_detector_output_matches_member2_contract():
    from vision import detector
    from vision.synthetic import make_frame
    detector.reset_detector(temporal_window=1)
    cfg = config_loader.load_config(MEMBER2_CONFIG, use_cache=False)
    food = [tuple(c) for c in cfg["zones"]["food_court"]["cells"][:2]]
    state = detector.get_vision_state(make_frame(fire_cells=food, robot=(5, 0, "N")))
    assert set(state) == {"status", "fire_cells", "robot"}
    assert state["robot"] == {"detected": True, "row": 5, "col": 0, "heading": "N"}         # ArUco path
    decision = compute_decision(state, cfg)
    assert decision["error_code"] is None, decision
    assert decision["selected_fire_zone"] == "food_court" and decision["action_state"] == "NAVIGATING"


def test_main_detector_mode_feeds_state_and_latest_frame(tmp_path, monkeypatch):
    from vision import detector
    from vision.synthetic import make_frame
    import cv2
    monkeypatch.setenv("VISION_EXPORT_FRAME", "1")
    monkeypatch.setenv("VISION_FRAME_PATH", str(tmp_path / "latest_frame.jpg"))
    monkeypatch.setenv("VISION_VIRTUAL_ROBOT", "5,0,N")                  # camera-only mode, no marker
    detector.reset_detector(temporal_window=1)
    cfg = config_loader.load_config(MEMBER2_CONFIG, use_cache=False)
    frame = make_frame(fire_cells=[tuple(c) for c in cfg["zones"]["food_court"]["cells"][:2]])

    ctl = main.build_controller({"vision_source": "detector", "mock_bt": True, "tick_interval": 0.0,
                                 "settle_time": 0.0, "state_path": str(tmp_path / "state.json"),
                                 "mirror_path": str(tmp_path / "mirror.json")}, frame_provider=lambda: frame)
    try:
        st = ctl.step()
    finally:
        ctl.shutdown()
    assert st["robot_position"] == [5, 0] and st["robot_heading"] == "N"
    assert st["selected_fire_zone"] == "food_court" and st["action_state"] == "NAVIGATING"
    img = cv2.imread(str(tmp_path / "latest_frame.jpg"))
    assert img is not None and img.ndim == 3, "detector did not export the HUD frame"
    assert not list(tmp_path.glob("*.tmp")), "temporary frame file left behind"

    out = load_live_state(tmp_path, MallMap(dashboard_config.load_config(MEMBER2_CONFIG)))
    assert out["mission_state"] == "NAVIGATING" and out["vision"]["robot"]["detected"]
    assert out["navigation"]["selected_fire_zone"] == "food_court"


def test_hardware_mode_without_virtual_robot_requires_aruco():
    from vision import detector
    from vision.synthetic import make_frame
    detector.reset_detector(temporal_window=1)
    assert detector.get_vision_state(make_frame(fire_cells=[(2, 3)]))["robot"]["detected"] is False
    assert detector.get_vision_state(make_frame(robot=(3, 1, "E")))["robot"] == \
        {"detected": True, "row": 3, "col": 1, "heading": "E"}


# ============================================================== run_system.py
def plan_for(*argv):
    return run_system.build_plan(run_system.build_parser().parse_args(list(argv)))


def test_run_system_builds_commands_main_py_accepts():
    sim = plan_for("sim")
    assert sim.controller_cmd is None and sim.live_mode is False
    assert sim.dashboard_cmd[1:5] == ["-m", "streamlit", "run", str(Path("dashboard") / "app.py")]

    demo = plan_for("demo", "--scenario", "electrical_room_fire", "--tick-interval", "0.3")
    assert demo.controller_cmd[1:] == ["main.py", "--log-level", "INFO", "--scenario", "electrical_room_fire",
                                       "--mock-bt", "--tick-interval", "0.3"]

    cam = plan_for("camera", "--camera", "1", "--virtual-robot", "5,0,n")
    assert cam.env_set == {"VISION_VIRTUAL_ROBOT": "5,0,N"}
    assert cam.controller_cmd[4:9] == ["--vision-source", "detector", "--mock-bt", "--camera-index", "1"]

    hw = plan_for("hardware", "--port", "com7", "--camera", "2")
    assert hw.env_unset == ["VISION_VIRTUAL_ROBOT"] and "--real-bt" in hw.controller_cmd
    assert hw.controller_cmd[hw.controller_cmd.index("--port") + 1] == "COM7"

    parser = main.build_arg_parser()
    for plan in (demo, cam, hw):                                            # every flag exists in main.py
        parser.parse_args(plan.controller_cmd[2:])


def test_run_system_env_and_invalid_flags(monkeypatch):
    monkeypatch.setenv("VISION_VIRTUAL_ROBOT", "1,1,N")
    assert "VISION_VIRTUAL_ROBOT" not in run_system.child_env(plan_for("hardware", "--port", "COM5"))
    assert run_system.child_env(plan_for("camera", "--virtual-robot", "5,0,N"))["VISION_VIRTUAL_ROBOT"] == "5,0,N"
    for argv in (["demo", "--scenario", "nope"], ["camera", "--virtual-robot", "9,9,N"],
                 ["camera", "--virtual-robot", "5,0"], ["camera", "--virtual-robot", "5,0,X"],
                 ["camera", "--camera", "-1"], ["hardware", "--port", "COM0"], ["demo", "--tick-interval", "-1"],
                 ["sim", "--ui-port", "0"]):
        with pytest.raises(run_system.LaunchError):
            plan_for(*argv)
    assert run_system.main(["demo", "--scenario", "nope", "--dry-run"]) == 2


def test_run_system_stops_children_cleanly():
    proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    t0 = time.time()
    run_system.stop_processes({"sleeper": proc}, grace_s=2.0)
    assert proc.poll() is not None and time.time() - t0 < 10


# ============================================================== CLI smoke
def test_cli_smoke(tmp_path):
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    env.pop("MALL_CONFIG_PATH", None)
    state = str(tmp_path / "state.json")
    r = subprocess.run([sys.executable, "main.py", "--scenario", "one_fire", "--mock-bt", "--state-path", state,  # noqa: S603
                        "--log-level", "WARNING"], cwd=ROOT, capture_output=True, text=True, timeout=120, env=env)
    assert r.returncode == 0 and "Summary: state=IDLE" in r.stdout, r.stdout + r.stderr
    r = subprocess.run([sys.executable, "main.py", "--scenario", "electrical_room_fire", "--mock-bt",  # noqa: S603
                        "--state-path", state, "--max-ticks", "5", "--log-level", "WARNING"],
                       cwd=ROOT, capture_output=True, text=True, timeout=120, env=env)
    assert r.returncode == 4 and json.loads(Path(state).read_text(encoding="utf-8"))["action_state"] == "SAFETY_HOLD"
    for argv in (["--help"], ["demo", "--dry-run"], ["camera", "--virtual-robot", "5,0,N", "--dry-run"]):
        r = subprocess.run([sys.executable, "run_system.py", *argv], cwd=ROOT, capture_output=True, text=True,  # noqa: S603
                           timeout=60, env=env)
        assert r.returncode == 0, r.stderr
