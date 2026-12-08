"""
Camera demo without hardware: live webcam fire + a virtual robot that drives on the map.

a) --vision-source detector --mock-bt + VISION_VIRTUAL_ROBOT: the virtual robot moves one step per
   acknowledged F/L/R with zero POSE_MISMATCH, sprays (W) at the standoff, stops (X) and returns to
   IDLE when the fire leaves the camera, and holds (SAFETY_HOLD, never W) in the electrical room.
b) --real-bt, or no VISION_VIRTUAL_ROBOT: no virtual tracking; ArUco pose and the controller's real
   POSE_MISMATCH detection are unchanged.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import main  # noqa: E402
import run_system  # noqa: E402
from bluetooth.mock_arduino import MockArduinoTransport  # noqa: E402
from vision import detector  # noqa: E402
from vision.synthetic import make_frame  # noqa: E402
from vision.virtual_robot import VirtualRobot  # noqa: E402

FOOD_COURT_FIRE = [(2, 3), (2, 4)]          # Member 2's shared/config.json food_court cells
ELECTRICAL_FIRE = [(0, 4), (0, 5)]          # electrical_room: water_allowed = false
STEP = {"N": (-1, 0), "E": (0, 1), "S": (1, 0), "W": (0, -1)}


@pytest.fixture(autouse=True)
def _camera_env(monkeypatch, tmp_path):
    monkeypatch.delenv("MALL_CONFIG_PATH", raising=False)          # real shared/config.json
    monkeypatch.setenv("VISION_EXPORT_FRAME", "0")
    monkeypatch.setenv("VISION_VIRTUAL_ROBOT", "5,0,N")
    detector.reset_detector(temporal_window=2)
    yield
    detector.reset_detector()


def build(tmp_path, frames, **opts):
    options = {"vision_source": "detector", "mock_bt": True, "tick_interval": 0.0, "settle_time": 0.0,
               "state_path": str(tmp_path / "state.json"), "mirror_path": str(tmp_path / "mirror.json")}
    options.update(opts)
    transport = options.pop("transport", None)
    return main.build_controller(options, frame_provider=lambda: frames["now"], transport=transport)


def run_ticks(ctl, n, frames=None, clear_at=None):
    states = []
    for i in range(n):
        if clear_at is not None and i == clear_at:
            frames["now"] = make_frame()                              # fire removed from the camera
        states.append(ctl.step())
    return states


def mismatches(states):
    return [w for s in states for w in s["warnings"] if "POSE_MISMATCH" in w]


def pose(s):
    return (*s["robot_position"], s["robot_heading"])


# ---------------------------------------------------------------- a) camera + mock BT + virtual robot
def test_virtual_robot_navigates_sprays_and_stops_when_fire_leaves(tmp_path):
    frames = {"now": make_frame(fire_cells=FOOD_COURT_FIRE)}
    ctl = build(tmp_path, frames)
    try:
        assert isinstance(ctl.sender.transport, MockArduinoTransport)
        states = run_ticks(ctl, 30, frames, clear_at=18)
    finally:
        ctl.shutdown()
    assert detector._virtual_tracker is None, "shutdown must stop virtual tracking"
    assert not mismatches(states), mismatches(states)

    seen = [s["action_state"] for s in states]
    assert "NAVIGATING" in seen and "SPRAYING" in seen and "COMPLETED" in seen and seen[-1] == "IDLE"
    sent = [s["next_command"] for s in states]
    assert "W" in sent and "X" in sent and sent.index("W") < sent.index("X")

    # one cell or one 90-degree turn per acknowledged command, in exactly the commanded way
    for prev, cur in zip(states, states[1:]):
        if prev["action_state"] == "NAVIGATING" and prev["next_command"] in ("F", "L", "R"):
            r, c, h = pose(prev)
            if prev["next_command"] == "F":
                dr, dc = STEP[h]
                assert pose(cur) == (r + dr, c + dc, h)
            else:
                assert pose(cur)[:2] == (r, c) and pose(cur)[2] != h

    spray = next(s for s in states if s["action_state"] == "SPRAYING")
    r, c, h = pose(spray)
    dr, dc = STEP[h]
    assert (r + dr, c + dc) in FOOD_COURT_FIRE, "robot must face the live fire while spraying"
    assert spray["selected_fire_zone"] == "food_court" and spray["water_allowed"] is True
    assert spray["flame_confirmed"] is True                         # mock IR sensor sees the webcam fire
    assert pose(states[0]) == (5, 0, "N") and pose(states[-1]) == pose(spray)


def test_virtual_robot_respects_no_water_in_electrical_room(tmp_path):
    frames = {"now": make_frame(fire_cells=ELECTRICAL_FIRE)}
    ctl = build(tmp_path, frames)
    try:
        states = run_ticks(ctl, 12, frames, clear_at=8)
    finally:
        ctl.shutdown()
    assert any(s["action_state"] == "SAFETY_HOLD" for s in states)
    assert all(s["next_command"] != "W" for s in states)
    assert "W" not in ctl.sender.transport.received_commands
    assert states[-1]["action_state"] == "IDLE" and not mismatches(states)


def test_hud_frame_draws_the_moving_virtual_robot(tmp_path, monkeypatch):
    import cv2
    monkeypatch.setenv("VISION_EXPORT_FRAME", "1")
    monkeypatch.setenv("VISION_FRAME_PATH", str(tmp_path / "latest_frame.jpg"))
    monkeypatch.setattr(detector, "EXPORT_MIN_INTERVAL_S", 0.0)
    frames = {"now": make_frame(fire_cells=FOOD_COURT_FIRE)}
    ctl = build(tmp_path, frames)
    try:
        states = run_ticks(ctl, 5)
        ctl.step()                                                  # renders the pose reached by the last move
    finally:
        ctl.shutdown()
    r, c, _ = pose(states[-1])
    assert (r, c) != (5, 0), "robot should have moved"
    img = cv2.imread(str(tmp_path / "latest_frame.jpg"))
    h, w = img.shape[:2]
    cell = img[int(r * h / 6):int((r + 1) * h / 6), int(c * w / 6):int((c + 1) * w / 6)].astype(int)
    robot_color = np.array([207, 197, 57])                        # HUD robot arrow (BGR)
    assert (np.abs(cell - robot_color).sum(axis=2) < 90).sum() > 20, "robot marker not drawn at its new cell"


def test_virtual_robot_unit_walls_edges_turns_and_flame():
    walls = {(4, 0)}
    fires = {(3, 1)}
    bot = VirtualRobot(5, 0, "N", is_free=lambda p: 0 <= p[0] < 6 and 0 <= p[1] < 6 and p not in walls,
                       fire_cells=lambda: fires)
    assert bot.apply("F") == "OBSTACLE" and bot.pose()["row"] == 5           # wall ahead
    assert bot.apply("L") == "OK" and bot.heading == "W"
    assert bot.apply("F") == "OBSTACLE"                                        # grid edge
    bot.apply("R"), bot.apply("R")
    assert bot.heading == "E" and bot.apply("F") == "OK" and (bot.row, bot.col) == (5, 1)
    bot.apply("L")
    assert bot.apply("F") == "OK" and (bot.row, bot.col) == (4, 1)
    assert bot.flame_ahead() and bot.apply("F") == "OBSTACLE"                  # never drives into fire
    assert bot.apply("W") == "OK" and bot.apply("S") == "OK" and bot.pose() == \
        {"detected": True, "row": 4, "col": 1, "heading": "N"}


def test_run_system_camera_defaults_to_visible_step_rate():
    plan = run_system.build_plan(run_system.build_parser().parse_args(["camera", "--virtual-robot", "5,0,N"]))
    cmd = plan.controller_cmd
    assert cmd[cmd.index("--tick-interval") + 1] == "0.7" and "--mock-bt" in cmd
    assert plan.env_set == {"VISION_VIRTUAL_ROBOT": "5,0,N"}
    hw = run_system.build_plan(run_system.build_parser().parse_args(["hardware", "--port", "COM5"]))
    assert "--real-bt" in hw.controller_cmd and hw.env_unset == ["VISION_VIRTUAL_ROBOT"]


# ---------------------------------------------------------------- b) hardware paths stay untouched
def test_real_bt_never_uses_virtual_tracking_and_keeps_pose_mismatch(tmp_path):
    """--real-bt (fake serial link here): even with VISION_VIRTUAL_ROBOT set, no tracking is wired,
    so a robot that does not really move is still reported as POSE_MISMATCH."""
    frames = {"now": make_frame(fire_cells=FOOD_COURT_FIRE)}
    fake_serial = MockArduinoTransport()                            # acks K, no world: robot never moves
    ctl = build(tmp_path, frames, mock_bt=False, real_bt=True, transport=fake_serial)
    try:
        assert detector._virtual_tracker is None
        assert ctl.sender.transport is fake_serial
        states = run_ticks(ctl, 4)
    finally:
        ctl.shutdown()
    assert {pose(s) for s in states} == {(5, 0, "N")}               # static pose, nothing virtual moved it
    assert mismatches(states), "real POSE_MISMATCH detection must stay active"


def test_mock_bt_without_virtual_robot_uses_real_aruco_pose(tmp_path, monkeypatch):
    monkeypatch.delenv("VISION_VIRTUAL_ROBOT")
    frames = {"now": make_frame(fire_cells=FOOD_COURT_FIRE, robot=(4, 1, "E"))}
    ctl = build(tmp_path, frames)
    try:
        assert detector._virtual_tracker is None
        assert detector.start_virtual_robot() is None               # nothing to track without the variable
        states = run_ticks(ctl, 4)
    finally:
        ctl.shutdown()
    assert all(pose(s) == (4, 1, "E") for s in states[1:])          # ArUco marker pose from the frame
    assert mismatches(states), "static marker after an acked F must still be a POSE_MISMATCH"
