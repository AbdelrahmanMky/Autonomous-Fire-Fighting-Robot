"""
Contract tests for vision/detector.py (Member 1 -> Member 2 vision contract).

    python tests/test_vision_detector.py        (or: python -m pytest tests/test_vision_detector.py)
"""

import os
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

# These unit tests need a map with walls, so they pin the walled demo map fixture instead of the
# team's live shared/config.json (Member 2's example map is all-free). Member 2's real config is
# covered by test_member2_config_walls_are_respected and tests/test_full_integration.py.
DEMO_MAP = ROOT / "tests" / "fixtures" / "demo_map_config.json"
_PREVIOUS_CONFIG_PATH = os.environ.get("MALL_CONFIG_PATH")
os.environ["MALL_CONFIG_PATH"] = str(DEMO_MAP)
os.environ["VISION_EXPORT_FRAME"] = "0"          # tests must not overwrite shared/latest_frame.jpg
os.environ.pop("VISION_VIRTUAL_ROBOT", None)
os.environ.pop("FIRE_YOLO_WEIGHTS", None)

import numpy as np  # noqa: E402

from shared.schemas import validate_vision_state  # noqa: E402
from vision import detector  # noqa: E402
from vision.synthetic import make_frame  # noqa: E402

WALLS = detector._load_grid()["walls"]
FREE_CELL = (4, 3)            # food court
WALL_CELL = (0, 3)


def assert_contract(state: dict) -> None:
    assert set(state) == {"status", "fire_cells", "robot"}, f"unexpected keys {set(state)}"
    assert state["status"] in ("SAFE", "SMOKE", "FIRE")
    assert isinstance(state["fire_cells"], list)
    if state["status"] == "FIRE":
        assert state["fire_cells"], "FIRE requires a non-empty fire_cells list"
    g = detector._load_grid()
    for f in state["fire_cells"]:
        assert set(f) == {"row", "col", "conf"}
        assert type(f["row"]) is int and type(f["col"]) is int, "row/col must be plain Python int"
        assert type(f["conf"]) is float and 0.0 <= f["conf"] <= 1.0, "conf must be float in 0..1"
        assert 0 <= f["row"] < g["rows"] and 0 <= f["col"] < g["cols"], "fire cell out of bounds"
        assert WALLS[f["row"]][f["col"]] == 0, "fire cell on a wall"
    rb = state["robot"]
    assert set(rb) == {"detected", "row", "col", "heading"}
    assert type(rb["detected"]) is bool and type(rb["row"]) is int and type(rb["col"]) is int
    assert rb["heading"] in ("N", "E", "S", "W")


def fresh(window: int = 1) -> None:
    os.environ["MALL_CONFIG_PATH"] = str(DEMO_MAP)
    os.environ.pop("VISION_VIRTUAL_ROBOT", None)
    detector.reset_detector(temporal_window=window)


def teardown_module(module=None) -> None:
    """pytest hook: restore MALL_CONFIG_PATH so later test modules see the real shared/config.json."""
    if _PREVIOUS_CONFIG_PATH is None:
        os.environ.pop("MALL_CONFIG_PATH", None)
    else:
        os.environ["MALL_CONFIG_PATH"] = _PREVIOUS_CONFIG_PATH


# ------------------------------------------------------------------ required cases
def test_none_frame_returns_safe_default():
    fresh()
    state = detector.get_vision_state(None)
    assert_contract(state)
    assert state == {"status": "SAFE", "fire_cells": [],
                     "robot": {"detected": False, "row": 0, "col": 0, "heading": "N"}}


def test_blank_dark_frame_is_safe():
    fresh()
    state = detector.get_vision_state(np.zeros((480, 640, 3), np.uint8))
    assert_contract(state)
    assert state["status"] == "SAFE" and state["fire_cells"] == []


def test_synthetic_flame_on_free_cell_is_fire():
    fresh()
    assert WALLS[FREE_CELL[0]][FREE_CELL[1]] == 0
    state = detector.get_vision_state(make_frame(fire_cells=[FREE_CELL]))
    assert_contract(state)
    assert state["status"] == "FIRE"
    assert [(f["row"], f["col"]) for f in state["fire_cells"]] == [FREE_CELL]


def test_synthetic_flame_on_wall_is_dropped():
    fresh()
    assert WALLS[WALL_CELL[0]][WALL_CELL[1]] == 1
    state = detector.get_vision_state(make_frame(fire_cells=[WALL_CELL]))
    assert_contract(state)
    assert state["fire_cells"] == [] and state["status"] != "FIRE"


def test_virtual_robot_pose():
    fresh()
    os.environ["VISION_VIRTUAL_ROBOT"] = "5,0,n"
    try:
        for frame in (None, np.zeros((480, 640, 3), np.uint8)):
            state = detector.get_vision_state(frame)
            assert_contract(state)
            assert state["robot"] == {"detected": True, "row": 5, "col": 0, "heading": "N"}
        os.environ["VISION_VIRTUAL_ROBOT"] = "0,3,N"           # wall cell -> rejected
        assert detector.get_vision_state(None)["robot"]["detected"] is False
        os.environ["VISION_VIRTUAL_ROBOT"] = "garbage"
        assert detector.get_vision_state(None)["robot"]["detected"] is False
    finally:
        os.environ.pop("VISION_VIRTUAL_ROBOT", None)


# ------------------------------------------------------------------ extra guarantees
def test_temporal_voting_suppresses_single_frame_flicker():
    fresh(window=2)
    frame = make_frame(fire_cells=[FREE_CELL])
    assert detector.get_vision_state(frame)["status"] == "SAFE"      # 1st frame: not confirmed yet
    assert detector.get_vision_state(frame)["status"] == "FIRE"      # 2nd consecutive frame
    assert detector.get_vision_state(make_frame())["status"] == "SAFE"
    detector.reset_detector()
    assert detector.get_vision_state(frame)["status"] == "SAFE"      # history cleared


def test_aruco_robot_pose_all_headings():
    fresh()
    if detector._get_aruco() is None:
        print("   (skipped: cv2.aruco not available)")
        return
    for heading in "NESW":
        state = detector.get_vision_state(make_frame(robot=(3, 0, heading)))
        assert_contract(state)
        assert state["robot"] == {"detected": True, "row": 3, "col": 0, "heading": heading}, state["robot"]


def test_aruco_detected_in_every_free_cell_including_edges():
    """Edge cells (e.g. the [5, 0] start) must not be lost to ArUco's default border margin."""
    fresh()
    if detector._get_aruco() is None:
        return
    g = detector._load_grid()
    misses = [(r, c, h) for r in range(g["rows"]) for c in range(g["cols"]) for h in "NESW"
              if not WALLS[r][c] and detector.get_vision_state(make_frame(robot=(r, c, h)))["robot"]
              != {"detected": True, "row": r, "col": c, "heading": h}]
    assert not misses, f"marker not detected at {misses[:6]}"


def test_aruco_marker_beats_virtual_robot():
    fresh()
    if detector._get_aruco() is None:
        return
    os.environ["VISION_VIRTUAL_ROBOT"] = "5,0,N"
    try:
        state = detector.get_vision_state(make_frame(robot=(2, 2, "E")))
        assert state["robot"] == {"detected": True, "row": 2, "col": 2, "heading": "E"}
    finally:
        os.environ.pop("VISION_VIRTUAL_ROBOT", None)


def test_malformed_frames_never_raise():
    fresh()
    for frame in ["x", [1, 2], 42, np.zeros((5, 5, 3), np.uint8), np.zeros((60, 60, 5), np.uint8),
                  np.full((300, 300, 3), np.nan), np.random.rand(300, 300, 3), np.zeros((300, 300), np.uint8),
                  np.zeros((300, 300, 4), np.uint8), np.zeros((0, 0, 3), np.uint8)]:
        assert_contract(detector.get_vision_state(frame))


def test_live_state_conversion_matches_dashboard_contract():
    fresh()
    state = detector.get_vision_state(make_frame(fire_cells=[FREE_CELL], robot=(2, 2, "S")))
    live = detector.to_live_vision_state(state)
    assert validate_vision_state(live) == [], validate_vision_state(live)
    assert validate_vision_state(detector.to_live_vision_state(detector.get_vision_state(None))) == []


def test_yolo_backend_maps_boxes_to_cells_and_drops_walls():
    """Exercise the YOLO path with an injected fake `ultralytics` module (no download needed)."""
    class Box:
        def __init__(self, xyxy, cls, conf):
            self.xyxy, self.cls, self.conf = [types.SimpleNamespace(tolist=lambda v=xyxy: v)], [cls], [conf]

    class FakeYOLO:
        def __init__(self, path):
            self.path = path

        def predict(self, img, verbose=False, conf=0.25):
            h, w = img.shape[:2]
            cw, ch = w / 6, h / 6
            def box(r, c, cls, p):
                return Box([c * cw + 5, r * ch + 5, (c + 1) * cw - 5, (r + 1) * ch - 5], cls, p)
            boxes = [box(4, 3, 0, 1.7), box(0, 3, 0, 0.9), box(2, 0, 1, 0.6)]   # fire (conf>1), fire on wall, smoke
            return [types.SimpleNamespace(names={0: "fire", 1: "smoke"}, boxes=boxes)]

    weights = ROOT / "tests" / "_fake_weights.pt"
    weights.write_bytes(b"fake")
    sys.modules["ultralytics"] = types.SimpleNamespace(YOLO=FakeYOLO)
    os.environ["FIRE_YOLO_WEIGHTS"] = str(weights)
    detector._yolo_tried, detector._yolo_model = False, None
    try:
        fresh()
        state = detector.get_vision_state(np.zeros((480, 640, 3), np.uint8))
        assert_contract(state)
        assert detector.detector_info()["backend"] == "yolo"
        assert state["status"] == "FIRE"
        assert state["fire_cells"] == [{"row": 4, "col": 3, "conf": 1.0}], state["fire_cells"]   # clamped, wall dropped
    finally:
        sys.modules.pop("ultralytics", None)
        os.environ.pop("FIRE_YOLO_WEIGHTS", None)
        weights.unlink(missing_ok=True)
        detector._yolo_tried, detector._yolo_model = False, None


def test_missing_weights_falls_back_to_opencv():
    os.environ["FIRE_YOLO_WEIGHTS"] = str(ROOT / "vision" / "weights" / "does_not_exist.pt")
    detector._yolo_tried, detector._yolo_model = False, None
    try:
        assert detector.detector_info()["backend"] == "opencv"
        fresh()
        assert detector.get_vision_state(make_frame(fire_cells=[FREE_CELL]))["status"] == "FIRE"
    finally:
        os.environ.pop("FIRE_YOLO_WEIGHTS", None)
        detector._yolo_tried, detector._yolo_model = False, None


def test_member2_config_walls_are_respected():
    """A Member-2-formatted config.json (grid.size / cell_cm / walls, no exits) drives the wall mask."""
    import json
    import subprocess
    import tempfile
    walls = [[0] * 6 for _ in range(6)]
    walls[4][3] = 1                                    # food court cell becomes a wall in this config
    cfg = {"grid": {"size": 6, "cell_cm": 25, "walls": walls},
           "zones": {"electrical_room": {"cells": [[0, 4], [0, 5]], "weight": 3.0, "water_allowed": False},
                     "food_court": {"cells": [[4, 4]], "weight": 2.5, "water_allowed": True},
                     "main_exit": {"cells": [[5, 0], [5, 1]], "weight": 3.0, "water_allowed": True},
                     "default": {"cells": [], "weight": 1.0, "water_allowed": True}}}
    code = ("import os, sys; sys.path.insert(0, sys.argv[1]); os.environ['VISION_EXPORT_FRAME'] = '0'\n"
            "from vision import detector; from vision.synthetic import make_frame\n"
            "detector.reset_detector(temporal_window=1)\n"
            "s = detector.get_vision_state(make_frame(fire_cells=[(4, 3), (0, 3)]))\n"
            "print(sorted((f['row'], f['col']) for f in s['fire_cells']))")
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "config.json"
        path.write_text(json.dumps(cfg), encoding="utf-8")
        r = subprocess.run([sys.executable, "-c", code, str(ROOT)], capture_output=True, text=True,  # noqa: S603
                           env={**os.environ, "MALL_CONFIG_PATH": str(path)}, timeout=60)
    assert r.returncode == 0, r.stderr[-400:]
    assert r.stdout.strip() == "[(0, 3)]", r.stdout     # (4,3) is a wall here, (0,3) is free


def test_large_frame_is_downscaled_and_correct():
    fresh()
    import cv2
    frame = cv2.resize(make_frame(fire_cells=[FREE_CELL], robot=(2, 2, "W")), (1920, 1080))
    state = detector.get_vision_state(frame)
    assert_contract(state)
    assert [(f["row"], f["col"]) for f in state["fire_cells"]] == [FREE_CELL]
    assert state["robot"] == {"detected": True, "row": 2, "col": 2, "heading": "W"}
    img, _, _ = detector._last_raw
    assert img.shape[1] == detector.MAX_WIDTH, f"processing width {img.shape[1]} != {detector.MAX_WIDTH}"


def test_realtime_performance_640x480():
    import time
    import cv2
    fresh(window=2)
    frame = cv2.resize(make_frame(fire_cells=[(4, 3), (4, 4)], robot=(2, 2, "S")), (640, 480))
    for _ in range(3):
        detector.get_vision_state(frame)
    t0 = time.perf_counter()
    n = 30
    for _ in range(n):
        detector.get_vision_state(frame)
    ms = (time.perf_counter() - t0) * 1000.0 / n
    print(f"   get_vision_state 640x480: {ms:.2f} ms/frame ({1000.0 / ms:.0f} FPS)")
    assert ms < 40.0, f"too slow for real time: {ms:.1f} ms/frame"


def test_frame_export_is_atomic_jpeg():
    import tempfile
    import cv2
    fresh()
    detector.get_vision_state(make_frame(fire_cells=[FREE_CELL]))
    with tempfile.TemporaryDirectory() as d:
        target = Path(d) / "latest_frame.jpg"
        assert detector.export_frame(path=str(target), force=True)
        img = cv2.imread(str(target))
        assert img is not None and img.shape[2] == 3, "exported frame is not a readable JPEG"
        assert [p.name for p in Path(d).iterdir()] == ["latest_frame.jpg"], "temporary file left behind"


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS  {name}")
        except Exception as e:
            failed += 1
            print(f"FAIL  {name}: {type(e).__name__}: {e}")
    print(f"\n{len(tests) - failed}/{len(tests)} vision tests passed")
    sys.exit(1 if failed else 0)
