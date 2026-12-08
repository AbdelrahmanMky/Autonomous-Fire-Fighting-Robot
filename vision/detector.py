"""
Member 1 vision module - fire/smoke detection + robot pose on the mall grid.

Contract (Member 2, schema_v1 vision input)
-------------------------------------------
    from vision.detector import get_vision_state
    state = get_vision_state(frame)          # frame: BGR numpy image, or None

    {
      "status": "SAFE" | "SMOKE" | "FIRE",
      "fire_cells": [{"row": int, "col": int, "conf": float}],
      "robot": {"detected": bool, "row": int, "col": int, "heading": "N" | "E" | "S" | "W"}
    }

Guarantees: row/col are plain Python ints, conf is a Python float clamped to
0.0..1.0, heading is uppercase N/E/S/W, no fire cell is ever on a wall or off
the grid, status == "FIRE" implies a non-empty fire_cells list, and the
function never raises (a safe default is returned for None/malformed frames).

Assumption: the frame shows exactly the mall floor plan (camera cropped or
warped to the model), so the image is split evenly into a size x size grid.

Backends
--------
1. YOLO (optional): used when `ultralytics` is installed and weights exist at
   $FIRE_YOLO_WEIGHTS or vision/weights/fire_yolov8.pt. Box centers -> cells.
2. OpenCV fallback (no downloads): HSV flame mask that requires a bright,
   near-white flame core next to saturated flame-hue pixels (rejects red
   clothing / faces / yellow signs), plus a low-saturation smoke mask that
   only counts pixels that changed against a running background.

Temporal voting: a cell is reported only after it is detected in N consecutive
frames (default 2, env VISION_TEMPORAL_WINDOW). Use reset_detector(temporal_window=1)
for single-frame unit tests.

Environment variables
---------------------
FIRE_YOLO_WEIGHTS        path to a fire/smoke YOLO .pt model
VISION_TEMPORAL_WINDOW   consecutive frames required (default 2)
VISION_VIRTUAL_ROBOT     "row,col,HEADING" pose used when no ArUco marker is seen. With --mock-bt,
                         main.py calls start_virtual_robot() and the pose then follows every
                         acknowledged F/L/R command (camera demo without hardware).
VISION_ROBOT_MARKER_ID   ArUco id on the robot (default 0)
VISION_ARUCO_DICT        ArUco dictionary name (default DICT_4X4_50)
VISION_EXPORT_FRAME      "1" (default) writes the HUD frame to shared/latest_frame.jpg, "0" disables
VISION_MAX_WIDTH         processing width; larger frames are downscaled (default 640)
VISION_FRAME_PATH        override the exported frame path
"""

from __future__ import annotations

import logging
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

try:
    import cv2
except ImportError:  # the module still answers with a safe default without OpenCV
    cv2 = None

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DEFAULT_WEIGHTS = ROOT / "vision" / "weights" / "fire_yolov8.pt"
DEFAULT_FRAME_PATH = ROOT / "shared" / "latest_frame.jpg"

log = logging.getLogger("vision.detector")

HEADINGS = ("N", "E", "S", "W")
Cell = tuple[int, int]

# ---- OpenCV fallback tuning (OpenCV hue range is 0..180)
FLAME_HUE_MAX = 35            # red -> orange -> yellow
FLAME_HUE_WRAP = 170          # deep red wraps around 180
FLAME_SAT_MIN = 90
FLAME_VAL_MIN = 190
CORE_VAL_MIN = 245            # near-white flame core
CORE_SAT_MAX = 70
MIN_FIRE_FRACTION = 0.015     # share of a cell covered by flame pixels
MIN_CORE_PIXELS = 4           # bright core pixels required inside the cell
SMOKE_SAT_MAX = 45
SMOKE_VAL_RANGE = (90, 215)
SMOKE_DIFF_MIN = 18           # gray-level change against the background model
MIN_SMOKE_FRACTION = 0.25
BG_ALPHA = 0.05
YOLO_MIN_CONF = 0.25
EXPORT_MIN_INTERVAL_S = 0.2
MAX_WIDTH = max(160, int(os.environ.get("VISION_MAX_WIDTH", "640") or 640))   # frames are downscaled to this width


# ============================================================== config / grid
_GRID_CACHE: dict | None = None
_GRID_CACHE_KEY: str | None = None


def _load_grid() -> dict:
    """Grid size + walls read natively from Member 2's shared/config.json
    ({"grid": {"size", "cell_cm", "walls"}}; legacy flat layout also accepted).
    Cached per config path, so MALL_CONFIG_PATH changes are picked up."""
    global _GRID_CACHE, _GRID_CACHE_KEY
    key = os.environ.get("MALL_CONFIG_PATH") or ""
    if _GRID_CACHE is not None and key == _GRID_CACHE_KEY:
        return _GRID_CACHE
    try:
        from shared.dashboard_config import load_config
        cfg = load_config()
        grid = {"rows": cfg["rows"], "cols": cfg["cols"], "walls": cfg["walls"]}
    except Exception as e:  # config problems must not break detection
        log.warning("vision: could not load grid config (%s) - using an open 6x6 grid", e)
        grid = {"rows": 6, "cols": 6, "walls": [[0] * 6 for _ in range(6)]}
    _GRID_CACHE, _GRID_CACHE_KEY = grid, key
    _BOUNDS_CACHE.clear()
    return _GRID_CACHE


def _is_free(cell: Cell) -> bool:
    g = _load_grid()
    r, c = cell
    return 0 <= r < g["rows"] and 0 <= c < g["cols"] and g["walls"][r][c] == 0


# ============================================================== detector state
_lock = threading.Lock()
_window = max(1, int(os.environ.get("VISION_TEMPORAL_WINDOW", "2") or 2))
_fire_hist: deque[dict[Cell, float]] = deque(maxlen=_window)
_smoke_hist: deque[dict[Cell, float]] = deque(maxlen=_window)
_background: np.ndarray | None = None
_last_raw: tuple | None = None          # (image, state, smoke cells) of the last processed frame
_last_export = 0.0
_backend_used = "opencv"
_warned: set = set()

_yolo_model = None
_yolo_tried = False
_aruco_detector = None
_aruco_tried = False
_virtual_tracker = None                    # VirtualRobot while main.py runs camera mode with --mock-bt


def _warn_once(key: str, msg: str, *args) -> None:
    if key not in _warned:
        _warned.add(key)
        log.warning(msg, *args)


def reset_detector(temporal_window: int | None = None) -> None:
    """Clear temporal history and the smoke background. Optionally change the voting window."""
    global _window, _fire_hist, _smoke_hist, _background, _last_raw, _last_export, _virtual_tracker
    with _lock:
        _virtual_tracker = None
        if temporal_window is not None:
            _window = max(1, int(temporal_window))
        _fire_hist = deque(maxlen=_window)
        _smoke_hist = deque(maxlen=_window)
        _background = None
        _last_raw = None
        _last_export = 0.0


def detector_info() -> dict:
    """Diagnostics for logs / the README demo."""
    weights = Path(os.environ.get("FIRE_YOLO_WEIGHTS") or DEFAULT_WEIGHTS)
    g = _load_grid()
    return {"backend": "yolo" if _get_yolo() is not None else "opencv",
            "weights": str(weights) if weights.exists() else None,
            "temporal_window": _window, "opencv": cv2.__version__ if cv2 is not None else None,
            "aruco": bool(cv2 is not None and hasattr(cv2, "aruco")),
            "grid": [g["rows"], g["cols"]]}


# ============================================================== helpers
def _clamp01(x) -> float:
    try:
        x = float(x)
    except (TypeError, ValueError):
        return 0.0
    if x != x:  # NaN
        return 0.0
    return float(min(1.0, max(0.0, x)))


def _prepare(frame) -> np.ndarray | None:
    """Return a contiguous uint8 BGR image, or None if the frame is unusable."""
    if cv2 is None or not isinstance(frame, np.ndarray) or frame.size == 0:
        return None
    img = frame
    if img.ndim == 3 and img.shape[2] == 1:
        img = img[:, :, 0]
    if img.dtype != np.uint8:
        img = img.astype(np.float32)
        if np.isfinite(img).all() and img.max() <= 1.0:
            img = img * 255.0
        img = np.clip(np.nan_to_num(img), 0, 255).astype(np.uint8)
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif img.ndim == 3 and img.shape[2] == 4:
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    elif not (img.ndim == 3 and img.shape[2] == 3):
        return None
    g = _load_grid()
    if img.shape[0] < g["rows"] * 4 or img.shape[1] < g["cols"] * 4:
        return None
    h, w = img.shape[:2]
    if w > MAX_WIDTH:                                   # keep laptop CPU fast: process at <= 640 px wide
        img = cv2.resize(img, (MAX_WIDTH, max(g["rows"] * 4, round(h * MAX_WIDTH / w))),
                         interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(img)


def _cell_of(x: float, y: float, w: int, h: int) -> Cell:
    g = _load_grid()
    r = int(min(g["rows"] - 1, max(0, int(y * g["rows"] / h))))
    c = int(min(g["cols"] - 1, max(0, int(x * g["cols"] / w))))
    return r, c


# ============================================================== YOLO backend
def _get_yolo():
    global _yolo_model, _yolo_tried
    if _yolo_tried:
        return _yolo_model
    _yolo_tried = True
    weights = Path(os.environ.get("FIRE_YOLO_WEIGHTS") or DEFAULT_WEIGHTS)
    if not weights.exists():
        return None
    try:
        from ultralytics import YOLO  # optional dependency
        _yolo_model = YOLO(str(weights))
        log.info("vision: YOLO backend loaded from %s", weights)
    except Exception as e:
        _warn_once("yolo_load", "vision: YOLO unavailable (%s) - using OpenCV fallback", e)
        _yolo_model = None
    return _yolo_model


def _detect_yolo(img: np.ndarray):
    """Returns (fire, smoke) dicts {cell: conf}, or None if YOLO is unavailable/fails."""
    global _yolo_model
    model = _get_yolo()
    if model is None:
        return None
    try:
        result = model.predict(img, verbose=False, conf=YOLO_MIN_CONF)[0]
        names = result.names if isinstance(result.names, dict) else dict(enumerate(result.names))
        h, w = img.shape[:2]
        fire: dict[Cell, float] = {}
        smoke: dict[Cell, float] = {}
        for box in result.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            label = str(names.get(int(box.cls[0]), "")).lower()
            conf = _clamp01(box.conf[0])
            cell = _cell_of((x1 + x2) / 2, (y1 + y2) / 2, w, h)
            target = fire if ("fire" in label or "flame" in label) else smoke if "smoke" in label else None
            if target is not None:
                target[cell] = max(target.get(cell, 0.0), conf)
        return fire, smoke
    except Exception as e:
        _warn_once("yolo_predict", "vision: YOLO inference failed (%s) - switching to OpenCV fallback", e)
        _yolo_model = None
        return None


# ============================================================== OpenCV fallback
_KERNEL_NEAR = np.ones((9, 9), np.uint8)
_KERNEL_OPEN = np.ones((3, 3), np.uint8)


def _flame_mask(img: np.ndarray, hsv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """uint8 masks (0/255): flame pixels and bright near-white core pixels next to flame colour."""
    hue_lo = cv2.inRange(hsv, (0, FLAME_SAT_MIN, FLAME_VAL_MIN), (FLAME_HUE_MAX, 255, 255))
    hue_hi = cv2.inRange(hsv, (FLAME_HUE_WRAP, FLAME_SAT_MIN, FLAME_VAL_MIN), (180, 255, 255))
    b, g, r = cv2.split(img)
    warm = cv2.bitwise_and(cv2.compare(r, g, cv2.CMP_GE), cv2.compare(g, b, cv2.CMP_GE))   # R >= G >= B
    flame = cv2.bitwise_and(cv2.bitwise_or(hue_lo, hue_hi), warm)
    core = cv2.inRange(hsv, (0, 0, CORE_VAL_MIN), (180, CORE_SAT_MAX, 255))
    core = cv2.bitwise_and(core, cv2.dilate(flame, _KERNEL_NEAR))   # white core only counts next to flame
    mask = cv2.morphologyEx(cv2.bitwise_or(flame, core), cv2.MORPH_OPEN, _KERNEL_OPEN)
    return mask, core


_BOUNDS_CACHE: dict[tuple[int, int, int, int], tuple] = {}


def _cell_means(mask: np.ndarray) -> np.ndarray:
    """Exact fraction of each grid cell covered by a 0/255 mask (two reduceat passes, no resampling)."""
    g = _load_grid()
    h, w = mask.shape[:2]
    key = (h, w, g["rows"], g["cols"])
    if key not in _BOUNDS_CACHE:
        ys = np.linspace(0, h, g["rows"] + 1).astype(int)
        xs = np.linspace(0, w, g["cols"] + 1).astype(int)
        area = np.outer(np.diff(ys), np.diff(xs)).astype(np.float32) * 255.0
        _BOUNDS_CACHE[key] = (ys[:-1], xs[:-1], area)
    ys, xs, area = _BOUNDS_CACHE[key]
    sums = np.add.reduceat(np.add.reduceat(mask, ys, axis=0, dtype=np.uint32), xs, axis=1)
    return sums.astype(np.float32) / area


def _detect_opencv(img: np.ndarray):
    global _background
    g = _load_grid()
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    fire_mask, core = _flame_mask(img, hsv)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)

    smoke_frac = None
    if _background is not None and _background.shape == gray.shape:
        changed = cv2.compare(cv2.absdiff(gray, _background), SMOKE_DIFF_MIN, cv2.CMP_GE)
        gray_px = cv2.inRange(hsv, (0, 0, SMOKE_VAL_RANGE[0]), (180, SMOKE_SAT_MAX, SMOKE_VAL_RANGE[1]))
        smoke_mask = cv2.bitwise_and(cv2.bitwise_and(gray_px, changed), cv2.bitwise_not(fire_mask))
        smoke_frac = _cell_means(smoke_mask)
    if _background is None or _background.shape != gray.shape:   # running background (EMA)
        _background = gray.copy()
    else:
        cv2.accumulateWeighted(gray, _background, BG_ALPHA)

    fire_frac = _cell_means(fire_mask)
    cell_area = (img.shape[0] / g["rows"]) * (img.shape[1] / g["cols"])
    core_px = _cell_means(core) * cell_area
    fire: dict[Cell, float] = {}
    smoke: dict[Cell, float] = {}
    for r in range(g["rows"]):
        for c in range(g["cols"]):
            frac = float(fire_frac[r, c])
            if frac >= MIN_FIRE_FRACTION and core_px[r, c] >= MIN_CORE_PIXELS:
                fire[(r, c)] = _clamp01(0.45 + 0.55 * min(1.0, frac / 0.25))
            elif smoke_frac is not None and smoke_frac[r, c] >= MIN_SMOKE_FRACTION:
                smoke[(r, c)] = _clamp01(0.4 + 0.6 * min(1.0, float(smoke_frac[r, c])))
    return fire, smoke


# ============================================================== temporal voting
def _vote(hist: deque[dict[Cell, float]], current: dict[Cell, float]) -> dict[Cell, float]:
    hist.append(current)
    if len(hist) < hist.maxlen:
        return {}
    common = set(hist[0])
    for frame_cells in list(hist)[1:]:
        common &= set(frame_cells)
    return {cell: _clamp01(sum(f[cell] for f in hist) / len(hist)) for cell in common}


# ============================================================== robot pose
def _undetected() -> dict:
    return {"detected": False, "row": 0, "col": 0, "heading": "N"}


def _virtual_robot() -> dict | None:
    if _virtual_tracker is not None:                    # moving virtual robot (camera + mock BT)
        return _virtual_tracker.pose()
    return _env_virtual_robot()


def _env_virtual_robot() -> dict | None:
    spec = os.environ.get("VISION_VIRTUAL_ROBOT", "").strip()
    if not spec:
        return None
    try:
        r, c, hd = [p.strip() for p in spec.split(",")]
        r, c, hd = int(r), int(c), hd.upper()
        if hd in HEADINGS and _is_free((r, c)):
            return {"detected": True, "row": r, "col": c, "heading": hd}
    except ValueError:
        pass
    _warn_once("virtual_robot", "vision: ignoring invalid VISION_VIRTUAL_ROBOT=%r (use 'row,col,N|E|S|W' on a free cell)", spec)
    return None


def _last_fire_cells() -> set:
    if _last_raw is None:
        return set()
    return {(f["row"], f["col"]) for f in _last_raw[1].get("fire_cells", [])}


def start_virtual_robot():
    """Start a moving virtual robot at VISION_VIRTUAL_ROBOT and return it (a mock Arduino
    WorldHook), or None when the variable is unset/invalid. Called by main.py only for
    --vision-source detector with --mock-bt; never with --real-bt."""
    global _virtual_tracker
    from vision.virtual_robot import VirtualRobot
    _virtual_tracker = None
    pose = _env_virtual_robot()
    if pose is None:
        return None
    _virtual_tracker = VirtualRobot(pose["row"], pose["col"], pose["heading"],
                                    is_free=_is_free, fire_cells=_last_fire_cells)
    log.info("vision: virtual robot tracking started at %s,%s,%s", pose["row"], pose["col"], pose["heading"])
    return _virtual_tracker


def stop_virtual_robot() -> None:
    """Back to the static VISION_VIRTUAL_ROBOT / ArUco pose."""
    global _virtual_tracker
    _virtual_tracker = None


def _get_aruco():
    global _aruco_detector, _aruco_tried
    if _aruco_tried:
        return _aruco_detector
    _aruco_tried = True
    if cv2 is None or not hasattr(cv2, "aruco"):
        _warn_once("aruco", "vision: cv2.aruco not available - robot pose only via VISION_VIRTUAL_ROBOT")
        return None
    try:
        name = os.environ.get("VISION_ARUCO_DICT", "DICT_4X4_50")
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        new_api = hasattr(cv2.aruco, "ArucoDetector")        # OpenCV >= 4.7
        params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
        # The frame is cropped to the mall floor, so the robot often stands in an edge cell
        # (e.g. the [5, 0] start). The default border margin silently rejects those markers.
        params.minDistanceToBorder = 0
        if new_api:
            _aruco_detector = ("new", cv2.aruco.ArucoDetector(dictionary, params))
        else:
            _aruco_detector = ("old", (dictionary, params))
    except Exception as e:
        _warn_once("aruco_init", "vision: ArUco init failed (%s)", e)
        _aruco_detector = None
    return _aruco_detector


def _detect_robot(img: np.ndarray) -> dict | None:
    det = _get_aruco()
    if det is None:
        return None
    try:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if det[0] == "new":
            corners, ids, _ = det[1].detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, det[1][0], parameters=det[1][1])
        if ids is None:
            return None
        target_id = int(os.environ.get("VISION_ROBOT_MARKER_ID", "0") or 0)
        for quad, marker_id in zip(corners, ids.flatten()):
            if int(marker_id) != target_id:
                continue
            pts = np.asarray(quad, dtype=np.float32).reshape(4, 2)   # TL, TR, BR, BL
            center = pts.mean(axis=0)
            forward = (pts[0] + pts[1]) / 2.0 - center               # marker top edge = robot front
            dx, dy = float(forward[0]), float(forward[1])
            heading = ("E" if dx > 0 else "W") if abs(dx) > abs(dy) else ("S" if dy > 0 else "N")
            h, w = img.shape[:2]
            r, c = _cell_of(float(center[0]), float(center[1]), w, h)
            if _is_free((r, c)):
                return {"detected": True, "row": int(r), "col": int(c), "heading": heading}
        return None
    except Exception as e:
        _warn_once("aruco_detect", "vision: ArUco detection failed (%s)", e)
        return None


# ============================================================== HUD + export
def annotate(img: np.ndarray, state: dict, smoke_cells=()) -> np.ndarray:
    """Minimal HUD: grid, walls, fire/smoke cells, robot pose, status line."""
    out = img.copy()
    if cv2 is None:
        return out
    g = _load_grid()
    h, w = out.shape[:2]
    ys = np.linspace(0, h, g["rows"] + 1).astype(int)
    xs = np.linspace(0, w, g["cols"] + 1).astype(int)
    overlay = out.copy()
    for r in range(g["rows"]):
        for c in range(g["cols"]):
            if g["walls"][r][c]:
                cv2.rectangle(overlay, (xs[c], ys[r]), (xs[c + 1], ys[r + 1]), (20, 20, 20), -1)
    out = cv2.addWeighted(overlay, 0.45, out, 0.55, 0)
    for x in xs:
        cv2.line(out, (int(x), 0), (int(x), h), (70, 70, 70), 1)
    for y in ys:
        cv2.line(out, (0, int(y)), (w, int(y)), (70, 70, 70), 1)
    for r, c in smoke_cells:
        cv2.rectangle(out, (xs[c] + 3, ys[r] + 3), (xs[c + 1] - 3, ys[r + 1] - 3), (34, 153, 210), 1)
    for f in state.get("fire_cells", []):
        r, c = f["row"], f["col"]
        cv2.rectangle(out, (xs[c] + 2, ys[r] + 2), (xs[c + 1] - 2, ys[r + 1] - 2), (73, 81, 248), 2)
        cv2.putText(out, f"{f['conf']:.2f}", (xs[c] + 6, ys[r] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (73, 81, 248), 1, cv2.LINE_AA)
    rb = state.get("robot", {})
    if rb.get("detected"):
        r, c = rb["row"], rb["col"]
        cx, cy = int((xs[c] + xs[c + 1]) / 2), int((ys[r] + ys[r + 1]) / 2)
        dx, dy = {"N": (0, -1), "E": (1, 0), "S": (0, 1), "W": (-1, 0)}[rb["heading"]]
        L = int(min(xs[1] - xs[0], ys[1] - ys[0]) * 0.35)
        cv2.circle(out, (cx, cy), int(L * 0.8), (207, 197, 57), 1, cv2.LINE_AA)
        cv2.arrowedLine(out, (cx, cy), (cx + dx * L, cy + dy * L), (207, 197, 57), 2, cv2.LINE_AA, tipLength=0.35)
    status = state.get("status", "SAFE")
    color = {"FIRE": (73, 81, 248), "SMOKE": (34, 153, 210)}.get(status, (80, 185, 63))
    cv2.rectangle(out, (0, 0), (w, 22), (16, 12, 10), -1)
    cv2.putText(out, f"CAM-01  {status}  FIRE CELLS {len(state.get('fire_cells', []))}  "
                f"BACKEND {_backend_used.upper()}  {time.strftime('%H:%M:%S')}",
                (8, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA)
    return out


def get_last_annotated_frame() -> np.ndarray | None:
    """HUD image of the last processed frame (rendered on demand)."""
    if _last_raw is None:
        return None
    img, state, smoke = _last_raw
    return annotate(img, state, smoke_cells=smoke)


def export_frame(img: np.ndarray | None = None, path: str | None = None, force: bool = False) -> bool:
    """Write the HUD frame to shared/latest_frame.jpg (atomic, throttled). Never raises."""
    global _last_export
    if cv2 is None:
        return False
    now = time.time()
    if not force and now - _last_export < EXPORT_MIN_INTERVAL_S:
        return False                                    # throttled: no HUD rendering, no disk I/O
    img = get_last_annotated_frame() if img is None else img
    if img is None:
        return False
    try:
        from shared.schemas import write_latest_frame
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            return False
        write_latest_frame(str(path or os.environ.get("VISION_FRAME_PATH") or DEFAULT_FRAME_PATH), jpg.tobytes())
        _last_export = now
        return True
    except Exception as e:
        _warn_once("export", "vision: could not export frame (%s)", e)
        return False


# ============================================================== contract sanitizer
def _finalize(status: str, fire: dict[Cell, float], robot: dict | None) -> dict:
    cells = [{"row": int(r), "col": int(c), "conf": round(_clamp01(conf), 4)}
             for (r, c), conf in sorted(fire.items()) if _is_free((int(r), int(c)))]
    if status == "FIRE" and not cells:
        status = "SAFE"
    if status not in ("SAFE", "SMOKE", "FIRE"):
        status = "SAFE"
    rb = robot if robot else _undetected()
    rb = {"detected": bool(rb.get("detected")), "row": int(rb.get("row") or 0), "col": int(rb.get("col") or 0),
          "heading": str(rb.get("heading") or "N").upper()}
    if rb["heading"] not in HEADINGS or (rb["detected"] and not _is_free((rb["row"], rb["col"]))):
        rb = _undetected()
    return {"status": status, "fire_cells": cells, "robot": rb}


def _safe_default() -> dict:
    return _finalize("SAFE", {}, _virtual_robot())


# ============================================================== public API
def get_vision_state(frame=None) -> dict:
    """Detect fire/smoke and the robot pose in one BGR frame. Never raises."""
    global _last_raw, _backend_used
    try:
        img = _prepare(frame)
        if img is None:
            if frame is not None:
                _warn_once("bad_frame", "vision: unusable frame (type=%s) - returning safe default",
                           type(frame).__name__)
            return _safe_default()
        with _lock:
            detected = _detect_yolo(img)
            _backend_used = "yolo" if detected is not None else "opencv"
            fire_raw, smoke_raw = detected if detected is not None else _detect_opencv(img)
            fire_raw = {cell: conf for cell, conf in fire_raw.items() if _is_free(cell)}
            smoke_raw = {cell: conf for cell, conf in smoke_raw.items() if _is_free(cell) and cell not in fire_raw}
            fire = _vote(_fire_hist, fire_raw)
            smoke = _vote(_smoke_hist, smoke_raw)
        robot = _detect_robot(img) or _virtual_robot()
        status = "FIRE" if fire else ("SMOKE" if smoke else "SAFE")
        state = _finalize(status, fire, robot)
        _last_raw = (img, state, list(smoke))
        if os.environ.get("VISION_EXPORT_FRAME", "1") != "0":
            export_frame()
        return state
    except Exception as e:  # last line of defence: the controller must never crash on vision
        _warn_once("unexpected", "vision: unexpected error (%s: %s) - returning safe default", type(e).__name__, e)
        try:
            return _safe_default()
        except Exception:
            return {"status": "SAFE", "fire_cells": [], "robot": _undetected()}


def to_live_vision_state(state: dict, confidence: float | None = None) -> dict:
    """Add timestamp + confidence so a detector result can be written to the legacy
    shared/live_state.json `vision` key (dashboard-only runs without Member 2)."""
    fires = state.get("fire_cells", [])
    conf = confidence if confidence is not None else (max((f["conf"] for f in fires), default=1.0))
    rb = dict(state.get("robot") or _undetected())
    if not rb.get("detected"):
        rb = {"detected": False, "row": None, "col": None, "heading": None}
    return {"timestamp": time.time(), "status": state.get("status", "SAFE"),
            "confidence": _clamp01(conf), "fire_cells": list(fires), "robot": rb}
