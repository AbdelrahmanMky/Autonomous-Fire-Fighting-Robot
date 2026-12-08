# vision/ — Member 1: Fire, Smoke & Robot Detection

`vision/detector.py` turns one camera frame into the vision state Member 2's controller consumes. It runs on a laptop CPU with no model download.

## Contract — `get_vision_state(frame=None) -> dict`
```python
from vision.detector import get_vision_state

state = get_vision_state(frame)      # frame = BGR numpy image from cv2, or None
# {
#   "status": "SAFE" | "SMOKE" | "FIRE",
#   "fire_cells": [{"row": 4, "col": 3, "conf": 0.93}],
#   "robot": {"detected": True, "row": 2, "col": 2, "heading": "S"}
# }
```
Guarantees:
- **Types:** `row`/`col` are plain Python `int`, `conf` is a Python `float` in `0.0..1.0`, and `heading` is uppercase `N`/`E`/`S`/`W`.
- **Wall-safe:** fire cells on walls or off the grid are dropped.
- **Consistent status:** `status == "FIRE"` always comes with a non-empty `fire_cells`.
- **Never raises:** `None` or malformed frames return the safe default. When the robot isn't detected it reports `{"detected": False, "row": 0, "col": 0, "heading": "N"}`.

The grid size and walls come from `shared/config.json`. Both `{"grid": {"size", "walls"}}` and the repo's `grid_rows`/`grid_cols`/`walls` layout are supported.

**Camera assumption:** the frame shows exactly the mall floor plan, cropped or warped to the model, and the image is split evenly into the grid.

## How Member 2 calls it
```python
import cv2
from vision.detector import get_vision_state

cap = cv2.VideoCapture(0)
while True:
    ok, frame = cap.read()
    state = get_vision_state(frame if ok else None)
    # ... plan on state["fire_cells"] and state["robot"], write shared/state.json ...
```
Every call also writes the HUD frame to `shared/latest_frame.jpg`: atomic, throttled to 5 fps, and shown in the dashboard's camera panel. Set `VISION_EXPORT_FRAME=0` to disable it.

## Performance
Frames wider than 640 px are downscaled before processing (`VISION_MAX_WIDTH`). Masks use native OpenCV ops and
per-cell coverage is computed with exact `reduceat` sums. The HUD is only rendered when a frame is exported (max 5 fps).
Run `python tests\benchmark.py` for your machine's numbers. Reference (2-core cloud VM): **~5–8 ms per 640×480 frame
(130–190 FPS)** and **~4.5 ms per 1280×720 frame**.

## How detection works
| Stage | What it does |
|---|---|
| **YOLO** (optional) | Used when `ultralytics` is installed and weights exist at `vision/weights/fire_yolov8.pt` (or `FIRE_YOLO_WEIGHTS`). Each `fire`/`smoke` box center becomes a cell. |
| **OpenCV fallback** | Flame-hue and saturation pixels that sit next to a bright, near-white flame core. This rejects red clothing, faces, yellow signs and white paper. Smoke = low-saturation gray pixels that changed against a running background. |
| **Temporal voting** | A cell is reported only after N consecutive frames (default 2) to suppress flicker. |
| **Robot pose** | ArUco marker id 0 (`DICT_4X4_50`). The marker center gives the cell, and the marker's top edge is the robot's front. |

Known limitation of the OpenCV fallback: a static orange object with bright white highlights (e.g. an orange sign with white letters) can be flagged as fire. Use YOLO weights for the final demo if such objects are in view.

## Run the demo (from the repo root, Windows cmd)
```bat
:: camera-free: generated mall frames with flames and an ArUco robot marker
python vision\run_demo.py --synthetic --frames 20

:: webcam with a preview window (press q to quit)
python vision\run_demo.py --source 0 --show

:: video file; also feed the dashboard directly without Member 2 (legacy live_state.json, max 4 writes/s)
python vision\run_demo.py --source data\fire_test.mp4 --publish --publish-hz 4 --quiet
```
Each frame prints one JSON line. The first line (stderr) shows the active backend, OpenCV version, ArUco availability and grid size.

## Use a custom YOLO fire model
1. `pip install ultralytics`
2. Copy the model to `vision\weights\fire_yolov8.pt`, or point to it: `set FIRE_YOLO_WEIGHTS=C:\models\fire.pt`
3. Class names must contain `fire` (or `flame`) and `smoke`.
4. Run `python vision\run_demo.py --synthetic --frames 1` and check that it prints `"backend": "yolo"`.

If loading or inference fails, the detector logs one warning and continues on the OpenCV fallback.

## Environment variables
| Variable | Default | Purpose |
|---|---|---|
| `VISION_VIRTUAL_ROBOT` | unset | e.g. `5,0,N`: robot pose to report when no ArUco marker is visible (camera-only demos without the robot) |
| `VISION_TEMPORAL_WINDOW` | `2` | consecutive frames needed to confirm a cell |
| `VISION_ROBOT_MARKER_ID` | `0` | ArUco id on the robot |
| `VISION_ARUCO_DICT` | `DICT_4X4_50` | ArUco dictionary |
| `VISION_EXPORT_FRAME` | `1` | `0` disables `shared/latest_frame.jpg` |
| `VISION_MAX_WIDTH` | `640` | processing width (larger frames are downscaled) |
| `FIRE_YOLO_WEIGHTS` | `vision/weights/fire_yolov8.pt` | YOLO model path |

```bat
set VISION_VIRTUAL_ROBOT=5,0,N
python vision\run_demo.py --source 0
```

## Tests
```bat
python tests\test_vision_detector.py
```
16 tests cover: `None` frames, a dark frame, a flame on a free cell, a flame on a wall, the virtual robot, temporal
voting, ArUco in all four headings, malformed inputs, the dashboard contract, the YOLO path (with a fake model), a
Member-2-formatted config, 1080p downscaling, real-time speed and atomic frame export.

## Files
```
vision/
  detector.py     get_vision_state(), reset_detector(), annotate(), export_frame(), to_live_vision_state()
  synthetic.py    generated top-down frames (floor plan, flames, smoke, ArUco robot)
  run_demo.py     CLI demo (webcam / video / synthetic)
  weights/        optional YOLO model (fire_yolov8.pt)
```
