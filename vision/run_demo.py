"""
Standalone vision demo: runs get_vision_state() on a webcam, a video file or
synthetic frames, prints one JSON state per frame and updates
shared/latest_frame.jpg so the dashboard camera panel shows the HUD feed.

Examples (run from the repo root):
    python vision/run_demo.py --synthetic --frames 20
    python vision/run_demo.py --source 0 --show
    python vision/run_demo.py --source data\\fire_test.mp4 --publish
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402

from shared.schemas import read_live_state, write_live_state  # noqa: E402
from vision import detector  # noqa: E402
from vision.synthetic import make_frame  # noqa: E402

LIVE_STATE = ROOT / "shared" / "live_state.json"


def synthetic_frames():
    """A food-court fire that spreads, with the robot driving toward it."""
    route = [(2, 2, "S"), (3, 2, "S"), (3, 2, "E"), (3, 3, "E"), (3, 3, "S")]
    i = 0
    while True:
        fires = [(4, 3)] + ([(4, 4)] if i >= 6 else [])
        smoke = [(3, 4)] if i >= 3 else []
        yield make_frame(fire_cells=fires, smoke_cells=smoke, robot=route[min(i // 4, len(route) - 1)],
                         flicker=(i % 3) - 1)
        i += 1


def camera_frames(source: str):
    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        sys.exit(f"ERROR: cannot open video source {source!r}")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame
    finally:
        cap.release()


def main() -> int:
    ap = argparse.ArgumentParser(description="Member 1 vision demo")
    ap.add_argument("--source", default="0", help="webcam index (0) or path to a video file")
    ap.add_argument("--synthetic", action="store_true", help="use generated frames instead of a camera")
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (0 = run until the source ends)")
    ap.add_argument("--fps", type=float, default=5.0, help="processing rate limit")
    ap.add_argument("--temporal-window", type=int, default=None, help="consecutive frames to confirm a cell")
    ap.add_argument("--show", action="store_true", help="open a preview window (needs opencv-python, not headless)")
    ap.add_argument("--publish", action="store_true",
                    help="also write the legacy shared/live_state.json 'vision' key (dashboard without Member 2)")
    ap.add_argument("--publish-hz", type=float, default=4.0,
                    help="max live_state.json writes per second with --publish (default 4)")
    ap.add_argument("--no-export", action="store_true", help="do not write shared/latest_frame.jpg")
    ap.add_argument("--quiet", action="store_true", help="print a JSON line only when the state changes")
    args = ap.parse_args()

    if args.no_export:
        os.environ["VISION_EXPORT_FRAME"] = "0"
    detector.reset_detector(temporal_window=args.temporal_window)
    print("# vision:", json.dumps(detector.detector_info()), file=sys.stderr)

    frames = synthetic_frames() if args.synthetic else camera_frames(args.source)
    period = 1.0 / max(args.fps, 0.1)
    publish_period = 1.0 / max(args.publish_hz, 0.1)
    last_publish, last_line = 0.0, None
    count = 0
    try:
        for frame in frames:
            t0 = time.time()
            state = detector.get_vision_state(frame)
            line = json.dumps(state)
            signature = (state["status"], [(f["row"], f["col"]) for f in state["fire_cells"]], state["robot"])
            if not args.quiet or signature != last_line:      # --quiet ignores confidence jitter
                print(line, flush=True)
            last_line = signature
            if args.publish and t0 - last_publish >= publish_period:   # throttled disk writes
                live = read_live_state(str(LIVE_STATE)) or {}
                live["vision"] = detector.to_live_vision_state(state)
                write_live_state(str(LIVE_STATE), live)
                last_publish = t0
            if args.show:
                hud = detector.get_last_annotated_frame()
                cv2.imshow("CAM-01 vision demo (q to quit)", hud if hud is not None else frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            count += 1
            if args.frames and count >= args.frames:
                break
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        if args.show:
            cv2.destroyAllWindows()
    print(f"# processed {count} frame(s)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
