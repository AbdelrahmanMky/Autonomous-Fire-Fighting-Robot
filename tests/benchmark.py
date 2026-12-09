"""
Latency benchmark for the real-time hot paths (CPU only).

    python tests/benchmark.py              print the table
    python tests/benchmark.py --assert     also fail (exit 1) if a path exceeds its real-time budget

Budgets are generous on purpose (laptop CPU, Windows): they catch regressions such as
an accidental O(n^2) loop or full-resolution processing, not small machine differences.
"""

from __future__ import annotations

import json
import os
import statistics
import sys
import tempfile
import time
from pathlib import Path

os.environ.setdefault("VISION_EXPORT_FRAME", "0")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "dashboard"))

import cv2  # noqa: E402

from live_feed import load_live_state  # noqa: E402
from rag import copilot  # noqa: E402
from shared.schemas import write_live_state  # noqa: E402
from simulator import MallMap, MallSimulator, load_config  # noqa: E402
from vision import detector  # noqa: E402
from vision.synthetic import make_frame  # noqa: E402

# name -> budget in ms (mean)
BUDGETS_MS = {
    "vision 640x480": 40.0,
    "vision 1280x720": 60.0,
    "simulator step": 5.0,
    "RAG plan (uncached)": 30.0,
    "RAG plan (cached)": 2.0,
    "RAG Q&A retrieval": 30.0,
    "live_feed schema_v1": 10.0,
}


def timeit(fn, repeat: int, warmup: int = 3) -> dict:
    for _ in range(warmup):
        fn()
    samples = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        fn()
        samples.append((time.perf_counter() - t0) * 1000.0)
    return {"mean": statistics.mean(samples), "p95": sorted(samples)[int(0.95 * (len(samples) - 1))]}


def run_benchmarks(repeat: int = 50) -> dict:
    results = {}

    # 1) vision: realistic camera sizes, fire + ArUco robot in view
    base = make_frame(fire_cells=[(4, 3), (4, 4)], robot=(2, 2, "S"), size_px=720)
    for label, (w, h) in (("vision 640x480", (640, 480)), ("vision 1280x720", (1280, 720))):
        frame = cv2.resize(base, (w, h))
        detector.reset_detector(temporal_window=2)
        results[label] = timeit(lambda f=frame: detector.get_vision_state(f), repeat)

    # 2) simulator: one decision + command (BFS + priority + safety gate)
    sim = MallSimulator()

    def sim_step():
        if sim.is_settled():
            sim.load_scenario("Dual Fire Priority Test")
        sim.step()
    sim.load_scenario("Dual Fire Priority Test")
    results["simulator step"] = timeit(sim_step, repeat * 4)

    # 3) offline RAG
    copilot.set_api_key("")
    copilot.get_kb()

    def plan_uncached():
        copilot._plan_cache.clear()
        copilot.get_emergency_plan("electrical_room", "FIRE", False, [[0, 4], [0, 5]])
    results["RAG plan (uncached)"] = timeit(plan_uncached, repeat)
    results["RAG plan (cached)"] = timeit(
        lambda: copilot.get_emergency_plan("food_court", "FIRE", True, [[4, 3]]), repeat)

    def ask_uncached():
        copilot._qa_cache.clear()
        copilot.ask_sop_copilot("Can we spray water in the electrical room?")
    results["RAG Q&A retrieval"] = timeit(ask_uncached, repeat)

    # 4) live feed: discover + read + adapt a full schema_v1 state.json
    mall = MallMap(load_config())
    with tempfile.TemporaryDirectory() as d:
        cluster = {"id": 1, "cells": [[4, 3], [4, 4]], "size": 2, "zone": "food_court", "water_allowed": True}
        write_live_state(str(Path(d) / "state.json"), {
            "schema_version": "schema_v1", "timestamp": time.time(), "action_state": "NAVIGATING",
            "selected_fire_zone": "food_court", "selected_fire_cluster": cluster, "fire_clusters": [cluster],
            "target_standoff_cell": [3, 3], "path": [[2, 2], [3, 2], [3, 3]], "next_command": "F",
            "commands_queue": ["F", "L", "F"], "water_allowed": True, "priority_score": 6.4,
            "robot_position": [2, 2], "robot_heading": "S", "last_ack": "K", "flame_confirmed": False,
            "pump_on": False, "bluetooth_connected": True, "obstacle_detected": False, "error_code": None,
            "error_message": None, "warnings": [], "command_log": ["F ok"] * 50})
        results["live_feed schema_v1"] = timeit(lambda: load_live_state(Path(d), mall), repeat * 2)
    return results


def main() -> int:
    check = "--assert" in sys.argv
    results = run_benchmarks()
    info = detector.detector_info()
    print(f"OpenCV {info['opencv']} · vision backend {info['backend']} · Python {sys.version.split()[0]}")
    print(f"{'path':24} {'mean ms':>9} {'p95 ms':>9} {'per sec':>9} {'budget':>8}  result")
    failed = 0
    for name, r in results.items():
        ok = r["mean"] <= BUDGETS_MS[name]
        failed += not ok
        print(f"{name:24} {r['mean']:9.2f} {r['p95']:9.2f} {1000.0 / max(r['mean'], 1e-6):9.0f} "
              f"{BUDGETS_MS[name]:8.0f}  {'OK' if ok else 'SLOW'}")
    if "--json" in sys.argv:
        print(json.dumps({k: round(v["mean"], 3) for k, v in results.items()}))
    return 1 if (check and failed) else 0


if __name__ == "__main__":
    sys.exit(main())
