"""
Synthetic top-down mall frames for camera-free demos and unit tests.

make_frame() draws the floor plan from shared/config.json (walls in gray),
optional flames in chosen cells (orange/yellow body with a near-white core),
an optional gray smoke patch, and optional ArUco robot marker whose top edge
points in the robot's heading.
"""

from __future__ import annotations

import os
from collections.abc import Iterable

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

from vision.detector import _load_grid

Cell = tuple[int, int]
FLOOR = (30, 25, 22)      # BGR, dark
WALL = (62, 62, 62)


def _marker(side: int, heading: str, marker_id: int) -> np.ndarray | None:
    if cv2 is None or not hasattr(cv2, "aruco"):
        return None
    name = os.environ.get("VISION_ARUCO_DICT", "DICT_4X4_50")
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
    if hasattr(cv2.aruco, "generateImageMarker"):
        img = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
    else:
        img = cv2.aruco.drawMarker(dictionary, marker_id, side)
    k = {"N": 0, "E": -1, "S": 2, "W": 1}[heading]       # np.rot90: k=-1 is clockwise
    return np.rot90(img, k=k).copy()


def make_frame(fire_cells: Iterable[Cell] = (), robot: tuple[int, int, str] | None = None,
               smoke_cells: Iterable[Cell] = (), size_px: int = 600, flicker: float = 0.0,
               marker_id: int = 0) -> np.ndarray:
    g = _load_grid()
    rows, cols = g["rows"], g["cols"]
    img = np.zeros((size_px, size_px, 3), np.uint8)
    img[:] = FLOOR
    ch, cw = size_px / rows, size_px / cols
    for r in range(rows):
        for c in range(cols):
            if g["walls"][r][c]:
                img[int(r * ch):int((r + 1) * ch), int(c * cw):int((c + 1) * cw)] = WALL
    if cv2 is None:
        return img
    for r, c in smoke_cells:
        cx, cy = int((c + 0.5) * cw), int((r + 0.5) * ch)
        cv2.circle(img, (cx, cy), int(min(cw, ch) * 0.45), (150, 150, 150), -1)
    for r, c in fire_cells:
        cx, cy = int((c + 0.5) * cw), int((r + 0.55) * ch)
        s = 1.0 + 0.08 * flicker
        ax, ay = int(cw * 0.22 * s), int(ch * 0.32 * s)
        cv2.ellipse(img, (cx, cy), (ax, ay), 0, 0, 360, (0, 90, 255), -1)            # red-orange body
        cv2.ellipse(img, (cx, cy + 4), (int(ax * 0.65), int(ay * 0.65)), 0, 0, 360, (0, 190, 255), -1)  # yellow
        cv2.ellipse(img, (cx, cy + 8), (int(ax * 0.3), int(ay * 0.35)), 0, 0, 360, (235, 248, 255), -1)  # white core
    if robot is not None:
        r, c, heading = robot
        side = int(min(cw, ch) * 0.62)
        mk = _marker(side, heading.upper(), marker_id)
        if mk is not None:
            pad = max(6, side // 6)
            y0, x0 = int((r + 0.5) * ch - side / 2), int((c + 0.5) * cw - side / 2)
            cv2.rectangle(img, (x0 - pad, y0 - pad), (x0 + side + pad, y0 + side + pad), (255, 255, 255), -1)
            img[y0:y0 + side, x0:x0 + side] = cv2.cvtColor(mk, cv2.COLOR_GRAY2BGR)
    return img
