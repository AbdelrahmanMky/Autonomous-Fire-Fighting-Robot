"""
Software-only robot pose for camera demos without hardware (--mock-bt + VISION_VIRTUAL_ROBOT).

The real webcam still provides fire/smoke cells. The robot itself is virtual: it starts at
VISION_VIRTUAL_ROBOT and moves one cell / turns 90 degrees each time the mock Arduino accepts
an F / L / R command. It implements bluetooth.mock_arduino.WorldHook (apply / flame_ahead), so
main.py only has to hand it to MockArduinoTransport. vision/detector.py reports its pose as the
robot pose, which keeps the controller's expected and observed poses in step (no POSE_MISMATCH).

Never used with --real-bt: there the robot pose comes from ArUco only.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Literal

HEADINGS = ("N", "E", "S", "W")                       # clockwise
STEP = {"N": (-1, 0), "E": (0, 1), "S": (1, 0), "W": (0, -1)}
Cell = tuple[int, int]


class VirtualRobot:
    """Virtual robot pose driven by acknowledged mock Bluetooth commands."""

    def __init__(self, row: int, col: int, heading: str,
                 is_free: Callable[[Cell], bool], fire_cells: Callable[[], set[Cell]]) -> None:
        self.row, self.col, self.heading = int(row), int(col), heading.upper()
        self._is_free = is_free          # grid bounds + walls (shared/config.json)
        self._fire_cells = fire_cells    # latest fire cells seen by the webcam

    def pose(self) -> dict:
        return {"detected": True, "row": self.row, "col": self.col, "heading": self.heading}

    def ahead(self) -> Cell:
        dr, dc = STEP[self.heading]
        return self.row + dr, self.col + dc

    def apply(self, cmd: str) -> Literal["OK", "OBSTACLE"]:
        """Move/turn for F/L/R. A wall, the grid edge or a live fire cell ahead reports an obstacle."""
        if cmd == "F":
            nxt = self.ahead()
            if not self._is_free(nxt) or nxt in self._fire_cells():
                return "OBSTACLE"
            self.row, self.col = nxt
        elif cmd in ("L", "R"):
            i = HEADINGS.index(self.heading)
            self.heading = HEADINGS[(i + (1 if cmd == "R" else -1)) % 4]
        return "OK"

    def flame_ahead(self) -> bool:
        """IR flame sensor stand-in: True when the nozzle faces a live-detected fire cell."""
        return self.ahead() in self._fire_cells()
