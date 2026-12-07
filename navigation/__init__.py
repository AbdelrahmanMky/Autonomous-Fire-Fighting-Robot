"""Navigation package public API (`compute_decision`).

This package stays free of serial I/O and runtime file writes.
"""

from __future__ import annotations

from navigation.planner import compute_decision

__all__ = ["compute_decision"]
