"""
Standalone simulation engine for demo & testing (no hardware, no camera).

    MallMap        - grid, walls, zones, BFS and the decision planner
                     (also used by Live Mode when Member 2 sends no decision)
    MallSimulator  - fire/smoke state + a virtual robot that executes
                     F/L/R/S/W/X commands step by step

Run `python dashboard/simulator.py` for a quick text demo.
"""

from __future__ import annotations

import sys
import time
from collections import deque
from pathlib import Path
from typing import ClassVar

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from shared.dashboard_config import config_path, normalize_config, zone_label  # noqa: E402
from shared.dashboard_config import load_config as _load_shared_config  # noqa: E402
from shared.schemas import (  # noqa: E402
    NavigationDecision,
    VisionState,
    idle_navigation_decision,
)

CONFIG_PATH = config_path()

Pos = tuple[int, int]

HEADINGS = ["N", "E", "S", "W"]  # clockwise order
DELTA = {"N": (-1, 0), "E": (0, 1), "S": (1, 0), "W": (0, -1)}

# Priority formula weights
W_ZONE, W_CLUSTER, W_DIST = 2.0, 1.0, 0.3


def load_config(path: Path | None = None) -> dict:
    """Normalized shared/config.json (Member 2 grid/zones schema or legacy layout)."""
    return _load_shared_config(path)


class MallMap:
    """Static map knowledge + stateless planner."""

    def __init__(self, config: dict):
        if "default_zone" not in config:            # raw dict passed in -> normalize it
            config = normalize_config(config)
        self.config = config
        self.rows = config["rows"]
        self.cols = config["cols"]
        self.walls = config["walls"]
        self.zones = config["zones"]
        self.default_zone = config["default_zone"]
        self.zone_of: dict[Pos, str] = {}
        for r in range(self.rows):
            for c in range(self.cols):
                if not self.walls[r][c]:
                    self.zone_of[(r, c)] = self.default_zone
        for name, z in self.zones.items():
            if z["cells"] != "default":
                for r, c in z["cells"]:
                    self.zone_of[(r, c)] = name

    # ---------------- basic helpers ----------------
    def in_bounds(self, p: Pos) -> bool:
        return 0 <= p[0] < self.rows and 0 <= p[1] < self.cols

    def is_free(self, p: Pos) -> bool:
        return self.in_bounds(p) and self.walls[p[0]][p[1]] == 0

    def neighbors(self, p: Pos) -> list[Pos]:
        out = []
        for dr, dc in DELTA.values():
            q = (p[0] + dr, p[1] + dc)
            if self.is_free(q):
                out.append(q)
        return out

    def zone_weight(self, p: Pos) -> float:
        return self.zones[self.zone_of[p]]["weight"]

    def zone_water(self, p: Pos) -> bool:
        return self.zones[self.zone_of[p]]["water_allowed"]

    def bfs(self, start: Pos, blocked: set[Pos]) -> dict[Pos, Pos | None]:
        """Returns parent map of every reachable cell (fire cells are blocked)."""
        parent: dict[Pos, Pos | None] = {start: None}
        q = deque([start])
        while q:
            cur = q.popleft()
            for nxt in self.neighbors(cur):
                if nxt not in parent and nxt not in blocked:
                    parent[nxt] = cur
                    q.append(nxt)
        return parent

    @staticmethod
    def build_path(parent: dict[Pos, Pos | None], goal: Pos) -> list[Pos]:
        path = []
        cur: Pos | None = goal
        while cur is not None:
            path.append(cur)
            cur = parent[cur]
        return path[::-1]

    def clusters(self, fires: set[Pos]) -> list[list[Pos]]:
        """4-connected groups of adjacent fire cells."""
        seen: set[Pos] = set()
        groups = []
        for f in sorted(fires):
            if f in seen:
                continue
            group, q = [], deque([f])
            seen.add(f)
            while q:
                cur = q.popleft()
                group.append(cur)
                for n in self.neighbors(cur):
                    if n in fires and n not in seen:
                        seen.add(n)
                        q.append(n)
            groups.append(sorted(group))
        return groups

    @staticmethod
    def turn_toward(heading: str, want: str) -> str:
        diff = (HEADINGS.index(want) - HEADINGS.index(heading)) % 4
        if diff == 0:
            return "F"
        return "L" if diff == 3 else "R"

    # ---------------- the planner ----------------
    def decide(
        self, fires: set[Pos], robot: Pos, heading: str, pump_on: bool = False
    ) -> NavigationDecision:
        # Pump must be switched off before anything else once it no longer faces fire.
        dr, dc = DELTA[heading]
        facing = (robot[0] + dr, robot[1] + dc)
        if pump_on and facing not in fires:
            d = idle_navigation_decision("Target cell extinguished - water pump OFF")
            d["action_state"] = "EXTINGUISHING"
            d["next_command"] = "X"
            return d

        if not fires:
            return idle_navigation_decision("No fire detected - robot idle at position")

        parent = self.bfs(robot, blocked=fires)
        candidates = []
        for cluster in self.clusters(fires):
            # Zone = highest-weight cell; ties prefer the no-water zone (safer).
            key_cell = max(cluster, key=lambda p: (self.zone_weight(p), not self.zone_water(p)))
            zone = self.zone_of[key_cell]
            water_ok = all(self.zone_water(p) for p in cluster)

            standoffs = {
                n for f in cluster for n in self.neighbors(f) if n not in fires
            }
            reachable = [s for s in standoffs if s in parent]
            if reachable:
                standoff = min(reachable, key=lambda s: (len(self.build_path(parent, s)), s))
                dist = len(self.build_path(parent, standoff)) - 1
            else:
                standoff, dist = None, None

            score = W_ZONE * self.zones[zone]["weight"] + W_CLUSTER * len(cluster)
            if dist is not None:
                score -= W_DIST * dist
            candidates.append(
                {
                    "cluster": cluster,
                    "zone": zone,
                    "water": water_ok,
                    "standoff": standoff,
                    "dist": dist,
                    "score": round(score, 2),
                }
            )

        reachable_c = [c for c in candidates if c["standoff"] is not None]
        if not reachable_c:
            best = max(candidates, key=lambda c: c["score"])
            return {
                "action_state": "BLOCKED",
                "selected_fire_zone": best["zone"],
                "fire_cluster_cells": [list(p) for p in best["cluster"]],
                "target_standoff_cell": None,
                "priority_score": best["score"],
                "water_allowed": best["water"],
                "path": [],
                "next_command": "S",
                "reason": "No safe reachable standoff cell next to any fire - path blocked",
            }

        best = max(reachable_c, key=lambda c: (c["score"], -c["dist"]))
        path = self.build_path(parent, best["standoff"])
        base = {
            "selected_fire_zone": best["zone"],
            "fire_cluster_cells": [list(p) for p in best["cluster"]],
            "target_standoff_cell": list(best["standoff"]),
            "priority_score": best["score"],
            "water_allowed": best["water"],
            "path": [list(p) for p in path],
        }
        zname = zone_label(best["zone"])

        # ---- SAFETY GATE ----
        if not best["water"]:
            return {
                **base,
                "action_state": "SAFETY_HOLD",
                "next_command": "S",
                "reason": f"SAFETY GATE: fire in {zname} - water forbidden (electrical hazard). "
                "Holding; dispatch CO2 team and cut power.",
            }

        # Arrived at standoff: face an adjacent fire cell, then spray.
        if robot == best["standoff"]:
            adj = [f for f in best["cluster"] if abs(f[0] - robot[0]) + abs(f[1] - robot[1]) == 1]
            target = adj[0]
            want = next(h for h, (a, b) in DELTA.items() if (robot[0] + a, robot[1] + b) == target)
            if want == heading:
                return {**base, "action_state": "EXTINGUISHING", "next_command": "W",
                        "reason": f"Spraying water on {list(target)} in {zname}"}
            return {**base, "action_state": "EXTINGUISHING",
                    "next_command": self.turn_toward(heading, want),
                    "reason": f"At standoff - rotating to face fire at {list(target)}"}

        # Navigate along BFS path.
        nxt = path[1]
        want = next(h for h, (a, b) in DELTA.items() if (robot[0] + a, robot[1] + b) == nxt)
        return {**base, "action_state": "NAVIGATING",
                "next_command": self.turn_toward(heading, want),
                "reason": f"Heading to standoff {list(best['standoff'])} for {zname} fire "
                f"({len(best['cluster'])} cell(s), {best['dist']} steps away)"}


class MallSimulator:
    """Mutable world: hazards + virtual robot."""

    def __init__(self, config: dict | None = None):
        self.config = config or load_config()
        self.map = MallMap(self.config)
        self.reset()

    # ---------------- state management ----------------
    def reset(self) -> None:
        start = self.config.get("robot_start", {"row": 0, "col": 0, "heading": "E"})
        self.robot: Pos = (start["row"], start["col"])
        self.heading: str = start["heading"]
        self.pump_on = False
        self.hazards: dict[Pos, str] = {}  # cell -> "FIRE" | "SMOKE"
        self.tick = 0
        self.log: list[dict] = []
        self.decision: NavigationDecision = self.map.decide(set(), self.robot, self.heading)

    def set_hazard(self, cells: list[Pos], kind: str) -> list[str]:
        """kind: 'FIRE', 'SMOKE' or 'CLEAR'. Returns a list of warnings."""
        warnings = []
        for p in cells:
            p = tuple(p)
            if not self.map.is_free(p):
                warnings.append(f"{list(p)} is a wall - skipped")
            elif kind == "CLEAR":
                self.hazards.pop(p, None)
            elif kind == "FIRE" and p == self.robot:
                warnings.append(f"{list(p)} is the robot's cell - skipped")
            else:
                self.hazards[p] = kind
        self.refresh()
        return warnings

    @property
    def fires(self) -> set[Pos]:
        return {p for p, k in self.hazards.items() if k == "FIRE"}

    @property
    def smoke(self) -> set[Pos]:
        return {p for p, k in self.hazards.items() if k == "SMOKE"}

    def refresh(self) -> NavigationDecision:
        self.decision = self.map.decide(self.fires, self.robot, self.heading, self.pump_on)
        return self.decision

    # ---------------- execution ----------------
    def step(self) -> NavigationDecision:
        """Execute the current decision's command, then re-plan."""
        d = self.refresh()
        cmd = d["next_command"]
        if cmd == "F":
            dr, dc = DELTA[self.heading]
            nxt = (self.robot[0] + dr, self.robot[1] + dc)
            if self.map.is_free(nxt) and nxt not in self.fires:  # never drive into fire
                self.robot = nxt
        elif cmd in ("L", "R"):
            i = HEADINGS.index(self.heading)
            self.heading = HEADINGS[(i + (1 if cmd == "R" else -1)) % 4]
        elif cmd == "W":
            self.pump_on = True
            dr, dc = DELTA[self.heading]
            target = (self.robot[0] + dr, self.robot[1] + dc)
            if self.hazards.get(target) == "FIRE":
                del self.hazards[target]  # one spray extinguishes one cell
        elif cmd == "X":
            self.pump_on = False

        self.tick += 1
        self.log.append({"tick": self.tick, "cmd": cmd, "state": d["action_state"],
                         "reason": d["reason"]})
        self.log = self.log[-200:]
        return self.refresh()

    def is_settled(self) -> bool:
        """True when there's nothing more to do automatically."""
        return self.decision["next_command"] == "S"

    # ---------------- contract outputs ----------------
    def vision_state(self) -> VisionState:
        fires = sorted(self.fires)
        status = "FIRE" if fires else ("SMOKE" if self.smoke else "SAFE")
        return {
            "timestamp": time.time(),
            "status": status,
            "confidence": 0.95 if status != "SAFE" else 0.99,
            "fire_cells": [{"row": r, "col": c, "conf": 0.93} for r, c in fires],
            "robot": {"detected": True, "row": self.robot[0], "col": self.robot[1],
                      "heading": self.heading},
        }

    # ---------------- scenarios ----------------
    SCENARIOS: ClassVar[dict[str, dict[str, list[tuple[int, int]]]]] = {
        "Normal Mall": {"FIRE": [], "SMOKE": []},
        "Food Court Fire": {"FIRE": [(4, 3), (4, 4)], "SMOKE": [(3, 3)]},
        "Electrical Room Fire - Safety Gate": {"FIRE": [(0, 4), (0, 5)], "SMOKE": [(1, 4)]},
        "Dual Fire Priority Test": {"FIRE": [(0, 0), (0, 1), (4, 4)], "SMOKE": [(3, 3)]},
    }

    # Scenario cells are resolved from the active config's zones, so "Food Court Fire" burns in
    # the food court on any map (ours or Member 2's). SCENARIOS above is the fallback layout.
    SCENARIO_ZONES: ClassVar[dict[str, tuple[str, ...]]] = {
        "Food Court Fire": ("food_court",),
        "Electrical Room Fire - Safety Gate": ("electrical_room",),
        "Dual Fire Priority Test": ("__corridor__", "food_court"),
    }

    def _zone_cells(self, zone: str) -> list[Pos]:
        if zone == "__corridor__":
            return sorted(p for p, z in self.map.zone_of.items() if z == self.map.default_zone)
        cells = self.map.zones.get(zone, {}).get("cells")
        return [tuple(c) for c in cells] if isinstance(cells, list) else []

    def _smoke_near(self, fires: list[Pos]) -> list[Pos]:
        for r, c in fires:
            for dr, dc in (DELTA["N"], DELTA["W"], DELTA["E"], DELTA["S"]):
                q = (r + dr, c + dc)
                if self.map.is_free(q) and q not in fires and q != self.robot:
                    return [q]
        return []

    def scenario_cells(self, name: str) -> dict[str, list[Pos]]:
        """{"FIRE": [...], "SMOKE": [...]} for a scenario on the active map."""
        static = self.SCENARIOS[name]
        zones = self.SCENARIO_ZONES.get(name)
        if not zones:
            return {"FIRE": list(static["FIRE"]), "SMOKE": list(static["SMOKE"])}
        fire: list[Pos] = []
        smoke: list[Pos] = []
        for zone in zones:
            cells = [p for p in self._zone_cells(zone) if self.map.is_free(p) and p != self.robot]
            if zone == "__corridor__":
                picked = cells[:2]
            elif name == "Dual Fire Priority Test":
                picked = cells[-1:]
                smoke = self._smoke_near(cells[:2])
            else:
                picked = cells[:2]
                smoke = self._smoke_near(picked)
            fire += [p for p in picked if p not in fire]
        if not fire:                                  # zone missing on this map: use the fixed layout
            return {"FIRE": list(static["FIRE"]), "SMOKE": list(static["SMOKE"])}
        return {"FIRE": fire, "SMOKE": [p for p in smoke if p not in fire]}

    def load_scenario(self, name: str) -> None:
        self.reset()
        sc = self.scenario_cells(name)
        self.set_hazard(sc["SMOKE"], "SMOKE")
        self.set_hazard(sc["FIRE"], "FIRE")


if __name__ == "__main__":
    sim = MallSimulator()
    for name in MallSimulator.SCENARIOS:
        sim.load_scenario(name)
        print(f"\n=== {name} ===")
        print("Decision:", sim.decision["action_state"], sim.decision["next_command"],
              "| zone:", sim.decision["selected_fire_zone"],
              "| score:", sim.decision["priority_score"])
        for _ in range(60):
            if sim.is_settled():
                break
            sim.step()
        print("Commands:", "".join(e["cmd"] for e in sim.log) or "(none)")
        print("Final:", sim.decision["action_state"], "| fires left:", sorted(sim.fires),
              "| robot:", sim.robot, sim.heading)
