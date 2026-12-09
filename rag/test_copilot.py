"""Quick self-check for the RAG co-pilot.  Run:  python rag/test_copilot.py"""

import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
# The expected cells/severities below are for the walled demo map fixture.
os.environ.setdefault("MALL_CONFIG_PATH", str(ROOT / "tests" / "fixtures" / "demo_map_config.json"))

from rag import copilot  # noqa: E402
from shared.schemas import EmergencyPlan  # noqa: E402

PLAN_KEYS = set(EmergencyPlan.__annotations__) | {"retrieved_sources", "engine_mode"}

t0 = time.time()
kb = copilot.get_kb()
print(f"Indexed {len(kb.chunks)} SOP sections in {time.time() - t0:.3f}s")

cases = [
    ("food_court", True, [[4, 3], [4, 4]], "SOP-03", "HIGH"),
    ("electrical_room", False, [[0, 4], [0, 5]], "SOP-02", "CRITICAL"),
]
for zone, water, cells, sop, sev in cases:
    plan = copilot.get_emergency_plan(zone, "FIRE", water, cells)
    assert set(plan) >= PLAN_KEYS, f"missing keys: {PLAN_KEYS - set(plan)}"
    assert plan["water_allowed"] is water
    assert plan["severity"] == sev, plan["severity"]
    assert sop in plan["retrieved_sources"]
    assert plan["nearest_exits"] and plan["evacuation_steps"]
    if not water:
        assert "water" in plan["safety_warning"].lower()
    print(f"[OK] get_emergency_plan({zone}) -> {plan['severity']}, "
          f"exits={plan['nearest_exits']}, sources={plan['retrieved_sources']}, {plan['engine_mode']}")

    ans = copilot.ask_sop_copilot(f"Can we spray water in the {zone.replace('_', ' ')}?",
                                  {"zone": zone, "status": "FIRE", "water_allowed": water})
    assert ans["answer"] and ans["sources"], ans
    print(f"[OK] ask_sop_copilot({zone}) -> sources={ans['sources']}")

    vision = {"timestamp": time.time(), "status": "FIRE", "confidence": 0.93,
              "fire_cells": [{"row": r, "col": c, "conf": 0.9} for r, c in cells],
              "robot": {"detected": True, "row": 2, "col": 2, "heading": "S"}}
    nav = {"action_state": "EXTINGUISHING" if water else "SAFETY_HOLD", "selected_fire_zone": zone,
           "next_command": "W" if water else "S", "water_allowed": water, "priority_score": 7.1,
           "target_standoff_cell": [3, 3], "reason": "test"}
    report = copilot.generate_incident_report(vision, nav, plan)
    assert report.startswith("# Fire Incident Report") and "SOP-07" in report
    print(f"[OK] generate_incident_report({zone}) -> {len(report.splitlines())} lines")

smoke = copilot.get_emergency_plan("food_court", "SMOKE", True)
assert smoke["severity"] == "MEDIUM" and smoke["retrieved_sources"][0] == "SOP-01"
off = copilot.ask_sop_copilot("How do I bake a cake?")
assert off["sources"] == []
print("[OK] smoke pre-alert and off-topic questions")
print("All co-pilot checks passed.")
