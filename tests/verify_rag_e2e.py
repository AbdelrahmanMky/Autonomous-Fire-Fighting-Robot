"""
End-to-end verification of the RAG co-pilot + dashboard UI.

    python tests/verify_rag_e2e.py

a) Retrieval & emergency plans for every zone + SMOKE
b) Q&A grounding (4 distinct questions) + incident report Markdown
c) No raw-HTML leak: every HTML block in dashboard/app.py renders as one line
d) Real Streamlit UI test (streamlit.testing.v1.AppTest): type + Ask, Quick Question,
   empty-Ask default, persistence across robot steps, all zones render, no exceptions
e) Contract consistency (config <-> schemas <-> simulator <-> co-pilot) and
   Live Mode hardening (malformed live_state.json never crashes; atomic writers)
f) Member 2 schema_v1 live feed (shared/state.json): all action states, null keys,
   telemetry, file discovery, co-pilot NO WATER trigger, and a software pipeline
   Vision (vision/detector.py) -> Member 2-style planner -> state.json -> dashboard
g) Config compatibility (demo map fixture, Member 2's real shared/config.json, format variants) and
   real-time performance budgets (tests/benchmark.py)
"""

import ast
import os
import re
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

# Checks (a)-(f) assert exact cells, exits and SOP routing on the walled demo map, so they pin that
# fixture. Check (g) also runs the full smoke test on Member 2's real shared/config.json.
os.environ.setdefault("MALL_CONFIG_PATH", str(ROOT / "tests" / "fixtures" / "demo_map_config.json"))

from rag import copilot  # noqa: E402

APP = ROOT / "dashboard" / "app.py"
SOP_RE = re.compile(r"^SOP-\d{2}$")
results = {}


def header(title):
    print("\n" + "=" * 78 + f"\n{title}\n" + "=" * 78)


def check(name, fn):
    try:
        fn()
        results[name] = "PASS"
    except Exception:
        results[name] = "FAIL"
        traceback.print_exc()


# ------------------------------------------------------------------ (a)
def check_a():
    header("(a) Retrieval & Emergency Plans")
    kb_ids = set(copilot.get_kb().by_id)
    cases = [
        # zone, status, water, cells, must-cite, warning keyword, severity
        ("electrical_room", "FIRE", False, [[0, 4], [0, 5]], "SOP-02", "no water", "CRITICAL"),
        ("food_court", "FIRE", True, [[4, 3], [4, 4]], "SOP-03", "cooking oil", "HIGH"),
        ("main_exit", "FIRE", True, [[5, 0], [5, 1]], "SOP-04", "escape route", "CRITICAL"),
        ("retail_corridor", "FIRE", True, [[2, 0]], "SOP-05", "contain", "HIGH"),
        ("retail_corridor", "SMOKE", True, None, "SOP-01", "smoke", "MEDIUM"),
    ]
    warnings = []
    for zone, status, water, cells, sop, kw, sev in cases:
        p = copilot.get_emergency_plan(zone, status, water, cells)
        print(f"\n--- {zone} / {status} / water_allowed={water}")
        print(f"severity : {p['severity']}   engine: {p['engine_mode']}")
        print(f"warning  : {p['safety_warning']}")
        print(f"exits    : {p['nearest_exits']}")
        print(f"sources  : {p['retrieved_sources']}")
        for i, s in enumerate(p["evacuation_steps"], 1):
            print(f"  {i}. {s}")
        assert p["evacuation_steps"] and all(s.strip() for s in p["evacuation_steps"]), "empty steps"
        assert p["nearest_exits"], "no exits"
        assert sop in p["retrieved_sources"], f"{sop} not cited"
        assert all(SOP_RE.match(s) and s in kb_ids for s in p["retrieved_sources"]), "bad citation"
        assert kw in p["safety_warning"].lower(), f"warning lacks '{kw}'"
        assert p["severity"] == sev, f"severity {p['severity']} != {sev}"
        assert p["water_allowed"] is water
        if status == "SMOKE":
            assert p["retrieved_sources"][0] == "SOP-01"
        warnings.append(p["safety_warning"])
    assert len(set(warnings)) == len(warnings), "zone warnings are not distinct"


# ------------------------------------------------------------------ (b)
def check_b():
    header("(b) Q&A Grounding + Incident Report")
    questions = [
        ("Can we spray water in the electrical room?", {"SOP-02", "SOP-06"}, "water"),
        ("Which gas valve do we cut and how do we evacuate the food court?", {"SOP-03"}, "g-2"),
        ("What do we do if the main exit is blocked?", {"SOP-04"}, "n-1"),
        ("What is the smoke pre-alert procedure?", {"SOP-01"}, "smoke"),
    ]
    answers = []
    for q, expected, kw in questions:
        r = copilot.ask_sop_copilot(q)
        print(f"\nQ: {q}\n{r['answer']}\nsources={r['sources']}  engine={r['engine_mode']}")
        assert r["answer"].strip() and r["sources"], "empty answer/sources"
        assert r["sources"][0] in expected, f"top source {r['sources'][0]} not in {expected}"
        assert kw in r["answer"].lower(), f"answer lacks '{kw}'"
        assert f"[{r['sources'][0]}]" in r["answer"], "answer has no inline citation"
        answers.append(r["answer"])
    assert len(set(answers)) == 4, "answers are not distinct"
    off = copilot.ask_sop_copilot("How do I bake a chocolate cake?")
    print(f"\nQ (off-topic): {off['answer']}  sources={off['sources']}")
    assert off["sources"] == [], "off-topic question was not rejected"

    plan = copilot.get_emergency_plan("electrical_room", "FIRE", False, [[0, 4]])
    vision = {"timestamp": time.time(), "status": "FIRE", "confidence": 0.93,
              "fire_cells": [{"row": 0, "col": 4, "conf": 0.91}],
              "robot": {"detected": True, "row": 2, "col": 2, "heading": "S"}}
    nav = {"action_state": "SAFETY_HOLD", "selected_fire_zone": "electrical_room", "next_command": "S",
           "water_allowed": False, "priority_score": 7.1, "target_standoff_cell": [1, 4],
           "reason": "SAFETY GATE"}
    md = copilot.generate_incident_report(vision, nav, plan)
    print("\n--- incident report (first 18 lines) ---")
    print("\n".join(md.splitlines()[:18]))
    lines = md.splitlines()
    assert lines[0].startswith("# Fire Incident Report")
    assert re.search(r"\*\*Generated:\*\* \d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}", md), "no timestamp"
    for sec in ("## 1. Situation", "## 2. Robot Response", "## 3. Emergency Plan", "## 4. SOP-07 Checklist"):
        assert sec in md, f"missing {sec}"
    table_rows = [ln for ln in lines if ln.startswith("|")]
    assert table_rows and all(ln.count("|") == 3 for ln in table_rows), "malformed table row"
    assert sum(ln.startswith("- [ ]") for ln in lines) == 10, "checklist incomplete"
    assert "NO — Safety Gate engaged" in md


# ------------------------------------------------------------------ (c)
def check_c():
    header("(c) No Raw HTML Leak")
    src = APP.read_text(encoding="utf-8")
    tree = ast.parse(src)
    helper = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "html_md")
    offenders = []
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "markdown"
                and any(k.arg == "unsafe_allow_html" for k in node.keywords)
                and not (helper.lineno <= node.lineno <= helper.end_lineno)):
            offenders.append(node.lineno)
    # Any markdown call outside html_md() whose text contains an HTML tag is also a leak
    # (it would render as literal "<span ...>" text).
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "markdown" and node.args
                and not (helper.lineno <= node.lineno <= helper.end_lineno)):
            seg = ast.get_source_segment(src, node.args[0]) or ""
            if re.search(r"<[a-zA-Z/]", seg) and node.lineno not in offenders:
                offenders.append(node.lineno)
    print(f"HTML markdown calls bypassing html_md(): {offenders or 'none'}")
    assert not offenders, f"HTML bypasses html_md at lines {offenders}"
    n_calls = src.count("html_md(") - 1
    print(f"HTML blocks routed through html_md(): {n_calls}")

    captured = []

    class FakeSt:
        @staticmethod
        def markdown(text, unsafe_allow_html=False):
            captured.append(text)

    ns = {"st": FakeSt}
    exec(compile(ast.Module([helper], []), "html_md", "exec"), ns)  # noqa: S102 - our own app.py helper
    ns["html_md"]('<div class="plan">\n\n        <b>x</b>\n            <ol><li>a</li></ol>\n    </div>')
    out = captured[-1]
    print(f"sample render -> {out!r}")
    assert "\n" not in out and not out.startswith(" "), "html_md output not single-line"


# ------------------------------------------------------------------ (d)
def check_d():
    header("(d) Streamlit UI End-to-End (AppTest)")
    try:
        from streamlit.testing.v1 import AppTest
    except ImportError:
        raise AssertionError("streamlit is not installed - run: pip install -r requirements.txt") from None

    def page_html(at):
        return "\n".join(m.value for m in at.markdown)

    def no_leak(at, label):
        assert not at.exception, f"{label}: exception {at.exception}"
        for m in at.markdown:
            v = m.value
            if "<" in v and ">" in v:
                assert not re.search(r"\n {4,}\S", v) and "\n\n" not in v, f"{label}: indented HTML"
        assert len(at.code) == 0, f"{label}: a code block was rendered"

    at = AppTest.from_file(str(APP), default_timeout=60)
    at.run()
    no_leak(at, "initial load")
    assert "Standby" in page_html(at) and "SOP Knowledge Base Indexed" in page_html(at)
    print("[ok] page loads, co-pilot in Standby")

    # 1) type a question + click Ask
    at.text_input(key="sop_question").input("Which gas valve do we cut in the food court?")
    next(b for b in at.button if b.label == "Ask").click()
    at.run()
    no_leak(at, "ask typed")
    qa = at.session_state["copilot_last_qa"]
    print(f"[ok] typed question -> sources={qa['sources']}\n     {qa['answer'].splitlines()[1]}")
    assert qa["sources"][0] == "SOP-03" and "G-2" in qa["answer"]
    assert "[SOP-03]" in page_html(at) and "Cut gas line valve G-2" in page_html(at)

    # 2) empty box + Ask -> default question
    at.text_input(key="sop_question").input("")
    next(b for b in at.button if b.label == "Ask").click()
    at.run()
    qa = at.session_state["copilot_last_qa"]
    print(f"[ok] empty Ask -> '{qa['question']}' sources={qa['sources']}")
    assert qa["question"] == "Can we spray water in the electrical room?" and "SOP-02" in qa["sources"]
    assert "never spray water into the electrical room" in page_html(at)

    # 3) Quick Question button
    at.button(key="qq_2").click()
    at.run()
    no_leak(at, "quick question")
    qa = at.session_state["copilot_last_qa"]
    print(f"[ok] quick question -> sources={qa['sources']}")
    assert qa["sources"][0] == "SOP-04" and "[SOP-04]" in page_html(at)

    # 4) every zone renders cleanly + answer survives robot steps
    sim = at.session_state["sim"]
    zone_cases = [("Food Court Fire", "Food Court"), ("Electrical Room Fire - Safety Gate", "NO WATER"),
                  ("Dual Fire Priority Test", "Food Court")]
    for scenario, must_show in zone_cases:
        next(b for b in at.button if b.label == scenario).click()
        at.run()
        no_leak(at, scenario)
        assert must_show in page_html(at), f"{scenario}: '{must_show}' not rendered"
        print(f"[ok] {scenario}: plan rendered, no raw HTML")
    for kind, cells, label, must_show in [("FIRE", [(0, 0)], "Retail Corridor", "SOP-05"),
                                          ("FIRE", [(5, 0)], "Main Exit", "SOP-04"),
                                          ("SMOKE", [(3, 3)], "Smoke", "SOP-01")]:
        sim.reset()
        sim.set_hazard(cells, kind)
        at.run()
        no_leak(at, label)
        assert f"[{must_show}]" in page_html(at), f"{label}: {must_show} tag not rendered"
        print(f"[ok] {label}: plan rendered with [{must_show}], no raw HTML")

    before = at.session_state["copilot_last_qa"]["question"]
    for _ in range(3):
        next(b for b in at.button if b.label == "Step").click()
        at.run()
    assert at.session_state["copilot_last_qa"]["question"] == before
    assert "[SOP-04]" in page_html(at)
    print("[ok] Q&A answer persisted across 3 robot steps")

    # 5) sidebar: Live Mode shows ONLY live integration + co-pilot settings (no stale sim widgets)
    sim_only = set(MallSimulatorScenarios()) | {"Fire", "Smoke", "Clear", "Step", "Reset"}

    def sidebar_report(label):
        buttons = {b.label for b in at.button}
        experts = [e for e in at.expander if e.label == "AI Co-pilot Settings"]
        return buttons & sim_only, len(at.toggle), len(at.multiselect), len(experts)

    at.radio(key="mode").set_value("Live Mode")
    at.run()
    assert not at.exception, f"live mode: exception {at.exception}"
    leaked, toggles, multis, experts = sidebar_report("live")
    assert not leaked and toggles == 0 and multis == 0, f"sim controls leaked into Live Mode: {leaked}"
    assert experts == 1, f"'AI Co-pilot Settings' rendered {experts} times"
    at.button(key="qq_0").click()
    at.run()
    assert "SOP-02" in at.session_state["copilot_last_qa"]["sources"], "Q&A broken in Live Mode"
    at.run()
    assert at.session_state["copilot_last_qa"]["question"].startswith("Can we spray water")
    print("[ok] Live Mode: zero simulation widgets, one co-pilot expander, Q&A works and persists on refresh")

    at.radio(key="mode").set_value("Simulation Mode")
    at.run()
    leaked, toggles, multis, experts = sidebar_report("sim")
    assert leaked == sim_only and toggles == 1 and multis == 1 and experts == 1
    print("[ok] back to Simulation Mode: all simulation controls restored, one co-pilot expander")


def MallSimulatorScenarios():
    sys.path.insert(0, str(ROOT / "dashboard"))
    from simulator import MallSimulator
    return MallSimulator.SCENARIOS


# ------------------------------------------------------------------ (e)
def check_e():
    header("(e) Contract Consistency & Live Mode Hardening")
    import json
    import tempfile
    sys.path.insert(0, str(ROOT / "dashboard"))
    from live_feed import normalize_live_state
    from shared import schemas
    from simulator import MallMap, MallSimulator, load_config

    cfg = load_config()
    mall = MallMap(cfg)
    rows, cols = cfg["grid_rows"], cfg["grid_cols"]
    assert len(cfg["walls"]) == rows and all(len(r) == cols for r in cfg["walls"]), "walls shape != grid"
    for name, z in cfg["zones"].items():
        assert {"cells", "weight", "water_allowed"} <= set(z), f"zone {name} incomplete"
        if z["cells"] != "default":
            assert all(mall.is_free(tuple(c)) for c in z["cells"]), f"zone {name} has a wall/out-of-grid cell"
        assert name in copilot.ZONE_SECTION, f"zone {name} has no SOP section in rag/copilot.py"
        assert copilot.ZONE_SECTION[name] in copilot.get_kb().by_id, f"{name}: SOP section missing in SOP file"
    assert all(mall.is_free(tuple(c)) for c in cfg["exits"].values()), "exit on a wall"
    rs = cfg["robot_start"]
    assert mall.is_free((rs["row"], rs["col"])) and rs["heading"] in schemas.HEADING_VALUES
    free = list(mall.zone_of)
    assert len(mall.bfs(free[0], set())) == len(free), "not all corridors reachable"
    print(f"[ok] config: {rows}x{cols} grid, {len(cfg['zones'])} zones mapped to SOP sections, "
          f"{len(cfg['exits'])} exits, all {len(free)} free cells reachable")

    sim = MallSimulator(cfg)
    n = 0
    for scen in sim.SCENARIOS:
        sim.load_scenario(scen)
        for _ in range(60):
            assert not schemas.validate_navigation_decision(sim.decision), scen
            assert not schemas.validate_vision_state(sim.vision_state()), scen
            n += 1
            if sim.is_settled():
                break
            sim.step()
    print(f"[ok] simulator: {n} decisions/vision states across all scenarios match shared/schemas.py")

    good = sim.vision_state()
    malformed = [None, [], [1, 2], "x", {}, {"vision": None}, {"vision": {"status": "FIRE"}},
                 {"vision": {**good, "timestamp": "soon"}}, {"vision": {**good, "timestamp": True}},
                 {"vision": {**good, "status": "BURNING"}},
                 {"vision": {**good, "robot": {"detected": True, "row": None, "col": None, "heading": None}}},
                 {"vision": {**good, "robot": {"detected": True, "row": 2, "col": 2, "heading": "NE"}}},
                 {"vision": {**good, "fire_cells": [{"row": 9, "col": 9, "conf": 1.0}, {"row": 0, "col": 3, "conf": 1.0}]}},
                 {"vision": good, "navigation": {"next_command": "Z"}}, {"vision": good, "emergency_plan": ["x"]}]
    for raw in malformed:
        out = normalize_live_state(raw, mall)
        assert not schemas.validate_vision_state(out["vision"]), raw
        assert all(mall.is_free((f["row"], f["col"])) for f in out["vision"]["fire_cells"])
        assert out["navigation"] is None or not schemas.validate_navigation_decision(out["navigation"])
    assert normalize_live_state(None, mall)["has_vision"] is False
    ok = normalize_live_state({"vision": good}, mall)
    assert ok["has_vision"] and not ok["issues"] and not ok["stale"]
    print(f"[ok] live_feed: {len(malformed)} malformed live_state payloads normalized safely")

    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "live_state.json"
        schemas.write_live_state(str(p), {"vision": good, "navigation": sim.decision})
        assert schemas.read_live_state(str(p))["vision"]["status"] == good["status"]
        schemas.write_latest_frame(str(Path(d) / "latest_frame.jpg"), b"\xff\xd8\xff\xd9")
        assert sorted(f.name for f in Path(d).iterdir()) == ["latest_frame.jpg", "live_state.json"], "temp file leaked"
    assert schemas.read_live_state(str(ROOT / "shared" / "__no_such_file__.json")) is None
    print("[ok] write_live_state / write_latest_frame are atomic and leave no temp files")
    json.dumps(good)


# ------------------------------------------------------------------ (f)
def check_f():
    header("(f) Member 2 schema_v1 Live Feed + Vision Pipeline")
    import json
    import os
    import tempfile
    sys.path.insert(0, str(ROOT / "dashboard"))
    from live_feed import V1_ACTION_STATES, load_live_state
    from shared import schemas
    from simulator import MallMap, load_config

    mall = MallMap(load_config())
    keys = ["schema_version", "timestamp", "action_state", "selected_fire_zone", "selected_fire_cluster",
            "fire_clusters", "target_standoff_cell", "path", "next_command", "commands_queue", "water_allowed",
            "priority_score", "robot_position", "robot_heading", "last_ack", "flame_confirmed", "pump_on",
            "bluetooth_connected", "obstacle_detected", "error_code", "error_message", "warnings", "command_log"]

    def v1(**kw):
        d = {k: None for k in keys}
        d.update(schema_version="schema_v1", timestamp=time.time())
        d.update(kw)
        return d

    elec = {"id": 1, "cells": [[0, 4], [0, 5]], "size": 2, "zone": "electrical_room", "water_allowed": False}
    food = {"id": 2, "cells": [{"row": 4, "col": 3}, {"row": 4, "col": 4}], "size": 2, "zone": "food_court",
            "water_allowed": True}

    with tempfile.TemporaryDirectory() as d:
        shared = Path(d)

        def load(payload, name="state.json"):
            for f in shared.iterdir():
                f.unlink()
            if payload is not None:
                schemas.write_live_state(str(shared / name), payload)
            return load_live_state(shared, mall)

        # every key null (Member 2 before the first decision)
        out = load(v1(timestamp=None))
        assert out["source"] == "state.json" and out["schema"] == "schema_v1" and out["mission_state"] == "IDLE"
        assert not schemas.validate_vision_state(out["vision"]) and out["navigation"]["next_command"] == "S"
        print(f"[ok] all-null schema_v1 frame -> IDLE, no crash ({len(out['issues'])} info issue)")

        # every action state renders to a valid internal decision
        for st_name in V1_ACTION_STATES:
            o = load(v1(action_state=st_name, fire_clusters=[food], robot_position=[2, 2], robot_heading="S"))
            assert o["mission_state"] == st_name
            assert o["navigation"]["action_state"] in schemas.ACTION_STATES
        print(f"[ok] all {len(V1_ACTION_STATES)} schema_v1 action_state values adapt cleanly")

        # SAFETY_HOLD in the electrical room -> co-pilot NO WATER SOP
        o = load(v1(action_state="SAFETY_HOLD", selected_fire_zone="electrical_room", selected_fire_cluster=elec,
                    fire_clusters=[elec], target_standoff_cell=[1, 4], next_command="S", water_allowed=None,
                    robot_position=[1, 4], robot_heading="n", bluetooth_connected=False, last_ack="K"))
        nav = o["navigation"]
        assert nav["action_state"] == "SAFETY_HOLD" and nav["water_allowed"] is False   # config enforces no water
        assert {(f["row"], f["col"]) for f in o["vision"]["fire_cells"]} == {(0, 4), (0, 5)}   # clusters flattened
        assert o["vision"]["robot"] == {"detected": True, "row": 1, "col": 4, "heading": "N"}
        plan = copilot.get_emergency_plan(nav["selected_fire_zone"], "FIRE", nav["water_allowed"],
                                          nav["fire_cluster_cells"])
        assert plan["water_allowed"] is False and "SOP-02" in plan["retrieved_sources"]
        assert "no water" in plan["safety_warning"].lower()
        print(f"[ok] SAFETY_HOLD electrical_room -> water locked, co-pilot {plan['retrieved_sources'][:2]} NO WATER")

        # OBSTACLE_BLOCKED + telemetry + warnings + command_log
        o = load(v1(action_state="OBSTACLE_BLOCKED", selected_fire_zone="food_court", fire_clusters=[food],
                    obstacle_detected=True, last_ack="O", pump_on=False, bluetooth_connected=True,
                    robot_position={"row": 3, "col": 2}, robot_heading="E", warnings=["IR obstacle 12 cm"],
                    command_log=["F ok", {"cmd": "R", "ack": "K"}, "Z?"], commands_queue=["F", "W", "?"]))
        assert o["navigation"]["action_state"] == "BLOCKED" and o["mission_state"] == "OBSTACLE_BLOCKED"
        assert o["telemetry"] == {"bluetooth_connected": True, "pump_on": False, "flame_confirmed": None,
                                  "obstacle_detected": True, "last_ack": "O"}
        assert [e["cmd"] for e in o["command_log"]] == ["F", "R"] and o["navigation"]["commands_queue"] == ["F", "W"]
        assert o["controller_warnings"] == ["IR obstacle 12 cm"]
        print("[ok] OBSTACLE_BLOCKED -> telemetry, warnings, command_log and queue adapted")

        # COMPLETED / COMMUNICATION_ERROR / safety violation / ISO timestamp
        o = load(v1(action_state="COMPLETED", robot_position=[3, 3], robot_heading="S"))
        assert o["mission_state"] == "COMPLETED" and o["vision"]["status"] == "SAFE"
        o = load(v1(action_state="COMMUNICATION_ERROR", error_code="BT_TIMEOUT", error_message="no ACK in 2 s"))
        assert (o["error_code"], o["error_message"]) == ("BT_TIMEOUT", "no ACK in 2 s")
        o = load(v1(action_state="SPRAYING", selected_fire_zone="electrical_room", fire_clusters=[elec],
                    next_command="W", water_allowed=True, timestamp="2026-12-08T10:00:00Z"))
        assert any("SAFETY VIOLATION" in i for i in o["issues"]) and o["stale"] is True
        print("[ok] COMPLETED, COMMUNICATION_ERROR, W-in-electrical violation and ISO timestamps handled")

        # discovery: state.json wins; broken state.json falls back to live_state.json
        legacy = {"vision": {"timestamp": time.time(), "status": "SMOKE", "confidence": 0.8, "fire_cells": [],
                             "robot": {"detected": False, "row": None, "col": None, "heading": None}}}
        schemas.write_live_state(str(shared / "live_state.json"), legacy)
        schemas.write_live_state(str(shared / "state.json"), v1(action_state="COMPLETED"))
        assert load_live_state(shared, mall)["source"] == "state.json"
        (shared / "state.json").write_text("{half-written", encoding="utf-8")
        o = load_live_state(shared, mall)
        assert o["source"] == "live_state.json" and o["schema"] == "legacy" and o["vision"]["status"] == "SMOKE"
        assert any("state.json" in i for i in o["issues"])
        for f in shared.iterdir():
            f.unlink()
        o = load_live_state(shared, mall)
        assert o["source"] is None and o["has_vision"] is False
        print("[ok] discovery: state.json > live_state.json, broken file falls back, none -> AWAITING")

        # Windows file locking: reader retries on PermissionError; concurrent writer never yields a torn read
        import builtins
        import threading
        import live_feed as lf
        schemas.write_live_state(str(shared / "state.json"), v1(action_state="NAVIGATING"))
        real_open, fails = builtins.open, {"n": 2}

        def flaky_open(path, *args, **kwargs):
            if str(path).endswith("state.json") and fails["n"] > 0:
                fails["n"] -= 1
                raise PermissionError(13, "The process cannot access the file")   # WinError 32 analogue
            return real_open(path, *args, **kwargs)
        builtins.open = flaky_open
        try:
            data, err = lf.read_json_file(shared / "state.json")
        finally:
            builtins.open = real_open
        assert err is None and data["action_state"] == "NAVIGATING", (data, err)

        stop, errors, reads = threading.Event(), [], {"n": 0}

        def writer():
            i = 0
            while not stop.is_set():
                schemas.write_live_state(str(shared / "state.json"),
                                         v1(action_state=V1_ACTION_STATES[i % 10], fire_clusters=[food],
                                            robot_position=[2, 2], robot_heading="S"))
                i += 1
        t = threading.Thread(target=writer, daemon=True)
        t.start()
        t_end = time.time() + 1.5
        while time.time() < t_end:
            o = load_live_state(shared, mall)
            reads["n"] += 1
            if o["source"] != "state.json" or o["mission_state"] not in V1_ACTION_STATES:
                errors.append((o["source"], o["issues"][:1]))
        stop.set()
        t.join(timeout=5)
        assert not errors, f"torn/failed reads under concurrent writes: {errors[:3]}"
        print(f"[ok] Windows-safe I/O: PermissionError retried; {reads['n']} reads during concurrent writes, 0 torn")

        # software pipeline: Vision -> Member 2-style planner -> state.json -> dashboard adapter
        os.environ["VISION_EXPORT_FRAME"] = "0"
        from vision import detector
        from vision.synthetic import make_frame
        detector.reset_detector(temporal_window=1)
        vstate = detector.get_vision_state(make_frame(fire_cells=[(4, 3), (4, 4)], robot=(2, 2, "S")))
        rb = vstate["robot"]
        fires = {(f["row"], f["col"]) for f in vstate["fire_cells"]}
        dec = mall.decide(fires, (rb["row"], rb["col"]), rb["heading"])
        payload = v1(action_state=dec["action_state"].replace("EXTINGUISHING", "SPRAYING"),
                     selected_fire_zone=dec["selected_fire_zone"],
                     selected_fire_cluster={"id": 0, "cells": dec["fire_cluster_cells"],
                                            "size": len(dec["fire_cluster_cells"]),
                                            "zone": dec["selected_fire_zone"], "water_allowed": dec["water_allowed"]},
                     fire_clusters=[{"id": 0, "cells": dec["fire_cluster_cells"]}],
                     target_standoff_cell=dec["target_standoff_cell"], path=dec["path"],
                     next_command=dec["next_command"], water_allowed=dec["water_allowed"],
                     priority_score=dec["priority_score"], robot_position=[rb["row"], rb["col"]],
                     robot_heading=rb["heading"], bluetooth_connected=False)
        out = load(json.loads(json.dumps(payload)))
        assert {(f["row"], f["col"]) for f in out["vision"]["fire_cells"]} == fires == {(4, 3), (4, 4)}
        assert out["navigation"]["selected_fire_zone"] == "food_court" and out["navigation"]["path"] == dec["path"]
        assert out["vision"]["robot"]["detected"] and out["navigation"]["next_command"] == dec["next_command"]
        print(f"[ok] pipeline: detector {sorted(fires)} -> planner {dec['action_state']} '{dec['next_command']}' "
              f"-> state.json -> dashboard (zone {out['navigation']['selected_fire_zone']})")


# ------------------------------------------------------------------ (g)
M2_SMOKE = r"""
import os, sys, time, tempfile
from pathlib import Path
ROOT = Path(sys.argv[1]); sys.path[:0] = [str(ROOT), str(ROOT / "dashboard")]
os.environ["VISION_EXPORT_FRAME"] = "0"
from shared.dashboard_config import load_config
from simulator import MallMap, MallSimulator
from rag import copilot
from vision import detector
from vision.synthetic import make_frame
from live_feed import load_live_state
from shared.schemas import write_live_state
cfg = load_config(); mall = MallMap(cfg); sim = MallSimulator(cfg)
sim.load_scenario("Electrical Room Fire - Safety Gate"); assert sim.decision["action_state"] == "SAFETY_HOLD"
sim.load_scenario("Food Court Fire")
for _ in range(60):
    if sim.is_settled(): break
    sim.step()
assert not sim.fires, "simulator did not extinguish"
for z, info in cfg["zones"].items():
    p = copilot.get_emergency_plan(z, "FIRE", info["water_allowed"], None)
    assert p["evacuation_steps"] and p["retrieved_sources"], z
    zone_cells = {tuple(c) for c in info["cells"]} if isinstance(info["cells"], list) else set()
    if any(tuple(e) not in zone_cells for e in cfg["exits"].values()):   # a usable exit outside the fire zone
        assert p["nearest_exits"], z
    assert all(tuple(cfg["exits"][e]) not in zone_cells for e in p["nearest_exits"]), "routed into the fire zone"
detector.reset_detector(temporal_window=1)
corridor = sorted(p for p, z in mall.zone_of.items() if z == mall.default_zone)
walls = [(r, c) for r in range(cfg["rows"]) for c in range(cfg["cols"]) if cfg["walls"][r][c]]
s = detector.get_vision_state(make_frame(fire_cells=[corridor[-1]] + walls[:1]))
assert [(f["row"], f["col"]) for f in s["fire_cells"]] == [corridor[-1]], s     # wall cell (if any) dropped
with tempfile.TemporaryDirectory() as d:
    write_live_state(str(Path(d) / "state.json"), {"schema_version": "schema_v1", "timestamp": time.time(),
        "action_state": "NAVIGATING", "selected_fire_zone": "default", "fire_clusters": [{"cells": [list(corridor[0])]}],
        "robot_position": list(corridor[1]), "robot_heading": "W", "next_command": "F", "water_allowed": True})
    o = load_live_state(Path(d), mall)
    assert o["navigation"]["selected_fire_zone"] == cfg["default_zone"] and not o["issues"], o["issues"]
print(f"OK grid={cfg['rows']}x{cfg['cols']} cell_cm={cfg['cell_cm']} default_zone={cfg['default_zone']} "
      f"exits={len(cfg['exits'])} robot_start={cfg['robot_start']['row']},{cfg['robot_start']['col']}")
"""


def check_g():
    header("(g) Config Compatibility & Performance Budgets")
    import json
    import subprocess
    import tempfile
    from shared.config_loader import validate_config
    from shared.dashboard_config import config_path, load_config

    cfg = load_config()
    raw = json.loads(config_path().read_text(encoding="utf-8"))
    member2_raw = json.loads((ROOT / "shared" / "config.json").read_text(encoding="utf-8"))
    validate_config(member2_raw)                       # Member 2's strict loader accepts the shipped file
    assert {"size", "cell_cm", "walls"} <= set(raw["grid"]), "config.json must use Member 2's grid schema"
    assert {"electrical_room", "food_court", "main_exit", "default"} <= set(raw["zones"])
    assert all({"cells", "weight", "water_allowed"} <= set(z) for z in raw["zones"].values())
    assert cfg["rows"] == cfg["cols"] == raw["grid"]["size"] and cfg["default_zone"] == "default"
    print("[ok] demo map + shared/config.json match Member 2 schema (grid.size/cell_cm/walls, 4 zones incl. 'default')")

    walls = raw["grid"]["walls"]
    zones = {k: v for k, v in raw["zones"].items() if k != "default"}
    variants = {
        "member2: default cells []": {"grid": {"size": 6, "cell_cm": 25, "walls": walls},
                                      "zones": {**zones, "default": {"cells": [], "weight": 1.0, "water_allowed": True}}},
        "member2: default without cells": {"grid": {"size": 6, "cell_cm": 25, "walls": walls},
                                           "zones": {**zones, "default": {"weight": 1.0, "water_allowed": True}}},
        "member2: no default zone": {"grid": {"size": 6, "cell_cm": 25, "walls": walls}, "zones": zones},
        "legacy flat layout": {"grid_rows": 6, "grid_cols": 6, "walls": walls,
                               "zones": {**zones, "retail_corridor": {"cells": "default", "weight": 1.0,
                                                                      "water_allowed": True}}},
        "demo map fixture": raw,
        "member2 shared/config.json (real)": member2_raw,
    }
    with tempfile.TemporaryDirectory() as d:
        for name, variant in variants.items():
            path = Path(d) / "config.json"
            path.write_text(json.dumps(variant), encoding="utf-8")
            env = {**os.environ, "MALL_CONFIG_PATH": str(path), "PYTHONIOENCODING": "utf-8"}
            r = subprocess.run([sys.executable, "-c", M2_SMOKE, str(ROOT)], capture_output=True, text=True,  # noqa: S603
                               env=env, timeout=120)
            assert r.returncode == 0, f"{name}: {r.stderr[-600:]}"
            print(f"[ok] {name:32} -> {r.stdout.strip()}")

    from benchmark import BUDGETS_MS, run_benchmarks
    results = run_benchmarks(repeat=20)
    for name, res in results.items():
        print(f"[{'ok' if res['mean'] <= BUDGETS_MS[name] else '!!'}] {name:22} {res['mean']:7.2f} ms "
              f"(budget {BUDGETS_MS[name]:.0f} ms, {1000 / max(res['mean'], 1e-6):.0f}/s)")
        assert res["mean"] <= BUDGETS_MS[name], f"{name} too slow: {res['mean']:.1f} ms"


if __name__ == "__main__":
    for name, fn in [("a) Retrieval & plans", check_a), ("b) Q&A + report", check_b),
                     ("c) No raw HTML", check_c), ("e) Contract & Live hardening", check_e),
                     ("f) schema_v1 feed + vision pipeline", check_f),
                     ("g) config compat + performance", check_g),
                     ("d) Streamlit UI (AppTest)", check_d)]:
        check(name, fn)
    header("SUMMARY")
    for k, v in results.items():
        print(f"{v:5}  {k}")
    sys.exit(0 if all(v == "PASS" for v in results.values()) else 1)
