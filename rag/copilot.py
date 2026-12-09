"""
AI Emergency Co-pilot (RAG) — Step 2.

Retrieval : pure-numpy TF-IDF + cosine similarity over SOP sections
            (instant start-up, no model downloads, works fully offline).
Generation: optional LLM (Gemini or Groq) via plain HTTPS, 4-second budget.
            Any failure -> plan / answer synthesized locally from the SOP.

Safety-critical fields (water_allowed, severity, nearest_exits) are always
computed deterministically; the LLM can only reword warnings and steps.

Public contract
---------------
get_emergency_plan(zone, status, water_allowed, fire_cells=None) -> dict
ask_sop_copilot(question, current_context=None)                  -> dict
generate_incident_report(vision_state, nav_decision, emergency_plan) -> str
set_api_key(key, provider=None) / engine_status()                -> dashboard helpers
"""

from __future__ import annotations

import json
import math
import os
import re
import sys
import urllib.request
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SOP_PATH = ROOT / "rag" / "mall_safety_sop.md"
from shared.dashboard_config import config_path, load_config, zone_label  # noqa: E402

CONFIG_PATH = config_path()

ENGINE_LLM = "LLM + RAG"
ENGINE_LOCAL = "Local RAG (Offline-Safe)"
LLM_TIMEOUT_S = 4.0
GEMINI_MODEL = os.environ.get("GEMINI_MODEL", "gemini-2.5-flash")
GROQ_MODEL = os.environ.get("GROQ_MODEL", "llama-3.3-70b-versatile")

ZONE_SECTION = {
    "electrical_room": "SOP-02",
    "food_court": "SOP-03",
    "main_exit": "SOP-04",
    "retail_corridor": "SOP-05",
    "default": "SOP-05",              # Member 2 config name for the corridor zone
}

# ============================================================== SOP parsing
@dataclass
class Chunk:
    section_id: str
    zone: str
    title: str
    text: str
    safety_warning: str = ""
    lists: dict[str, list[str]] = field(default_factory=dict)  # subsection -> items


def parse_sop(path: Path = SOP_PATH) -> list[Chunk]:
    raw = path.read_text(encoding="utf-8")
    chunks: list[Chunk] = []
    for block in re.split(r"(?m)^(?=## \[SOP-\d+\])", raw):
        m = re.match(r"## \[(SOP-\d+)\]\s*(.+)", block)
        if not m:
            continue
        sid, title = m.group(1), m.group(2).strip()
        zm = re.search(r"\*\*Zone:\*\*\s*`([^`]+)`", block)
        wm = re.search(r"\*\*Safety Warning:\*\*\s*(.+)", block)
        lists: dict[str, list[str]] = {}
        current = "Main"
        for line in block.splitlines():
            h = re.match(r"###\s+(.+)", line)
            if h:
                current = h.group(1).strip()
                continue
            item = re.match(r"\s*(?:\d+\.|-)\s+(.+)", line)
            if item:
                lists.setdefault(current, []).append(item.group(1).strip())
        text = re.sub(r"[#*`]|---", " ", block)
        chunks.append(Chunk(sid, zm.group(1) if zm else "general", title,
                            re.sub(r"\s+", " ", text).strip(),
                            wm.group(1).strip() if wm else "", lists))
    return chunks


# ============================================================== TF-IDF index
_STOP = set(["a", "an", "the", "and", "or", "of", "to", "in", "on", "at", "for", "by", "with", "is", "are", "be", "been", "was", "were", "it", "its", "this", "that", "these", "those", "as", "from", "into", "if", "then", "than", "not", "no", "do", "does", "can", "could", "should", "would", "may", "might", "will", "shall", "we", "you", "they", "he", "she", "i", "me", "my", "our", "your", "their", "what", "which", "who", "whom", "when", "where", "why", "how", "all", "any", "each", "there", "here", "so", "such", "only", "own", "same", "too", "very", "just", "about", "over", "under", "up", "down", "out", "off", "again", "once"])
_SYNONYMS = {
    "spray": "water", "hose": "water", "pump": "water", "wet": "water",
    "leave": "evacuate", "evacuation": "evacuate", "escape": "exit", "exits": "exit",
    "door": "exit", "blocked": "exit", "breaker": "power", "electricity": "power", "electric": "electrical",
    "kitchen": "food", "oil": "cooking", "grease": "cooking", "gas": "valve",
    "flame": "fire", "burning": "fire", "blaze": "fire", "fumes": "smoke",
    "call": "notify", "phone": "notify", "number": "notify",
}


def tokenize(text: str, expand: bool = False) -> list[str]:
    toks = []
    for t in re.findall(r"[a-z0-9]+", text.lower()):
        if t in _STOP:
            continue
        if len(t) > 3 and t.endswith("s") and not t.endswith("ss"):
            t = t[:-1]
        toks.append(t)
        if expand and t in _SYNONYMS:
            toks.append(_SYNONYMS[t])
    return toks


class TfidfIndex:
    def __init__(self, docs: list[str]):
        tokenized = [tokenize(d) for d in docs]
        self.vocab = {t: i for i, t in enumerate(sorted({t for d in tokenized for t in d}))}
        df = np.zeros(len(self.vocab))
        for d in tokenized:
            for t in set(d):
                df[self.vocab[t]] += 1
        self.idf = np.log((1 + len(docs)) / (1 + df)) + 1.0
        self.matrix = np.vstack([self._vec(d) for d in tokenized])

    def _vec(self, tokens: list[str]) -> np.ndarray:
        v = np.zeros(len(self.vocab))
        for t, n in Counter(tokens).items():
            if t in self.vocab:
                v[self.vocab[t]] = (1 + math.log(n)) * self.idf[self.vocab[t]]
        norm = np.linalg.norm(v)
        return v / norm if norm else v

    def scores(self, query: str) -> np.ndarray:
        return self.matrix @ self._vec(tokenize(query, expand=True))


class KnowledgeBase:
    def __init__(self):
        self.chunks = parse_sop()
        self.by_id = {c.section_id: c for c in self.chunks}
        docs = [f"{c.title} {c.zone.replace('_', ' ')} {c.text}" for c in self.chunks]
        self.index = TfidfIndex(docs)
        self.config = load_config()

    def search(self, query: str, k: int = 3, boost_zone: str | None = None,
               exclude: tuple[str, ...] = ()) -> list[tuple[Chunk, float]]:
        s = self.index.scores(query)
        for i, c in enumerate(self.chunks):
            if boost_zone and c.zone == boost_zone:
                s[i] *= 1.3
        order = [i for i in np.argsort(-s) if self.chunks[i].section_id not in exclude]
        return [(self.chunks[i], float(s[i])) for i in order[:k] if s[i] > 0]


_KB: KnowledgeBase | None = None


def get_kb() -> KnowledgeBase:
    global _KB
    if _KB is None:
        _KB = KnowledgeBase()
    return _KB


# ============================================================== map helpers
def _nearest_exits(zone: str, fire_cells: list | None, limit: int = 2) -> list[str]:
    cfg = get_kb().config
    exits = cfg.get("exits", {})
    walls = cfg["walls"]
    rows, cols = cfg["rows"], cfg["cols"]

    fires = set()
    for f in fire_cells or []:
        fires.add((f["row"], f["col"]) if isinstance(f, dict) else (f[0], f[1]))
    starts = set(fires)
    zinfo = cfg["zones"].get(zone, {})
    if not starts and isinstance(zinfo.get("cells"), list):
        starts = {tuple(c) for c in zinfo["cells"]}
    if not starts:  # unknown location: list the main exit first
        return list(exits)[:limit]

    dist = {s: 0 for s in starts}
    q = deque(starts)
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (r + dr, c + dc)
            if (0 <= n[0] < rows and 0 <= n[1] < cols and not walls[n[0]][n[1]]
                    and n not in dist and n not in fires):
                dist[n] = dist[(r, c)] + 1
                q.append(n)
    zone_cells = starts if zone == "main_exit" else set()
    usable = [(dist[tuple(cell)], name) for name, cell in exits.items()
              if tuple(cell) in dist and tuple(cell) not in fires and tuple(cell) not in zone_cells]
    return [name for _, name in sorted(usable)[:limit]]


def _severity(zone: str, status: str, water_allowed: bool, n_fire: int) -> str:
    if status == "SAFE":
        return "LOW"
    if status == "SMOKE":
        return "MEDIUM"
    weight = get_kb().config["zones"].get(zone, {}).get("weight", 1.0)
    if not water_allowed or weight >= 3.0 or n_fire >= 3:
        return "CRITICAL"
    return "HIGH"


# ============================================================== LLM layer
_executor = ThreadPoolExecutor(max_workers=2)
_llm = {"key": os.environ.get("GEMINI_API_KEY") or os.environ.get("GROQ_API_KEY") or "",
        "provider": "gemini" if os.environ.get("GEMINI_API_KEY") else
                    ("groq" if os.environ.get("GROQ_API_KEY") else None),
        "last_mode": ENGINE_LOCAL, "last_error": ""}
_plan_cache: dict[tuple, dict] = {}
_qa_cache: dict[tuple, dict] = {}


def set_api_key(key: str, provider: str | None = None) -> None:
    """Called from the dashboard sidebar. Provider auto-detected from the key prefix."""
    key = (key or "").strip()
    if not key:
        key = os.environ.get("GEMINI_API_KEY") or os.environ.get("GROQ_API_KEY") or ""
        provider = "gemini" if os.environ.get("GEMINI_API_KEY") else ("groq" if key else None)
    elif provider is None:
        provider = "groq" if key.startswith("gsk_") else "gemini"
    if (key, provider) != (_llm["key"], _llm["provider"]):
        _llm.update(key=key, provider=provider, last_error="")
        _plan_cache.clear()
        _qa_cache.clear()


def engine_status() -> dict:
    return {"configured": bool(_llm["key"]), "provider": _llm["provider"],
            "mode": _llm["last_mode"] if _llm["key"] else ENGINE_LOCAL,
            "last_error": _llm["last_error"]}


def _http_post(url: str, headers: dict, body: dict) -> dict:
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",  # noqa: S310
                                 headers={"Content-Type": "application/json", **headers})
    with urllib.request.urlopen(req, timeout=LLM_TIMEOUT_S) as resp:  # noqa: S310 - fixed https API URLs
        return json.loads(resp.read().decode())


def _llm_request(prompt: str, want_json: bool) -> str:
    key, provider = _llm["key"], _llm["provider"]
    if provider == "groq":
        body = {"model": GROQ_MODEL, "temperature": 0.2,
                "messages": [{"role": "system", "content": "You are a mall fire-safety co-pilot."},
                             {"role": "user", "content": prompt}]}
        if want_json:
            body["response_format"] = {"type": "json_object"}
        data = _http_post("https://api.groq.com/openai/v1/chat/completions",
                          {"Authorization": f"Bearer {key}"}, body)
        return data["choices"][0]["message"]["content"]
    body = {"contents": [{"parts": [{"text": prompt}]}],
            "generationConfig": {"temperature": 0.2}}
    if want_json:
        body["generationConfig"]["responseMimeType"] = "application/json"
    data = _http_post(
        f"https://generativelanguage.googleapis.com/v1beta/models/{GEMINI_MODEL}:generateContent",
        {"x-goog-api-key": key}, body)
    return data["candidates"][0]["content"]["parts"][0]["text"]


def _call_llm(prompt: str, want_json: bool = False) -> str | None:
    """Returns text, or None on no key / timeout / network error. Never raises."""
    if not _llm["key"]:
        return None
    try:
        text = _executor.submit(_llm_request, prompt, want_json).result(timeout=LLM_TIMEOUT_S)
        _llm["last_error"] = ""
        return text
    except Exception as e:  # timeout, DNS, HTTP 4xx/5xx, bad JSON shape...
        _llm["last_error"] = f"{type(e).__name__}: {str(e)[:120] or 'timed out'}"
        return None


def _parse_json(text: str) -> dict | None:
    try:
        text = re.sub(r"^```(?:json)?|```$", "", text.strip(), flags=re.M).strip()
        return json.loads(text)
    except Exception:
        return None


# ============================================================== emergency plan
def _local_plan_text(zone: str, status: str, water_allowed: bool) -> dict:
    kb = get_kb()
    zone_sec = ZONE_SECTION.get(zone)
    zc = kb.by_id.get(zone_sec) if zone_sec else None

    if status == "SMOKE":
        smoke = kb.by_id["SOP-01"]
        warning = smoke.safety_warning
        steps = list(smoke.lists.get("Immediate Actions", []))
        if zc:
            steps.append(f"If fire is confirmed, switch to {zone_sec}: {zc.title}.")
        sources = ["SOP-01"] + ([zone_sec] if zone_sec else [])
    elif zc:
        warning = zc.safety_warning
        steps = zc.lists.get("Immediate Actions", [])[:4] + zc.lists.get("Evacuation Route", [])[:3]
        sources = [zone_sec]
    else:
        gen = kb.by_id["SOP-00"]
        warning = gen.safety_warning
        steps = ["Raise the alarm and contact the Security Control Room (ext. 100).",
                 "Evacuate shoppers through the nearest exit away from the hazard.",
                 "Notify Civil Defense (180)."]
        sources = ["SOP-00"]

    if not water_allowed:
        if "water" not in warning.lower():
            warning = "STRICTLY NO WATER in this zone. " + warning
        sources.append("SOP-06")

    query = f"{zone.replace('_', ' ')} {status.lower()} fire evacuation " + ("no water" if not water_allowed else "water")
    for c, _ in kb.search(query, k=3, exclude=("SOP-07",)):
        if c.section_id not in sources and len(sources) < 4:
            sources.append(c.section_id)
    return {"safety_warning": warning, "evacuation_steps": steps[:8],
            "retrieved_sources": sources, "engine_mode": ENGINE_LOCAL}


def get_emergency_plan(zone: str, status: str, water_allowed: bool,
                       fire_cells: list | None = None) -> dict:
    """Returns an EmergencyPlan (+ retrieved_sources, engine_mode). Never raises."""
    zone = zone or "general"
    status = (status or "FIRE").upper()
    if status == "SAFETY_HOLD":
        status = "FIRE"
    try:
        key = (zone, status, bool(water_allowed), _llm["provider"])
        if key not in _plan_cache:
            text = _local_plan_text(zone, status, water_allowed)
            if _llm["key"] and status != "SAFE":
                kb = get_kb()
                context = "\n\n".join(f"[{s}] {kb.by_id[s].text}" for s in text["retrieved_sources"]
                                      if s in kb.by_id)
                prompt = (
                    "Using ONLY the SOP excerpts below, write an emergency plan for the mall.\n"
                    f"Zone: {zone}. Status: {status}. Water allowed: {water_allowed}.\n"
                    "Return JSON with keys: safety_warning (one sentence) and evacuation_steps "
                    "(list of 4-7 short imperative steps, ordered). Do not invent facts.\n"
                    + ("Water is FORBIDDEN here: the warning must say so.\n" if not water_allowed else "")
                    + f"\nSOP excerpts:\n{context}")
                data = _parse_json(_call_llm(prompt, want_json=True) or "")
                steps = data.get("evacuation_steps") if isinstance(data, dict) else None
                warn = data.get("safety_warning") if isinstance(data, dict) else None
                if (isinstance(steps, list) and 3 <= len(steps) <= 10 and isinstance(warn, str)
                        and all(isinstance(s, str) and 0 < len(s) < 300 for s in steps)
                        and (water_allowed or "water" in warn.lower())):
                    text.update(safety_warning=warn.strip(),
                                evacuation_steps=[s.strip() for s in steps][:8],
                                engine_mode=ENGINE_LLM)
            _llm["last_mode"] = text["engine_mode"]
            _plan_cache[key] = text
        text = _plan_cache[key]
        n_fire = len(fire_cells or [])
        return {
            "zone": zone,
            "severity": _severity(zone, status, water_allowed, n_fire),
            "water_allowed": bool(water_allowed),
            "safety_warning": text["safety_warning"],
            "nearest_exits": _nearest_exits(zone, fire_cells),
            "evacuation_steps": list(text["evacuation_steps"]),
            "incident_report_ready": status in ("FIRE", "SMOKE"),
            "retrieved_sources": list(text["retrieved_sources"]),
            "engine_mode": text["engine_mode"],
        }
    except Exception as e:  # absolute last line of defence for the live demo
        return {"zone": zone, "severity": "HIGH", "water_allowed": bool(water_allowed),
                "safety_warning": "Follow mall emergency procedures. Contact Civil Defense (180)."
                + ("" if water_allowed else " DO NOT USE WATER."),
                "nearest_exits": [], "evacuation_steps": ["Evacuate via the nearest safe exit."],
                "incident_report_ready": True, "retrieved_sources": [],
                "engine_mode": ENGINE_LOCAL, "error": str(e)}


# ============================================================== Q&A
def _local_answer(question: str, hits: list[tuple[Chunk, float]]) -> tuple[str, list[str]]:
    kb = get_kb()
    q_tokens = set(tokenize(question, expand=True))
    idf = kb.index.idf
    vocab = kb.index.vocab
    asks_contact = bool(q_tokens & {"notify", "civil", "defense", "ambulance", "police", "contact"})
    candidates = []
    top = hits[0][1] if hits else 1.0
    def weight(tokens):
        return sum(idf[vocab[t]] for t in tokens if t in vocab)

    for c, score in hits:
        context = set(tokenize(f"{c.title} {c.zone.replace('_', ' ')}"))
        lines = ([("Warning", c.safety_warning)] if c.safety_warning else []) + \
                [(sub, it) for sub, items in c.lists.items() for it in items]
        for sub, ln in lines:
            overlap = q_tokens & set(tokenize(ln))
            if not overlap:
                continue
            # A line inherits its section's title/zone as context ("electrical", "fire" ...),
            # so the words that set the line apart decide the ranking.
            ctx_only = (q_tokens & context) - overlap
            s = (weight(overlap) + 0.6 * weight(ctx_only)) * (0.5 + 0.5 * score / top)
            if sub == "Warning":
                s *= 1.25
            if sub in ("Notification", "Emergency Contacts") and not asks_contact:
                s *= 0.5
            candidates.append((s, ln, c.section_id))
    candidates.sort(key=lambda x: -x[0])
    picked, seen = [], set()
    for _score, ln, sid in candidates:
        if ln not in seen:
            picked.append((ln, sid))
            seen.add(ln)
        if len(picked) == 3:
            break
    if not picked:
        return ("This question isn't covered by the Mall Safety SOP. "
                "Please consult the Incident Commander."), []
    answer = "According to the Mall Safety SOP:\n" + "\n".join(f"- {ln} [{sid}]" for ln, sid in picked)
    return answer, list(dict.fromkeys(sid for _, sid in picked))


def ask_sop_copilot(question: str, current_context: dict | None = None) -> dict:
    """Grounded Q&A over the SOP. Returns {answer, sources, engine_mode}. Never raises."""
    question = (question or "").strip()
    if not question:
        return {"answer": "Please type a question.", "sources": [], "engine_mode": ENGINE_LOCAL}
    try:
        ctx = current_context or {}
        zone = ctx.get("zone")
        if zone == "default":                 # SOP sections tag the corridor as retail_corridor
            zone = "retail_corridor"
        key = (question.lower(), zone, ctx.get("status"), _llm["provider"])
        if key in _qa_cache:
            return dict(_qa_cache[key])
        kb = get_kb()
        hits = kb.search(question, k=3, boost_zone=zone)
        answer, sources = _local_answer(question, hits)
        mode = ENGINE_LOCAL
        if _llm["key"] and hits:
            context = "\n\n".join(f"[{c.section_id}] {c.text}" for c, _ in hits)
            situation = (f"Current situation: zone={zone}, status={ctx.get('status')}, "
                         f"water_allowed={ctx.get('water_allowed')}.\n" if ctx else "")
            prompt = (
                "Answer the operator's question using ONLY the SOP excerpts below. "
                "Cite section IDs like [SOP-02] after each claim. Max 90 words. "
                "If the excerpts do not cover it, say it is not covered by the SOP.\n"
                f"{situation}\nSOP excerpts:\n{context}\n\nQuestion: {question}")
            llm_answer = _call_llm(prompt)
            if llm_answer and llm_answer.strip():
                answer = llm_answer.strip()
                cited = re.findall(r"SOP-\d+", answer)
                sources = list(dict.fromkeys(cited)) or [c.section_id for c, _ in hits]
                mode = ENGINE_LLM
        _llm["last_mode"] = mode
        result = {"answer": answer, "sources": sources, "engine_mode": mode}
        _qa_cache[key] = result
        return dict(result)
    except Exception as e:
        return {"answer": f"Co-pilot temporarily unavailable ({type(e).__name__}). "
                          "Follow the printed SOP.", "sources": [], "engine_mode": ENGINE_LOCAL}


# ============================================================== incident report
def generate_incident_report(vision_state: dict, nav_decision: dict, emergency_plan: dict) -> str:
    v, n, p = vision_state or {}, nav_decision or {}, emergency_plan or {}
    now = datetime.now()
    ts = v.get("timestamp")
    detected = datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S") if ts else "n/a"
    robot = v.get("robot") or {}
    fires = ", ".join(f"[{f['row']},{f['col']}] ({f.get('conf', 0):.0%})"
                      for f in v.get("fire_cells", [])) or "none"
    zone = zone_label(p.get("zone") or n.get("selected_fire_zone")) or "Unknown"
    try:
        checklist = get_kb().by_id["SOP-07"].lists.get("Checklist", [])
    except Exception:
        checklist = []

    lines = [
        f"# Fire Incident Report — {zone}",
        "",
        f"**Generated:** {now.strftime('%Y-%m-%d %H:%M:%S')}  ",
        f"**Detected (vision timestamp):** {detected}  ",
        f"**Report ID:** INC-{now.strftime('%Y%m%d-%H%M%S')}",
        "",
        "## 1. Situation",
        "| Field | Value |",
        "|---|---|",
        f"| Status | {v.get('status', 'n/a')} (confidence {v.get('confidence', 0):.0%}) |",
        f"| Zone | {zone} |",
        f"| Severity | {p.get('severity', 'n/a')} |",
        f"| Fire cells | {fires} |",
        f"| Water allowed | {'YES' if p.get('water_allowed', n.get('water_allowed', True)) else 'NO — Safety Gate engaged'} |",
        "",
        "## 2. Robot Response",
        "| Field | Value |",
        "|---|---|",
        f"| Action state | {n.get('action_state', 'n/a')} |",
        f"| Next command | {n.get('next_command', 'n/a')} |",
        f"| Robot pose | ({robot.get('row')},{robot.get('col')}) facing {robot.get('heading')} |",
        f"| Target standoff | {n.get('target_standoff_cell') or 'n/a'} |",
        f"| Priority score | {n.get('priority_score', 0)} |",
        f"| Decision reason | {n.get('reason', '')} |",
        "",
        "## 3. Emergency Plan",
        f"> ⚠️ {p.get('safety_warning', '')}",
        "",
        f"**Nearest exits:** {', '.join(p.get('nearest_exits', [])) or 'n/a'}",
        "",
        *[f"{i}. {s}" for i, s in enumerate(p.get("evacuation_steps", []), 1)],
        "",
        f"**SOP sources:** {', '.join(p.get('retrieved_sources', [])) or 'n/a'}  ",
        f"**Co-pilot engine:** {p.get('engine_mode', ENGINE_LOCAL)}",
        "",
        "## 4. SOP-07 Checklist (complete within 24 h)",
        *[f"- [ ] {item}" for item in checklist],
        "",
        "---",
        "_Auto-generated by the Mall Fire-Fighting Robot Command Center._",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    for z, w in (("food_court", True), ("electrical_room", False)):
        plan = get_emergency_plan(z, "FIRE", w, [[4, 3]] if w else [[0, 4]])
        print(json.dumps(plan, indent=2))
    print(ask_sop_copilot("Can we spray water in the electrical room?")["answer"])
