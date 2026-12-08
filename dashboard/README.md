# Control Dashboard & Simulation (Member 3)

Command-center dashboard for the Autonomous Fire-Fighting Robot, plus a
standalone simulator and the shared JSON contract used by all members.

## Setup (Windows, run from the project root)

Python 3.10 – 3.13 recommended.

```powershell
cd mall-firefighter-bot
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

## Run

```powershell
# Dashboard (opens http://localhost:8501)
streamlit run dashboard/app.py

# Text-only simulator check (no browser needed)
python dashboard/simulator.py
```

Always launch from the project root so `.streamlit/config.toml` (dark theme) is picked up.

## Modes

**Simulation Mode** – scenario buttons, manual Fire/Smoke/Clear on any cells,
Step / Auto-run / Reset of the virtual robot.

| Scenario | What it shows |
|---|---|
| Normal Mall | All safe, robot idle |
| Food Court Fire | Navigate to standoff, rotate, spray (W), pump off (X) |
| Electrical Room Fire - Safety Gate | `SAFETY_HOLD`, command `S`, water locked |
| Dual Fire Priority Test | Food court (weight 2.5) beats a larger retail fire |

**Live Mode** – polls every 0.5 s. State file discovery, shown as the `SRC` pill in the status bar:

1. `shared/state.json`: Member 2's controller output (frozen **schema_v1**, flat keys, `null` when unset).
   Adapted by `dashboard/live_feed.py` with these rules:
   - All 10 `action_state` values are handled (`IDLE`, `PLANNING`, `NAVIGATING`, `ARRIVED`, `SPRAYING`,
     `SAFETY_HOLD`, `OBSTACLE_BLOCKED`, `COMPLETED`, `COMMUNICATION_ERROR`, `PLANNING_ERROR`).
   - `fire_cells` come from flattening `fire_clusters[*].cells` when not given explicitly.
   - `water_allowed` can only be restricted, never widened, by `shared/config.json`, so the electrical room always locks water.
   - Hardware fields (`bluetooth_connected`, `pump_on`, `flame_confirmed`, `obstacle_detected`, `last_ack`)
     feed the **HARDWARE / LINK TELEMETRY** strip.
   - `COMMUNICATION_ERROR` / `PLANNING_ERROR` show a red banner with `error_code` and `error_message`,
     `OBSTACLE_BLOCKED` an amber one, and `COMPLETED` a teal **MISSION COMPLETE**.
   - The controller's `warnings` and `command_log` appear in the warnings strip and the event log.
2. `shared/live_state.json`: the legacy format below, used when `state.json` is missing or unreadable.

Reads are quick-read-and-close with a short retry on Windows `PermissionError`.

**Refresh model:** the main panels are `st.fragment(run_every=0.5)` fragments, so Live Mode refreshes without
full-script reruns:
- The sidebar is never re-rendered by a refresh, so there are no stale or duplicated widgets when switching modes.
- The **Ask Safety Co-pilot** form is a separate, non-polled fragment, so typing is never interrupted.
- One file read per tick is shared by all panels.
- The SOP knowledge base is parsed once per server process (`st.cache_resource`).
- The static floor-plan layer is built once.


- `shared/live_state.json` – a `LiveState` object (see `shared/schemas.py`):
  ```json
  {
    "vision":     { ...VisionState... },
    "navigation": { ...NavigationDecision... },
    "emergency_plan": { ...EmergencyPlan... }
  }
  ```
  `navigation` is optional – if Member 2 isn't sending yet, the dashboard
  plans locally from `vision`. `emergency_plan` is optional (Step 2).
  The banner shows **STALE DATA** if `vision.timestamp` is older than 3 s, and
  **AWAITING LIVE DATA** (never a green "nominal") while no valid vision state exists.
  Malformed fields are dropped and listed under **LIVE DATA WARNINGS** (see `dashboard/live_feed.py`).
  A valid example payload: `shared/live_state.example.json`.
- `shared/latest_frame.jpg` – latest camera frame from Member 1.

Write the state file atomically so the dashboard never reads half a file:

```python
from shared.schemas import write_live_state
write_live_state("shared/live_state.json", {"vision": vision_state, "navigation": decision})
```

## Planner rules (simulator.py)

- Fire cells are grouped into 4-connected clusters.
- `priority = 2.0 * zone_weight + 1.0 * cluster_size - 0.3 * bfs_distance`
- Target = closest reachable free cell next to the cluster (never a fire cell).
- **Safety Gate:** cluster in a `water_allowed: false` zone → `SAFETY_HOLD`, `S`.
- Commands: `F` forward, `L`/`R` rotate 90°, `S` stop, `W` pump on, `X` pump off.

## AI Emergency Co-pilot (RAG) — Step 2

Files: `rag/mall_safety_sop.md` (knowledge base, sections `[SOP-00]`…`[SOP-07]`),
`rag/copilot.py` (pipeline), `rag/test_copilot.py` (self-check).

```powershell
python rag/test_copilot.py        # verifies plan, Q&A and report for food_court + electrical_room
python tests/verify_rag_e2e.py    # full end-to-end check incl. Streamlit AppTest UI test (exit code 0 = all pass)
```

- **Retrieval:** TF-IDF + cosine similarity in numpy. Indexes in milliseconds, no model downloads.
- **LLM (optional):** paste a Gemini or Groq key in the sidebar under *AI Co-pilot Settings*
  (`gsk_…` = Groq, anything else = Gemini), or set an environment variable before launching:
  ```powershell
  $env:GEMINI_API_KEY = "your-key"     # or $env:GROQ_API_KEY
  streamlit run dashboard/app.py
  ```
  Optional model overrides: `GEMINI_MODEL` (default `gemini-2.5-flash`), `GROQ_MODEL` (default `llama-3.3-70b-versatile`).
- **Caching:** plans are cached per `(zone, status, water_allowed)`, so the LLM is only called when the emergency changes.
- **Offline-safe:** no key, a timeout over 4 s, or no Wi-Fi all fall back to a plan and answers built from the SOP text. The dashboard never crashes.
- **Safety:** `water_allowed`, `severity` and `nearest_exits` are always computed by rules and the map, never by the LLM.
  An LLM plan for a no-water zone that doesn't warn about water is rejected.

To edit procedures, change `rag/mall_safety_sop.md` (keep the `## [SOP-XX]`, `**Zone:**`,
`**Safety Warning:**` and `###` list structure) and restart the dashboard.
