# Member 2 — Master Build Plan (for Cursor Agent)

**Project:** Autonomous Fire-Fighting Robot for Malls
**Subsystem:** Member 2 — Navigation, Priority & Bluetooth Controller
**Start state:** EMPTY directory. No code from Members 1, 3, 4, 5.
**Primary specs:** (1) Technical Documentation PDF, (2) Team Playbook PDF. Where they disagree, the **Playbook wins** (it is the "agreed once by everyone" document). Every disagreement must be logged in `docs/OPEN_QUESTIONS.md`.

> How to use this file: put it in the empty project folder, open Cursor in **Plan mode**, and say:
> "Read Member2_Cursor_Master_Plan.md fully. First produce `docs/REQUIREMENTS_CHECKLIST.md` and wait for my approval. Then execute one milestone at a time (Section 8). After each milestone: run pytest, show the real output, tick the checklist, and stop for review."

---

## 0. Agent Ground Rules (non-negotiable)

1. Work milestone by milestone. Never write the whole project in one shot.
2. After every milestone run `pytest -q` and paste the REAL output. Never fabricate results. Fix real failures; never delete or weaken a test to make it pass.
3. Pure Python 3.10+, standard library + `pyserial` only at runtime. `pytest` for dev. Type hints everywhere. `dataclasses`/`Enum` for models. `logging`, never bare `print` (except the mock-BT terminal echo, which goes through a logger/handler).
4. **Never invent official project data.** The arena map, zone cells, zone weights, priority weights, timeouts are all `EXAMPLE – UNAPPROVED` values, labeled that way inside `config.json` (`"_status": "EXAMPLE_UNAPPROVED"`) and in the README.
5. Simulated code and real-hardware code live in separate modules. Nothing in `simulation/` is imported by production code paths except through explicit injection in `main.py`.
6. Never claim the physical robot works. Only mock tests are verified.
7. Safety invariants (Section 6) are enforced in code AND covered by tests.
8. Every public function gets a docstring with inputs, outputs, and failure behavior.

---

## 1. Requirements Extracted From the PDFs (checklist source)

| # | Requirement | Source |
|---|---|---|
| R1 | Grid is 5×5 (30 cm cells) or 6×6 (25 cm cells), arena 150×150 cm | Tech p2, Playbook p1 |
| R2 | Coordinates `[row, col]`, `[0,0]` = top-left = North-West | Playbook Rule 1 |
| R3 | Headings `N/E/S/W` (N = up, E = right, S = down, W = left) | Playbook Rule 1 |
| R4 | Wall matrix `0 = free`, `1 = wall`; zones `electrical_room`, `food_court`, `main_exit` in `shared/config.json` | Playbook Rule 2 |
| R5 | Connected-components clustering of adjacent fire cells | Playbook M2 step 1 |
| R6 | `Priority = w1·Zone_Weight + w2·Fire_Size − w3·BFS_Distance`, pick highest | Tech p2, Playbook M2 step 2 |
| R7 | Safe standoff = nearest free corridor cell adjacent to the fire; never enter flames | Playbook M2 step 3 |
| R8 | `water_allowed == false` (e.g. electrical room) → `action_state = "SAFETY_HOLD"`, never send `W` | Playbook M2 step 3 |
| R9 | BFS from robot cell to standoff; compare heading to next step → `F/L/R` | Playbook M2 step 4 |
| R10 | On arrival send `W` until fire clears, then `X` | Playbook M2 step 4 |
| R11 | `pyserial`, HC-05, 9600 baud, 1 ASCII byte per command, `mock=True` mode | Playbook M2 step 5 + Rule 3 |
| R12 | Laptop→Arduino: `F L R S W X`. Arduino→Laptop: `K O B` | Playbook §4 |
| R13 | `compute_decision(vision_state) -> dict` in `navigation/planner.py` | Playbook M2 |
| R14 | Output JSON to M3: `action_state, selected_fire_zone, target_standoff_cell, path, next_command, water_allowed` | Playbook M2 hand-off |
| R15 | Input from M1: `{status: SAFE/SMOKE/FIRE, fire_cells:[{row,col,conf}], robot:{detected,row,col,heading}}` | Playbook M1 hand-off |
| R16 | Member 3's Simulation Mode calls `compute_decision()` step-by-step on virtual fires | Playbook M3 step 2 |
| R17 | Dashboard reads live state from `main.py` via shared `state.json` (or API) | Playbook M3 step 1 |
| R18 | Dashboard shows a command log | Playbook M3 step 1 |
| R19 | Test alone with fake vision JSONs: 1 fire, 2 fires/different zone weights, electrical room, blocked corridor | Playbook M2 test |
| R20 | Integration step 1: run `main.py` with `mock_bt=True` end-to-end; step 2: real COM port in config, `mock_bt=False` | Playbook §5 |
| R21 | Arduino keeps its own ultrasonic stop (<15 cm → `O`) and flame sensor (`B`) independent of the laptop | Playbook M4, Tech p2 |
| R22 | Do not retrain CNN, no second camera — out of scope for M2 | Tech p2 |

### Spec discrepancies to document (do not silently resolve)

| # | Discrepancy | Decision |
|---|---|---|
| D1 | Tech doc says pump commands `W1/W0`; Playbook says `W/X` | Use **W/X** only. Reject `W1/W0`. Document in README + CONTRACTS. |
| D2 | Playbook says M2 owns `navigation/bt_sender.py`; the other chat's prompt put it in `bluetooth/` | Real code in `bluetooth/bt_sender.py`; `navigation/bt_sender.py` is a thin re-export shim so the Playbook path works. |
| D3 | Playbook says shared `state.json`; prompt says `outputs/navigation_state.json` | Path is configurable: `output.state_path`. Default `shared/state.json`; also mirror to `outputs/navigation_state.json`. Ask Member 3 which they read. |
| D4 | Playbook uses `mock_bt=True` flag; prompt uses `bluetooth.mock` | Canonical key `bluetooth.mock`; also accept top-level `mock_bt` as an alias (log a warning if both disagree). |
| D5 | Playbook says "mock just prints commands"; prompt wants a mock Arduino with K/O/B | Do both: mock transport echoes every command to the log AND replies like a simulated Arduino. |
| D6 | Zone→cell mapping is never defined in either PDF | Define `zones` in config (see §4.4) and flag for team approval. |
| D7 | Playbook says `shared/config.json` is team-owned | Member 2 only ADDS its own namespaces (`bluetooth`, `priority`, `navigation`, `controller`, `output`). Never rename `grid`/`zones` keys without team agreement. |

---

## 2. Architecture (improved, keeps all required files)

```
Autonomous_Fire_Robot/
├── .cursor/rules/member2.mdc        # short version of Section 0 + Section 6 (agent memory)
├── docs/
│   ├── REQUIREMENTS_CHECKLIST.md    # R1..R22 with status per milestone
│   ├── CONTRACTS.md                 # vision input, output state, BT protocol, config schema (single source of truth)
│   ├── ARDUINO_CONTRACT.md          # what Member 4's firmware must implement
│   ├── OPEN_QUESTIONS.md            # discrepancies + questions for the team (Section 9)
│   └── HC05_WINDOWS_PAIRING.md      # step-by-step (also summarized in README)
├── shared/
│   ├── config.json                  # EXAMPLE map + weights (labeled unapproved)
│   ├── config_loader.py             # load + validate config (fail loudly, clear messages)
│   └── models.py                    # Enums + dataclasses: Heading, ActionState, Command, Cell, FireCluster, Decision...
├── navigation/
│   ├── __init__.py                  # exports compute_decision
│   ├── grid.py                      # Grid class: bounds, walls, neighbors, rotate/step helpers
│   ├── clustering.py                # connected components (4-dir)
│   ├── pathfinding.py               # BFS (+ distance map)
│   ├── priority.py                  # scoring + deterministic selection
│   ├── command_translator.py        # path + heading -> F/L/R list (+ final face-the-fire turns)
│   ├── planner.py                   # compute_decision(vision_state, config=None, context=None) -> dict  [PURE]
│   └── bt_sender.py                 # shim: from bluetooth.bt_sender import *
├── bluetooth/
│   ├── __init__.py
│   ├── transport.py                 # Transport protocol (write/read/in_waiting/close)
│   ├── bt_sender.py                 # BluetoothSender (+ PySerialTransport for real HC-05)
│   └── mock_arduino.py              # MockArduinoTransport: simulated Arduino, fault injection
├── controller/
│   ├── __init__.py
│   └── state_machine.py             # RobotController: states, transitions, ack handling, pump safety
├── simulation/
│   ├── __init__.py
│   ├── world.py                     # SimulatedWorld: shared virtual arena, robot pose, fires
│   ├── mock_vision.py               # MockVisionProvider (same signature as get_vision_state)
│   └── scenarios.py                 # the 9+ named scenarios (all labeled MOCK)
├── tests/
│   ├── conftest.py                  # fixtures: example grid, config, scenarios
│   ├── test_grid.py  test_clustering.py  test_bfs.py  test_priority.py
│   ├── test_command_translator.py  test_planner.py
│   ├── test_bluetooth.py  test_state_machine.py  test_integration.py
├── outputs/                         # runtime output (gitignored except .gitkeep)
├── main.py
├── requirements.txt                 # pyserial
├── requirements-dev.txt             # pytest
├── pytest.ini                       # pythonpath = .   testpaths = tests
├── .gitignore
└── README.md
```

### Why these additions are justified
- **`controller/`**: the Playbook's `compute_decision` must stay *pure* so Member 3's Simulation Mode can call it freely. State (ack waiting, pump on, last command) therefore lives in a separate controller, not in the planner.
- **`bluetooth/transport.py`**: one interface, two implementations (real PySerial, MockArduino). `BluetoothSender` never knows which one it has → swapping to real hardware = changing one config flag, zero code changes.
- **`simulation/world.py`**: one virtual arena that BOTH `MockVisionProvider` and `MockArduinoTransport` read/write. This makes the end-to-end test a true closed loop (robot really "moves" on F/L/R, sees walls → `O`, sees fire ahead → `B`, vision reflects the new pose). Member 3 can reuse it for Simulation Mode.
- **`shared/config_loader.py`**: validates the team-shared file once, so every module can trust it.

---

## 3. Key Design Decisions

### 3.1 `compute_decision` is a pure function
`compute_decision(vision_state: dict, config: dict | None = None, context: dict | None = None) -> dict`
- No serial I/O, no file I/O, no sleeping, no globals mutated. Same input → same output.
- `config=None` → load default `shared/config.json` (cached).
- `context` is optional controller info (`pump_on`, `flame_confirmed`, `obstacle_blocked_cells`, `last_ack`). Member 3 can call it with just `vision_state`.
- Never raises on bad input: returns a decision with an error `action_state` + `error_code` + `error_message`.

### 3.2 Closed-loop, one command at a time
- The planner returns the FULL planned `commands_queue` for display, but the controller sends **only `next_command`**, waits for `K`, then re-reads vision and re-plans from the *observed* pose. Vision (ArUco) is the source of truth for position/heading; dead-reckoning is only a fallback preview.
- After `K`, wait `controller.settle_time_s` before trusting the next vision frame (camera latency).
- If the observed pose ≠ expected pose, log a `POSE_MISMATCH` warning and trust vision.

### 3.3 The standoff must include FACING the fire
Reaching an adjacent cell is not enough — the nozzle points forward. After arrival, the translator appends the turn(s) needed so the robot **faces the fire cell** before `W`. `action_state = ARRIVED` only when `at_standoff AND heading_faces_fire`. (The other chat's prompt missed this.)

### 3.4 Standoff selection
- Candidates = free (0), in-bounds, non-fire cells 4-adjacent to any cell in the cluster.
- Pick the candidate with the smallest BFS distance from the robot; tie-break: fewer turns required → smaller `row` → smaller `col`.
- Unreachable candidates are discarded. No reachable candidate → cluster is "unreachable".

### 3.5 Priority and deterministic tie-breaking
`score = w1*zone_weight + w2*fire_size − w3*bfs_distance_to_best_standoff`
Selection order: highest score → smaller distance → larger size → higher zone weight → lexicographically smallest `(row, col)` of the cluster's min cell. Unreachable clusters are excluded from selection but still listed in output (`unreachable_clusters`). All weights come from config, labeled `EXAMPLE_UNAPPROVED`.

### 3.6 BFS
- 4-directional, fixed neighbor order **N, E, S, W** (determinism).
- Blocked = wall, fire cell, out of bounds. Start cell = robot cell (if the robot is ON a fire cell → emergency decision: `SAFETY_HOLD`, `next_command = "S"`, `error_code = ROBOT_IN_FIRE_CELL`).
- Returns shortest path as list of `[row, col]` including start; `None`/empty when unreachable. Also expose `bfs_distance_map(start)` so priority scoring runs ONE BFS, not one per cluster.
- Optional tie-break among equal-length paths: prefer fewer turns (turns are slower and less accurate). Only if it doesn't complicate the plain-BFS guarantee; add a test that length stays minimal.

### 3.7 Command translation
- Heading math via a rotation table, not ad-hoc if/else: `delta = (target_dir − heading) mod 4` → `0: F`, `1: R`, `3: L`, `2: R,R` (180° = two sequential 90° turns, each separately acknowledged; always `R,R` for determinism).
- Heading is updated after every simulated turn; the final heading is returned for the controller.
- Output: list of `{cmd, expected_pose_after}` so the controller can verify.

### 3.8 Water / SAFETY_HOLD
- `water_allowed` is read from the zone of the selected cluster (config `zones[...].water_allowed`).
- `false` → `action_state = "SAFETY_HOLD"`, `next_command = "S"` (or `None` if already stopped), `water_allowed = false`. **`W` is unreachable in code for this path** (enforced twice: in planner and in `BluetoothSender`/controller interlock).
- Config flag `navigation.approach_when_water_forbidden` (default `false`: hold in place). Flag in OPEN_QUESTIONS.
- Config flag `navigation.skip_water_forbidden_if_alternatives` (default `false` to follow the spec literally). See OPEN_QUESTIONS Q2.

### 3.9 Input validation (Member 1 may send garbage)
- Missing keys, wrong types, unknown `status`, out-of-bounds cells, fire on a wall cell, duplicate cells, heading not in NESW, `conf` outside [0,1].
- Bad individual fire cells are dropped with an entry in `warnings`; structurally invalid input → `PLANNING_ERROR` with `error_code = INVALID_INPUT`.
- `status` handling: `SAFE` → `IDLE`; `SMOKE` → `IDLE` + warning `SMOKE_ONLY` (no dispatch); `FIRE` with zero valid fire cells → `IDLE` + warning.
- `robot.detected == false` (or pose invalid) → `action_state = "PLANNING_ERROR"`, `error_code = ROBOT_NOT_DETECTED`, `next_command = "S"` only if the controller says the robot is mid-move; never guess a position. The controller tolerates `robot_lost_grace_frames` (default 3) before escalating.

### 3.10 Bluetooth sender behavior
- `BluetoothSender(config, transport=None)`; if `transport is None`: `mock=true` → `MockArduinoTransport`, else `PySerialTransport`. **If real connect fails → raise `BluetoothConnectionError`. Never fall back to mock.**
- Command validation: single char in `{F,L,R,S,W,X}`; anything else (incl. `"W1"`, `"W0"`, lowercase, multi-char) raises `InvalidCommandError`.
- `send_command(cmd)` writes exactly 1 ASCII byte; records `(timestamp, cmd)` in a bounded command log.
- `read_response()` reads ALL available bytes, ignores `\r \n` and unknown bytes (logged), returns a list of parsed `K/O/B` events (HC-05 may coalesce `KB`, or deliver `B` asynchronously between commands). Keeps an internal event queue so no `B`/`O` is lost while waiting for `K`.
- `wait_for_ack(timeout)` returns `K` | `O` | `TIMEOUT` (as an enum, not exceptions for normal outcomes). `O` has priority over `K` if both arrive.
- `connect()` flushes stale input buffer. `disconnect()` is idempotent, supports `with` context manager, called in `finally` in `main.py`.
- **Safe timeout behavior:** timeout on a movement command = *uncertain execution*. Do NOT retry. Best-effort `S` (and `X` if pump on), go to `COMMUNICATION_ERROR`, require a fresh vision pose and a deliberate re-plan.
- `S` is an emergency command: may be sent at any time without waiting for a pending ack.
- Per-command ack timeouts in config (`F` needs seconds, `L/R` shorter, `W/X/S` short).

### 3.11 Mock Arduino (software test tool only)
`MockArduinoTransport` behaviors, all deterministic and scriptable:
- Replies `K` after each valid command (configurable latency in virtual ticks, not real sleeps in tests).
- With a `SimulatedWorld`: `F` into a wall/obstacle → `O` instead of `K`; facing a fire cell from the standoff → emits `B`.
- Fault injection: `drop_ack_for=[n]`, `obstacle_at_step=n`, `flame_at_step=n`, `disconnect_after=n`, `garbage_bytes`, `duplicate_ack`, `delay_ack_s`.
- `W/X` toggle a simulated `pump_on` flag exposed for assertions.
- Docstring + README state clearly: *this is NOT the firmware and proves nothing about the physical robot.*

---

## 4. Contracts (put these verbatim into `docs/CONTRACTS.md`)

### 4.1 Vision input (Member 1 → Member 2)
```json
{
  "status": "FIRE",
  "fire_cells": [{"row": 2, "col": 4, "conf": 0.94}, {"row": 2, "col": 5, "conf": 0.91}],
  "robot": {"detected": true, "row": 5, "col": 0, "heading": "N"}
}
```
Provider interface (identical to Member 1's `vision/detector.py::get_vision_state(frame) -> dict`):
```python
class VisionProvider(Protocol):
    def __call__(self, frame=None) -> dict: ...
```
`main.py` selects the provider from config `vision.source`: `"mock"` (default) or `"detector"` (tries `from vision.detector import get_vision_state`; if import fails → clear error, **no silent fallback to mock**).

### 4.2 Decision / state output (Member 2 → Member 3)
Include `"schema_version": 1`. Required keys never missing (use `null`, not omission):
```json
{
  "schema_version": 1,
  "timestamp": "2026-12-07T12:00:00+00:00",
  "action_state": "NAVIGATING",
  "selected_fire_zone": "food_court",
  "selected_fire_cluster": {"id": 0, "cells": [[2,4],[2,5]], "size": 2, "zone": "food_court"},
  "target_standoff_cell": [2, 3],
  "path": [[5,0],[4,0],[3,0],[2,0]],
  "next_command": "F",
  "commands_queue": ["F","F","F","R","F"],
  "water_allowed": true,
  "priority_score": 7.5,
  "robot_position": [5, 0],
  "robot_heading": "N",
  "fire_clusters": [],
  "unreachable_clusters": [],
  "last_ack": "K",
  "flame_confirmed": false,
  "pump_on": false,
  "bluetooth_connected": true,
  "obstacle_detected": false,
  "error_code": null,
  "error_message": null,
  "warnings": [],
  "command_log": [{"t": "…", "cmd": "F", "ack": "K"}]
}
```
`action_state` enum (document in CONTRACTS so Member 3 can build badges):
`IDLE, PLANNING, NAVIGATING, ARRIVED, SPRAYING, SAFETY_HOLD, OBSTACLE_BLOCKED, COMPLETED, COMMUNICATION_ERROR` + **`PLANNING_ERROR`** (added: no reachable standoff / invalid input / robot not detected; distinguished by `error_code`).
`error_code` enum: `INVALID_INPUT, ROBOT_NOT_DETECTED, ROBOT_IN_FIRE_CELL, NO_REACHABLE_STANDOFF, CONFIG_ERROR, ACK_TIMEOUT, BT_DISCONNECTED, OBSTACLE`.
State-file writing: **atomic** (write temp file in same dir, then `os.replace`) so the dashboard never reads half a file. Also never crash the main loop if the write fails (log it).

### 4.3 Bluetooth protocol (Member 2 ↔ Member 4) → `docs/ARDUINO_CONTRACT.md`
| Byte | Dir | Meaning |
|---|---|---|
| `F` | PC→Ard | Forward exactly 1 cell (calibrated by M4) |
| `L` / `R` | PC→Ard | Turn 90° left / right |
| `S` | PC→Ard | Emergency stop (motors off) |
| `W` / `X` | PC→Ard | Pump ON / OFF (**not** `W1/W0`) |
| `K` | Ard→PC | Command completed, ready |
| `O` | Ard→PC | Obstacle < 15 cm; motors already stopped by Arduino |
| `B` | Ard→PC | Flame confirmed in front of nozzle |

Link: HC-05, 9600 baud, 8N1, no line terminators. The contract must list the questions M4 has to answer (see Section 9: does `K` follow `S/W/X`? what does `F` do when `O` triggers mid-move? is pump auto-cut when the flame disappears? watchdog?). Arduino local safety (ultrasonic stop, flame confirm) works even if the laptop is silent.

### 4.4 Shared config schema (Member 2 adds the italic namespaces)
```jsonc
{
  "_status": "EXAMPLE_UNAPPROVED - replace with the team's real map",
  "grid": {
    "size": 6,                       // 5 or 6
    "cell_cm": 25,                   // 30 for 5x5, 25 for 6x6
    "walls": [[0,0,0,0,0,0], ...]    // size x size, 0 free / 1 wall
  },
  "zones": {
    "electrical_room": {"cells": [[0,4],[0,5],[1,4],[1,5]], "weight": 10, "water_allowed": false},
    "food_court":      {"cells": [[2,3],[2,4],[2,5],[3,3],[3,4],[3,5]], "weight": 6, "water_allowed": true},
    "main_exit":       {"cells": [[5,2],[5,3]], "weight": 8, "water_allowed": true},
    "default":         {"weight": 1, "water_allowed": true}      // cells in no named zone
  },
  "priority": {"_status": "EXAMPLE_UNAPPROVED", "w1": 3.0, "w2": 2.0, "w3": 1.0},
  "navigation": {"approach_when_water_forbidden": false, "skip_water_forbidden_if_alternatives": false, "min_fire_conf": 0.0},
  "controller": {"settle_time_s": 0.5, "robot_lost_grace_frames": 3, "max_obstacle_replans": 3, "tick_interval_s": 0.5},
  "bluetooth": {"enabled": true, "mock": true, "port": "COM5", "baudrate": 9600, "timeout": 1, "write_timeout": 1,
                "ack_timeout_s": {"F": 6, "L": 4, "R": 4, "S": 2, "W": 2, "X": 2}},
  "vision": {"source": "mock", "scenario": "one_fire"},
  "output": {"state_path": "shared/state.json", "mirror_path": "outputs/navigation_state.json"}
}
```
`"port": "COM5"` is an example only. Loader validates: square matrix matching `size`, only 0/1, zone cells in bounds and not walls, weights numeric, `baudrate == 9600` warning if different, unknown keys warned not fatal.

---

## 5. State Machine (`controller/state_machine.py`)

States: `IDLE, PLANNING, NAVIGATING, ARRIVED, SPRAYING, SAFETY_HOLD, OBSTACLE_BLOCKED, COMPLETED, COMMUNICATION_ERROR` (+ `PLANNING_ERROR` surfaced from the planner).

| From | Event | To | Action |
|---|---|---|---|
| IDLE | vision FIRE + reachable + water ok | PLANNING→NAVIGATING | plan, send first cmd |
| IDLE/any | selected zone `water_allowed=false` | SAFETY_HOLD | send `S` if moving; never `W` |
| NAVIGATING | `K` | NAVIGATING | wait settle, fresh vision, re-plan, next cmd |
| NAVIGATING | at standoff + facing fire | ARRIVED | — |
| ARRIVED | water_allowed & interlock ok | SPRAYING | send `W` |
| SPRAYING | `B` | SPRAYING | record `flame_confirmed=true` |
| SPRAYING | fire cluster cleared in vision | COMPLETED | send `X` |
| any moving | `O` | OBSTACLE_BLOCKED | stop issuing moves; mark blocked cell (temp) ; replan after clear or up to `max_obstacle_replans` |
| any | ack timeout / disconnect | COMMUNICATION_ERROR | best-effort `S`(+`X`); no retry; require fresh pose to resume |
| any | robot lost > grace frames | PLANNING_ERROR (ROBOT_NOT_DETECTED) | `S` if moving |
| SPRAYING/ARRIVED | state change away from spraying | — | **always send `X` when leaving SPRAYING** |
| COMPLETED | no fire | IDLE | — |

Pump interlock (centralized in one function `may_send(cmd, state, decision)`): `W` allowed only when `state == ARRIVED/SPRAYING` AND `water_allowed` AND robot at standoff AND facing fire AND no active comm error. Any violation → `PumpInterlockError`, logged, command not sent.

---

## 6. Safety Invariants (each needs a test)

1. Robot path never contains a fire cell, wall cell, or out-of-bounds cell.
2. `W` is never sent when `water_allowed == false` (planner AND controller AND sender level).
3. `W` is never sent before arrival at the standoff and facing the fire.
4. `X` is sent whenever spraying stops for ANY reason (fire cleared, comm error, obstacle, safety hold, shutdown).
5. No movement command is sent while a previous movement is un-acked (except `S`).
6. A timeout never triggers an automatic movement retry.
7. Unknown/invalid robot pose → no movement.
8. Real BT failure → explicit error, never silent mock.
9. `W1/W0` or any non-protocol string is rejected.
10. On `O`: no further movement until replanned from fresh vision.
11. `main.py` always disconnects BT and sends `X`/`S` in `finally` on exit/Ctrl-C.

---

## 7. Mock Vision & Scenarios (all labeled `"_mock": true`)

`MockVisionProvider(world_or_scenario)` returns dicts of the exact §4.1 shape (plus an ignorable `"_mock": true` key). Scenarios in `scenarios.py` (each a function returning grid overrides + vision state, with a docstring stating the expected decision):

1. `one_fire` 2. `two_separate_fires` 3. `large_cluster` 4. `electrical_room_fire` 5. `blocked_corridor` (fire reachable only after rerouting) 6. `unreachable_fire` (enclosed by walls) 7. `missing_robot` 8. `no_fire` 9. `different_zone_weights` — plus extras: `smoke_only`, `fire_on_wall_invalid`, `robot_on_fire_cell`, `fire_clears_mid_run`, `obstacle_mid_path`, `5x5_grid`.

Include a scripted `StepSequence` provider (list of vision states over time) for tests, and the `SimulatedWorld`-driven provider for closed-loop runs.

---

## 8. Milestones (execute one at a time; stop after each)

| # | Deliverable | Acceptance (all must be true) |
|---|---|---|
| **M0** | Scaffold, `.cursor/rules`, `docs/REQUIREMENTS_CHECKLIST.md`, `docs/CONTRACTS.md`, `docs/OPEN_QUESTIONS.md`, `config.json`, `config_loader.py`, `models.py`, `pytest.ini`, `.gitignore`, venv instructions | `pytest -q` runs (even 0 tests), config loads & validates, bad config raises clear errors |
| **M1** | `grid.py`, `clustering.py` + tests | 4-dir adjacency verified; diagonals NOT merged; zone assignment; 5×5 and 6×6; deterministic cluster IDs |
| **M2** | `pathfinding.py`, standoff selection, `priority.py` + tests | shortest path proven on hand-made grids; walls/fire avoided; unreachable returns clean result; tie-breaks deterministic (run same input 100× → same output) |
| **M3** | `command_translator.py` + tests | all 4 headings × 4 directions; 180° = `R,R`; heading updated; final face-the-fire turn; straight lines = only `F` |
| **M4** | `planner.py::compute_decision` + validation + output schema + tests | every scenario in §7 yields the documented decision; pure (no I/O); never raises; schema keys always present; electrical room → `SAFETY_HOLD` with no `W` |
| **M5** | `transport.py`, `bt_sender.py`, `mock_arduino.py` + tests | validation; K/O/B parsing incl. coalesced `KB`; timeout → TIMEOUT; no retry; disconnect handling; real-mode failure raises (no mock fallback); real-mode path tested with a fake `serial.Serial` (monkeypatch) — no hardware |
| **M6** | `world.py`, `mock_vision.py`, `scenarios.py` + tests | world applies F/L/R correctly, walls → `O`, fire ahead → `B`; vision reflects new pose |
| **M7** | `state_machine.py`, `main.py` + tests | all transitions in §5; pump interlock; atomic JSON write; `--scenario`, `--config`, `--mock-bt/--real-bt`, `--max-ticks`, `--once` CLI flags; clean shutdown |
| **M8** | `test_integration.py` end-to-end | full run per scenario: vision → plan → commands → mock ack → pose update → spray → `X` → COMPLETED; fault-injected runs (timeout, obstacle, disconnect) end in the right safe state |
| **M9** | `README.md`, `ARDUINO_CONTRACT.md`, `HC05_WINDOWS_PAIRING.md`, final checklist, integration hand-off notes | every checklist item ticked or explicitly "blocked on hardware/team"; README run commands actually executed and verified |

**Test matrix (must exist by M8):** clustering; multi-fire priority; BFS shortest path; blocked corridors; standoff selection; electrical-room safety; 4 headings; 180° turns; invalid input; missing robot; mock BT transmission; `K` ack; `O` response; `B` recording; timeout; pump interlock; full E2E; determinism; config validation; atomic state write; `W1/W0` rejected; 5×5 and 6×6; fire on robot cell; fire on wall.

---

## 9. Open Questions for the Team (write into `docs/OPEN_QUESTIONS.md` with the default Member 2 will use)

**For all / Member 3 (shared config owners)**
- Q1. Who owns the real wall matrix and zone→cell mapping? (default: example map, labeled unapproved.)
- Q2. If the highest-priority fire is in the electrical room (no water), should the robot hold forever, or fight the next fire that allows water? (default: spec-literal `SAFETY_HOLD`; flag exists to change.)
- Q3. Dashboard reads `shared/state.json` or an API? Which fields does it need beyond §4.2? (default: JSON file, schema v1.)
- Q4. Real priority weights and zone weights? (default: example, unapproved.)

**For Member 1**
- Q5. Does `robot` always exist (with `detected:false`) or can the key be absent? Frame-to-frame latency? Can `heading` be missing when `detected:true`? (default: defensive validation.)
- Q6. Is fire `conf` already thresholded after temporal voting? (default: `min_fire_conf = 0`.)
- Q7. Can `get_vision_state` also accept `frame=None` for testing? (default: provider takes optional frame.)

**For Member 4 (Arduino)**
- Q8. Does Arduino reply `K` after `S`, `W`, `X`, or only after `F/L/R`? (default: `K` after every command; sender configurable.)
- Q9. When `O` fires mid-`F`, is the robot guaranteed stopped, and is a `K` also sent? (default: `O` only, no `K`.)
- Q10. Does the Arduino require the IR flame sensor to confirm before honoring `W`, and does it auto-stop the pump when flame disappears? Is there a pump watchdog timeout? (default: laptop still sends `X`; no assumption about auto-stop.)
- Q11. Is `B` sent once or continuously while flame is visible? (default: handle repeats idempotently.)
- Q12. Turn/forward durations (so ack timeouts are realistic). (default: example timeouts.)

**For Member 5**
- Q13. Which way does the robot face at the start, and which side is the ArUco "front"? Is the nozzle exactly on the forward axis? (default: heading = nozzle direction.)

---

## 10. Integration Plan (what changes later — and what must NOT)

| Member | Swap | Code change allowed |
|---|---|---|
| M1 | `vision.source: "detector"` in config | none in `navigation/`; `main.py` only imports the provider |
| M3 | Dashboard reads `state.json`; Simulation Mode calls `compute_decision()` and can reuse `simulation/world.py` | none; contract is versioned (`schema_version`) |
| M4 | `bluetooth.mock: false`, real `port` | none; only config. Adjust `ack_timeout_s` after real calibration |
| M5 | Real map into `shared/config.json` | none; config only |

**Rule:** if integrating requires editing `planner.py`, `pathfinding.py`, `command_translator.py`, or `state_machine.py`, the interface design failed — stop and fix the contract instead.

---

## 11. README Must Contain
Architecture diagram; every file/module and its job; install + venv (Windows PowerShell commands); run in mock mode; run in real mode; HC-05 pairing on Windows (add device, PIN usually `1234` or `0000`, then Device Manager / Bluetooth settings → *More Bluetooth options → COM Ports* tab → use the **Outgoing** port; HC-05 data mode runs at 9600 baud); config variable reference table; function reference for public API; the three contracts; safety rules (§6); troubleshooting (wrong COM port, port busy/already open, access denied, no ack, garbage bytes, Windows delay after pairing, robot drifting vs vision pose); testing instructions with the real pytest output; explicit "NOT verified on physical hardware" section; W/X vs W1/W0 note.

---

## 12. Definition of Done
- All milestones M0–M9 complete; `pytest -q` fully green with real output shown.
- `python main.py --scenario one_fire --mock-bt` runs a closed-loop simulation to `COMPLETED` and writes a valid state file.
- Every safety invariant in §6 has at least one test.
- No hardware needed for any test.
- Open questions documented; every assumption labeled.
- README accurate: nothing claimed that wasn't run.
