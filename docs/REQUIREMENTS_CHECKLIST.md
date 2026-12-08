# Member 2 — Requirements Checklist

**Project:** Autonomous Fire-Fighting Robot for Malls  
**Subsystem:** Member 2 — Navigation, Priority & Bluetooth Controller  
**Primary specs:** (1) Technical Documentation PDF, (2) Team Playbook PDF  
**Conflict rule:** Where the two disagree, the **Playbook wins**. Every disagreement is logged (see Discrepancies and Open Questions below).  
**Data rule:** Arena map, zone cells, zone weights, priority weights, and timeouts in config are **EXAMPLE – UNAPPROVED** until the team replaces them. Never invent official project data.

**Source plan:** [`Member2_Cursor_Master_Plan.md`](../Member2_Cursor_Master_Plan.md)

---

## Status legend

| Status | Meaning |
|--------|---------|
| **Not started** | No implementation or test yet |
| **In progress** | Work started for the owning milestone |
| **Done** | Acceptance met **and** a real `pytest -q` run was shown (never fabricate results) |
| **Blocked on team** | Waiting on Members 1/3/4/5 or shared-config owners |
| **Blocked on hardware** | Needs physical HC-05 / Arduino / robot; mock path may still be Done |

Checkbox convention: `[ ]` = open, `[x]` = Done (or explicitly closed as blocked with a note).

---

## Current snapshot

| Item | State |
|------|--------|
| Milestone | **M9 complete (software-verified, mock-only)** — M0–M9 software complete; physical hardware & team config approval remain open. |
| Project directory | Full Member 2 stack (`shared/`, `navigation/`, `bluetooth/`, `controller/`, `simulation/`, `main.py`, `tools/bt_console.py`), CI workflow (`.github/workflows/tests.yml`), frozen schema golden file (`tests/golden/schema_v1.json`), complete docs (`README.md`, `CONTRACTS.md`, `ARDUINO_CONTRACT.md`, `HC05_WINDOWS_PAIRING.md`, `INTEGRATION_GUIDE.md`, `OPEN_QUESTIONS.md`, `COVERAGE_NOTES.md`, `VERIFICATION_LOG.md`), and M0–M9 test suites. |
| `pytest -q` | **363 passed** (2026-12-08, `.venv`, exit code 0). Output below. |
| Physical robot / real BT | **Not verified.** All tests run without physical HC-05, Arduino, or camera hardware. |
| This checklist approval | Approved, including the six extra test-matrix rows below. |

### M9 `pytest -q` output

Command: `.\.venv\Scripts\python.exe -m pytest -q`

```
........................................................................ [ 20%]
........................................................................ [ 40%]
........................................................................ [ 60%]
........................................................................ [ 80%]
........................................................................ [100%]
363 passed in 39.78s
```

---

## Requirements (R1–R22)

| ID | Requirement | Source | Milestone | Acceptance note | Status |
|----|-------------|--------|-----------|-----------------|--------|
| R1 | Grid is 5×5 (30 cm cells) or 6×6 (25 cm cells), arena 150×150 cm | Tech p2, Playbook p1 | M1 | Grid supports both sizes; cell_cm matches size | [x] Done — `navigation/grid.py` + `tests/test_grid.py` |
| R2 | Coordinates `[row, col]`, `[0,0]` = top-left = North-West | Playbook Rule 1 | M1 | Documented + enforced in Grid helpers | [x] Done — `navigation/grid.py` + `tests/test_grid.py` |
| R3 | Headings `N/E/S/W` (N = up, E = right, S = down, W = left) | Playbook Rule 1 | M1 | Heading enum + rotation/step helpers | [x] Done — `Heading` + `step`/`turn_left`/`turn_right`/`direction_between` tested |
| R4 | Wall matrix `0 = free`, `1 = wall`; zones `electrical_room`, `food_court`, `main_exit` in `shared/config.json` | Playbook Rule 2 | M0 (schema), M1 (model) | Config schema + Grid/zone assignment | [x] Done — M0 schema/loader (`EXAMPLE_UNAPPROVED`) + M1 `Grid` zone lookup & multi-zone rule |
| R5 | Connected-components clustering of adjacent fire cells | Playbook M2 step 1 | M1 | 4-dir only; diagonals not merged; deterministic IDs | [x] Done — `navigation/clustering.py` + `tests/test_clustering.py` |
| R6 | `Priority = w1·Zone_Weight + w2·Fire_Size − w3·BFS_Distance`, pick highest | Tech p2, Playbook M2 step 2 | M2 | Deterministic tie-breaks; unreachable excluded | [x] Done — `navigation/priority.py` + `tests/test_priority.py` |
| R7 | Safe standoff = nearest free corridor cell adjacent to the fire; never enter flames | Playbook M2 step 3 | M2 | Path never contains fire/wall/OOB cells | [x] Done — `navigation/priority.py` + `navigation/pathfinding.py` + S1 property tests |
| R8 | `water_allowed == false` → `action_state = "SAFETY_HOLD"`, never send `W` | Playbook M2 step 3 | M4 | Planner + controller + sender interlock | [x] Done — enforced across planner (`compute_decision`), controller (`may_send_water`), and sender (`pump_permitted`) |
| R9 | BFS from robot cell to standoff; compare heading to next step → `F/L/R` | Playbook M2 step 4 | M2 (BFS), M3 (commands) | Shortest path + command translator incl. face-fire | [x] Done — M2 BFS (`navigation/pathfinding.py`) + M3 `F/L/R` & face-fire translator (`navigation/command_translator.py`) |
| R10 | On arrival send `W` until fire clears, then `X` | Playbook M2 step 4 | M4 / M7 | ARRIVED → SPRAYING → COMPLETED with `X` | [x] Done — `ARRIVED` (`"W"`) → `SPRAYING` → `COMPLETED` (`"X"`) → `IDLE` verified in `controller/state_machine.py` + `tests/test_state_machine.py` |
| R11 | `pyserial`, HC-05, 9600 baud, 1 ASCII byte per command, `mock=True` mode | Playbook M2 step 5 + Rule 3 | M0 (notes), M5 | Canonical key `bluetooth.mock`; real failure never falls back to mock | [x] Done — `bluetooth/transport.py` & `bluetooth/bt_sender.py` (lazy `pyserial`, 9600 baud, 1 ASCII byte, no mock fallback; physical HC-05 not verified) |
| R12 | Laptop→Arduino: `F L R S W X`. Arduino→Laptop: `K O B` | Playbook §4 | M0 (contract), M5 | Reject `W1`/`W0`; document in CONTRACTS | [x] Done — enforced in `BluetoothSender` & tested in `tests/test_bluetooth.py` |
| R13 | `compute_decision(vision_state) -> dict` in `navigation/planner.py` | Playbook M2 | M4 | Pure function; no I/O; never raises | [x] Done — `navigation/planner.py` (re-exported in `navigation/__init__.py`); pure, no I/O, 250-input fuzz tested |
| R14 | Output JSON to M3: `action_state, selected_fire_zone, target_standoff_cell, path, next_command, water_allowed` (+ schema v1 extras) | Playbook M2 hand-off | M4 | Required keys always present (`null` not omission) | [x] Done — all `DECISION_KEYS` always present and strict-JSON serializable |
| R15 | Input from M1: `{status, fire_cells, robot}` shape | Playbook M1 hand-off | M4 | Defensive validation; bad cells → warnings | [x] Done — structural errors → `INVALID_INPUT`; bad fire cells dropped with `warnings` |
| R16 | Member 3 Simulation Mode can call `compute_decision()` step-by-step | Playbook M3 step 2 | M7 | Planner stays importable and pure | [x] Done — `navigation` AST-verified isolated from `simulation/`, and step-by-step `compute_decision()` calls over `SimulatedWorld` verified in `tests/test_simulation.py` |
| R17 | Dashboard reads live state from `main.py` via shared `state.json` (or API) | Playbook M3 step 1 | M0 (path), M7 | Default `shared/state.json`; mirror `outputs/navigation_state.json`; atomic write | [x] Done — `AtomicStateWriter` writes `output.state_path` and mirrors to `output.mirror_path` via same-dir temp file + `os.replace` (`tests/test_state_writer.py`) |
| R18 | Dashboard shows a command log | Playbook M3 step 1 | M7 | `command_log` in state output | [x] Done — bounded sender `command_log` merged and written on every controller tick |
| R19 | Test alone with fake vision JSONs: 1 fire, 2 fires/zone weights, electrical room, blocked corridor | Playbook M2 test | M4 (unit), M8 (E2E) | Scenarios in §7 yield documented decisions | [x] Done — verified in M4 `tests/test_planner.py`, M6 `tests/test_simulation.py`, M7 `tests/test_main.py`, and M8 `tests/test_integration.py` (all 15 scenarios + 200-seed soak) |
| R20 | Integration: `main.py` with `mock_bt=True`; then real COM, `mock_bt=False` | Playbook §5 | M7 (CLI), M8 (E2E) | CLI flags; mock closed-loop verified; real BT config-only | [x] Blocked on hardware (real COM step) — **mock part Done** (`main.py --scenario one_fire --mock-bt`, `tests/test_main.py`, `tests/test_bt_console.py`); real HC-05 COM hardware step blocked on hardware |
| R21 | Arduino keeps ultrasonic stop (`O`) and flame (`B`) independent of the laptop | Playbook M4, Tech p2 | M5 | Contract + mock behavior; laptop does not replace local safety | [x] Blocked on hardware (firmware verification) — mock behavior covered (`tests/test_bluetooth.py`, `tests/test_integration.py`) and firmware contract documented in `docs/ARDUINO_CONTRACT.md`; physical Arduino verification blocked on hardware |
| R22 | Do not retrain CNN, no second camera — out of scope for M2 | Tech p2 | M4 / M9 | Scope stated in README; no vision training code | [x] Done — scope explicitly stated in `README.md` §1; no CNN training or second-camera code |

---

## Spec discrepancies (D1–D7)

Decisions are stated in the master plan. Until they are written into README / CONTRACTS / code, they remain open documentation tasks.

| ID | Discrepancy | Decision (Member 2 default) | Status |
|----|-------------|----------------------------|--------|
| D1 | Tech: pump `W1`/`W0`; Playbook: `W`/`X` | Use **W/X** only; reject `W1`/`W0` | [x] Done — documented in `docs/CONTRACTS.md` and `README.md`, and enforced at sender level (`InvalidCommandError`, S9). |
| D2 | Playbook path `navigation/bt_sender.py` vs `bluetooth/` | Real code in `bluetooth/bt_sender.py`; thin re-export shim at Playbook path | [x] Done — shim in `navigation/bt_sender.py` verified to expose identical objects (`tests/test_bluetooth.py`). |
| D3 | Playbook `shared/state.json` vs `outputs/navigation_state.json` | Configurable `output.state_path`; default `shared/state.json`; also mirror to `outputs/navigation_state.json` | [x] Blocked on team — atomic writer + mirror path implemented (`tests/test_state_writer.py`); waiting on Member 3 confirmation (Q3) |
| D4 | Playbook `mock_bt=True` vs `bluetooth.mock` | Canonical `bluetooth.mock`; also accept top-level `mock_bt` (warn if both disagree) | [x] Done — loader implements the alias; disagreement keeps `bluetooth.mock` and logs a warning. Covered by tests. |
| D5 | Mock “prints commands” vs mock Arduino with `K`/`O`/`B` | Do both: echo to log **and** simulated Arduino replies | [x] Done — `MockArduinoTransport` echoes commands to `fire_robot.bluetooth` logger and replies with simulated `K`/`O`/`B`. |
| D6 | Zone→cell mapping never defined in either PDF | Define `zones` in config; **flag for team approval** | [x] Blocked on team — `zones` defined in `shared/config.json` as `EXAMPLE_UNAPPROVED`; awaiting team map approval (Q1) |
| D7 | Playbook: `shared/config.json` is team-owned | M2 only **adds** namespaces (`bluetooth`, `priority`, `navigation`, `controller`, `output`); never rename `grid`/`zones` without agreement | [x] Blocked on team — loader preserves unknown keys and never renames `grid`/`zones` (`tests/test_config_loader.py`); ownership remains with team |

---

## Safety invariants (Section 6)

Each invariant must be enforced in code **and** covered by at least one test.

| # | Invariant | Status |
|---|-----------|--------|
| S1 | Robot path never contains a fire cell, wall cell, or out-of-bounds cell | [x] Done — enforced in `bfs_path` / `select_target` and verified across walled scenarios in `tests/test_bfs.py` & `tests/test_priority.py` |
| S2 | `W` is never sent when `water_allowed == false` (planner **and** controller **and** sender) | [x] Done — enforced and tested at all three layers: planner (`test_planner.py`), controller `may_send_water` (`test_state_machine.py`), and sender `pump_permitted` (`test_bluetooth.py`) |
| S3 | `W` is never sent before arrival at the standoff **and** facing the fire | [x] Done — planner only suggests `W` at standoff + facing fire, `may_send_water` independently checks standoff + `is_facing_fire`, and sender blocks `W` until permitted |
| S4 | `X` is sent whenever spraying stops for **any** reason (fire cleared, comm error, obstacle, safety hold, shutdown) | [x] Done — verified on fire cleared, ack timeout, disconnect, async obstacle, `SAFETY_HOLD`, `SPRAY_TIMEOUT` watchdog, `shutdown()`, `KeyboardInterrupt`, and unexpected `step()` exceptions (with per-tick `X` retry on timeout) |
| S5 | No movement command is sent while a previous movement is un-acked (except `S`) | [x] Done — controller sends at most 1 command per tick and waits for ack (`test_state_machine.py`), and sender FIFO queue blocks `F/L/R/W` while pending (`test_bluetooth.py`) |
| S6 | A timeout never triggers an automatic movement retry | [x] Done — `wait_for_ack` returns `TIMEOUT` without resending, `UncertainStateError` blocks `F/L/R`, and controller enters `COMMUNICATION_ERROR` requiring `resync_frames` stable poses before `clear_uncertain()` |
| S7 | Unknown/invalid robot pose → no movement | [x] Done — planner never emits `F/L/R` on missing/invalid pose, and controller holds during `robot_lost_grace_frames` / `VISION_ERROR` before escalating with `S` (if moving) and zero movement |
| S8 | Real BT failure → explicit error, never silent mock fallback | [x] Done — `BluetoothConnectionError` raised on real open/I/O failure or `enabled=false`; `MockArduinoTransport` is never instantiated (`test_bluetooth.py`, `test_main.py`) |
| S9 | `W1`/`W0` or any non-protocol string is rejected | [x] Done — `InvalidCommandError` rejects `W1`, `W0`, lowercase, multi-char, `bytes`, `None`, and ints with zero bytes written |
| S10 | On `O`: no further movement until replanned from fresh vision | [x] Done — controller stops movement, marks ahead cell blocked with TTL, waits `settle_time_s`, and replans from fresh vision up to `max_obstacle_replans` (`test_state_machine.py`) |
| S11 | `main.py` always disconnects BT and sends `X`/`S` in `finally` on exit/Ctrl-C | [x] Done — idempotent `controller.shutdown()` runs in `finally` and on `KeyboardInterrupt`/`SIGTERM` (`test_main.py`, `test_state_machine.py`) |

---

## Milestone gates (M0–M9)

Execute **one milestone at a time**. After each: run `pytest -q`, paste real output, tick items here, and stop for review.

### M0 — Scaffold & contracts

| Acceptance | Status |
|------------|--------|
| Scaffold dirs, `.cursor/rules/member2.mdc`, docs stubs as planned for M0 | [x] Done |
| `docs/REQUIREMENTS_CHECKLIST.md` exists (this file) | [x] Done — approved |
| `docs/CONTRACTS.md`, `docs/OPEN_QUESTIONS.md` | [x] Done |
| `shared/config.json` (EXAMPLE_UNAPPROVED), `config_loader.py`, `models.py` | [x] Done |
| `pytest.ini`, `.gitignore`, venv instructions | [x] Done — venv steps are in `README.md` (full README remains M9) |
| `pytest -q` runs (even with 0 tests) | [x] Done — 29 passed in 0.18s |
| Config loads & validates; bad config raises clear errors | [x] Done — `ConfigError` names the key path |

### M1 — Grid & clustering

| Acceptance | Status |
|------------|--------|
| `navigation/grid.py`, `navigation/clustering.py` + tests | [x] Done — `tests/test_grid.py` and `tests/test_clustering.py` |
| 4-dir adjacency verified; diagonals **not** merged | [x] Done |
| Zone assignment; 5×5 and 6×6 | [x] Done — incl. multi-zone rule (AND `water_allowed`, max `weight`, alphabetical tie-break) |
| Deterministic cluster IDs | [x] Done — ordered by smallest `(row, col)` cell, verified 100× |

### M2 — Pathfinding, standoff, priority

| Acceptance | Status |
|------------|--------|
| `pathfinding.py`, standoff selection, `priority.py` + tests | [x] Done — `tests/test_bfs.py` and `tests/test_priority.py` |
| Shortest path proven on hand-made grids | [x] Done — compared `bfs_path` length against `bfs_distance_map` across walled 5×5 & 6×6 grids |
| Walls/fire avoided; unreachable returns clean result | [x] Done — S1 property tests + `NO_REACHABLE_STANDOFF` |
| Tie-breaks deterministic (same input 100× → same output) | [x] Done — 100× determinism verified for BFS and `select_target` |

### M3 — Command translator

| Acceptance | Status |
|------------|--------|
| `command_translator.py` + tests | [x] Done — `tests/test_command_translator.py` |
| All 4 headings × 4 directions | [x] Done — all 16 `(heading, step_dir)` combinations tested |
| 180° = `R,R`; heading updated | [x] Done — intermediate and final poses verified after every command |
| Final face-the-fire turn; straight lines = only `F` | [x] Done — single-cell and multi-cell cluster facing + pure `F` straight lines verified |

### M4 — Planner (`compute_decision`)

| Acceptance | Status |
|------------|--------|
| `planner.py::compute_decision` + validation + output schema + tests | [x] Done — `navigation/planner.py` + `tests/test_planner.py` |
| Every scenario in plan §7 yields the documented decision | [x] Done — unit-tested on hand-made walled 5×5 & 6×6 configs |
| Pure (no I/O); never raises | [x] Done — verified with `open`/`sleep` blocked, input immutability, 100× determinism, and 250-input fuzzing |
| Schema keys always present | [x] Done — all 24 `DECISION_KEYS` verified + `json.dumps(..., allow_nan=False)` |
| Electrical room → `SAFETY_HOLD` with no `W` | [x] Done — verified across stationary, moving, `pump_on`, and `approach_when_water_forbidden` modes |

### M5 — Bluetooth layer

| Acceptance | Status |
|------------|--------|
| `transport.py`, `bt_sender.py`, `mock_arduino.py` + tests | [x] Done — `bluetooth/` + `navigation/bt_sender.py` shim + `tests/test_bluetooth.py` |
| Command validation; K/O/B parsing incl. coalesced `KB` | [x] Done — incl. `O` beating `K`, async `B` preservation, duplicate `K`, and garbage byte filtering |
| Timeout → TIMEOUT; no retry | [x] Done — `FakeClock` verified; `uncertain=True` blocks `F/L/R` until `clear_uncertain()` |
| Disconnect handling; real-mode failure raises (no mock fallback) | [x] Done — `DISCONNECTED` / `BluetoothConnectionError` verified; zero mock fallback |
| Real-mode path tested with fake `serial.Serial` (monkeypatch) — no hardware | [x] Done — constructor args, `reset_input_buffer`, `b"F"` write, partial-write failure, and idempotent `close` verified |

### M6 — Simulation world & mock vision

| Acceptance | Status |
|------------|--------|
| `world.py`, `mock_vision.py`, `scenarios.py` + tests | [x] Done — `simulation/` + `tests/test_simulation.py` (15 validated scenarios + AST import-isolation test) |
| World applies F/L/R correctly | [x] Done — all 4 headings, L/R rotations, spray ticks, violations, and `wasted_spray` verified |
| Walls → `O`; fire ahead → `B` | [x] Done — walls, OOB, and `hidden_obstacles` → `O`; `flame_ahead()` → `B` verified directly and via `MockArduinoTransport` |
| Vision reflects new pose | [x] Done — `MockVisionProvider` reflects live pose/fire changes + `StepSequenceProvider` verified |

### M7 — Controller & `main.py`

| Acceptance | Status |
|------------|--------|
| `state_machine.py`, `main.py` + tests | [x] Done — `controller/state_writer.py`, `controller/state_machine.py`, `main.py`, `tests/test_state_writer.py`, `tests/test_state_machine.py`, `tests/test_main.py` |
| All transitions in plan §5 | [x] Done — dedicated test per transition row in `tests/test_state_machine.py` |
| Pump interlock | [x] Done — `may_send_water` tested across all refusal conditions separately |
| Atomic JSON state write | [x] Done — same-dir temp file + `os.replace` + mirror path + non-fatal error handling verified |
| CLI: `--scenario`, `--config`, `--mock-bt`/`--real-bt`, `--max-ticks`, `--once` | [x] Done — incl. `--list-scenarios`, `--vision-source`, `--port`, `--camera-index`, `--tick-interval`, `--state-path`, `--log-level`, and `build_controller` |
| Clean shutdown (`finally`: disconnect, `X`/`S`) | [x] Done — verified on normal exit, runtime exception, and `KeyboardInterrupt`/`SIGTERM` |

### M8 — Integration tests

| Acceptance | Status |
|------------|--------|
| `test_integration.py` end-to-end | [x] Done — `tests/test_integration.py` + `tests/invariants.py` (`SafetyMonitor`) + `tests/test_invariants_self.py` + `tests/test_contracts.py` |
| Full run per scenario: vision → plan → commands → mock ack → pose update → spray → `X` → COMPLETED | [x] Done — all 15 scenarios verified with `SafetyMonitor` + livelock bound + dynamic world + M1/M3 contracts + 200-seed soak |
| Fault-injected runs (timeout, obstacle, disconnect) end in the right safe state | [x] Done — exhaustive per-step drop-ack, obstacle, and disconnect sweeps on `one_fire` and `large_cluster`, plus garbage/duplicate/delayed-ack/watchdog |

### M9 — Docs & hand-off

| Acceptance | Status |
|------------|--------|
| `README.md`, `ARDUINO_CONTRACT.md`, `HC05_WINDOWS_PAIRING.md` | [x] Done — plus `INTEGRATION_GUIDE.md`, `tools/bt_console.py`, and `.github/workflows/tests.yml` |
| Final checklist pass; integration hand-off notes | [x] Done — all rows audited and linked to verifying tests or marked blocked on hardware/team |
| Every checklist item ticked or explicitly “blocked on hardware/team” | [x] Done |
| README run commands actually executed and verified | [x] Done — recorded in `docs/VERIFICATION_LOG.md` + fresh GitHub clone verified |

---

## Test matrix (must exist by M8)

| Test topic | Status |
|------------|--------|
| Clustering | [x] Done — M1 `tests/test_clustering.py` |
| Multi-fire priority | [x] Done — M2 `tests/test_priority.py` |
| BFS shortest path | [x] Done — M2 `tests/test_bfs.py` |
| Blocked corridors | [x] Done — M2 `tests/test_bfs.py` & M4 `tests/test_planner.py` |
| Standoff selection | [x] Done — M2 `tests/test_priority.py` |
| Electrical-room safety | [x] Done — verified across planner (M4), sender (M5), controller (M7), and `build_controller` smoke tests |
| 4 headings | [x] Done — M3 `tests/test_command_translator.py` & M4 `tests/test_planner.py` |
| 180° turns | [x] Done — M3 `tests/test_command_translator.py` |
| Invalid input | [x] Done — M4 `tests/test_planner.py` (incl. 250-case fuzz suite) |
| Missing robot | [x] Done — M4 `tests/test_planner.py` (`detected=false` and `robot` key absent) |
| Mock BT transmission | [x] Done — M5 `tests/test_bluetooth.py` |
| `K` ack | [x] Done — M5 `tests/test_bluetooth.py` |
| `O` response | [x] Done — M5 `tests/test_bluetooth.py` |
| `B` recording | [x] Done — M5 `tests/test_bluetooth.py` |
| Timeout | [x] Done — M5 `tests/test_bluetooth.py` |
| Pump interlock | [x] Done — M5 sender `PumpInterlockError` & M7 controller `may_send_water` (`tests/test_state_machine.py`) |
| Full E2E | [x] Done — M8 `tests/test_integration.py` (`SafetyMonitor`, 15 scenarios, fault sweeps, dynamic world, 200-seed soak) + M7 `tests/test_main.py` |
| Determinism | [x] Done — 100× unit determinism (`test_clustering.py`, `test_bfs.py`, `test_priority.py`, `test_command_translator.py`, `test_planner.py`) + M8 E2E determinism (`test_integration.py`) |
| Config validation | [x] Done — M0 `tests/test_config_loader.py` & `tests/test_models.py` (+ M7 `ack_commands` & controller keys) |
| Atomic state write | [x] Done — M7 `tests/test_state_writer.py` + M8 `SafetyMonitor` per-tick strict-JSON check (`test_integration.py`) |
| `W1`/`W0` rejected | [x] Done — M0 `Command.parse` & M5 sender `InvalidCommandError` (`tests/test_bluetooth.py`) |
| 5×5 and 6×6 | [x] Done — M0–M8 unit, scenario, and 200-seed soak tests (`test_config_loader.py`, `test_grid.py`, `test_clustering.py`, `test_bfs.py`, `test_priority.py`, `test_planner.py`, `test_simulation.py`, `test_integration.py`) |
| Fire on robot cell | [x] Done — M4 `tests/test_planner.py` & M8 `test_integration.py` (`robot_on_fire_cell` -> `SAFETY_HOLD` + `"S"`) |
| Fire on wall | [x] Done — M1 `tests/test_clustering.py`, M4 `tests/test_planner.py`, and M8 `test_integration.py` (`fire_on_wall_invalid`) |
| `ARRIVED` only when at standoff AND facing fire | [x] Done — M3 translator, M4 planner, and M7 controller `may_send_water` interlock |
| `SAFE` / `SMOKE` status → no dispatch | [x] Done — M4 `tests/test_planner.py` |
| `robot_lost_grace_frames` behavior | [x] Done — M7 `tests/test_state_machine.py` |
| `max_obstacle_replans` limit | [x] Done — M7 `tests/test_state_machine.py` |
| `POSE_MISMATCH` warning when observed pose ≠ expected | [x] Done — M7 `tests/test_state_machine.py` |
| Sender-level rejection of `W` when interlock is violated | [x] Done — M5 `tests/test_bluetooth.py` (`PumpInterlockError`) |

---

## Open questions (Q1–Q14)

Defaults below are what Member 2 will implement until the team answers. Status = unanswered by the team (do not silently treat defaults as final team decisions).

### For all / Member 3 (shared config owners)

| ID | Question | Member 2 default | Status |
|----|----------|------------------|--------|
| Q1 | Who owns the real wall matrix and zone→cell mapping? | Example map, labeled unapproved | [x] Blocked on team |
| Q2 | If highest-priority fire is electrical (no water), hold forever or fight next water-allowed fire? | Spec-literal `SAFETY_HOLD`; config flags exist to change | [x] Blocked on team |
| Q3 | Dashboard reads `shared/state.json` or an API? Extra fields beyond schema v1? | JSON file, schema v1 | [x] Blocked on team |
| Q4 | Real priority weights and zone weights? | Example, unapproved | [x] Blocked on team |
| Q14 | Multi-zone fire cluster `zone` and `water_allowed` rule? | `water_allowed` = AND across touched zones; `zone` = highest weight (tie → alphabetical); unassigned = `"default"` | [x] Blocked on team |

### For Member 1

| ID | Question | Member 2 default | Status |
|----|----------|------------------|--------|
| Q5 | Does `robot` always exist (`detected:false`) or can the key be absent? Latency? Missing `heading` when `detected:true`? | Defensive validation | [x] Blocked on team |
| Q6 | Is fire `conf` already thresholded after temporal voting? | `min_fire_conf = 0` | [x] Blocked on team |
| Q7 | Can `get_vision_state` also accept `frame=None` for testing? | Provider takes optional frame | [x] Blocked on team |

### For Member 4 (Arduino)

| ID | Question | Member 2 default | Status |
|----|----------|------------------|--------|
| Q8 | Does Arduino reply `K` after `S`/`W`/`X`, or only after `F`/`L`/`R`? | `K` after every command; sender configurable | [x] Blocked on team |
| Q9 | When `O` fires mid-`F`, is robot guaranteed stopped, and is a `K` also sent? | `O` only, no `K` | [x] Blocked on team |
| Q10 | IR flame confirm before honoring `W`? Auto-stop pump when flame disappears? Pump watchdog? | Laptop still sends `X`; no assumption about auto-stop | [x] Blocked on team |
| Q11 | Is `B` sent once or continuously while flame is visible? | Handle repeats idempotently | [x] Blocked on team |
| Q12 | Turn/forward durations (realistic ack timeouts)? | Example timeouts in config | [x] Blocked on team |

### For Member 5

| ID | Question | Member 2 default | Status |
|----|----------|------------------|--------|
| Q13 | Initial facing / ArUco “front” / nozzle on forward axis? | Heading = nozzle direction | [x] Blocked on team |

---

## Definition of Done (Section 12)

| Criterion | Status |
|-----------|--------|
| All milestones M0–M9 complete | [x] Done (software-only; hardware bring-up Stages A–G remain blocked on hardware) |
| `pytest -q` fully green with **real** output shown | [x] Done — **363 passed** |
| `python main.py --scenario one_fire --mock-bt` runs closed-loop to `COMPLETED` and writes a valid state file | [x] Done — verified live (`EXIT=0`) and in `tests/test_main.py` |
| Every safety invariant (S1–S11) has at least one test | [x] Done — S1–S11 enforced and covered across M2–M8 test suites (`tests/invariants.py`) |
| No hardware needed for any test | [x] Done — 363 tests pass with zero hardware and zero real sleeps |
| Open questions documented; every assumption labeled | [x] Done — `docs/OPEN_QUESTIONS.md` covers Q1–Q14 and D1–D7; `EXAMPLE_UNAPPROVED` preserved |
| README accurate: nothing claimed that wasn’t run | [x] Done — all software commands verified in `docs/VERIFICATION_LOG.md`; hardware explicitly marked unverified |
| Physical robot **not** claimed to work | [x] Policy in force (no hardware verification claimed) |

---

## Agent ground rules (reminder)

1. Work milestone by milestone — never the whole project in one shot.  
2. After every milestone: `pytest -q` with real output; fix failures; never delete/weaken tests to pass.  
3. Pure Python 3.10+, stdlib + `pyserial` at runtime; `pytest` for dev; type hints; dataclasses/Enum; `logging` not bare `print` (mock-BT echo via logger/handler).  
4. Never invent official project data.  
5. Simulated vs real hardware modules stay separate; production imports simulation only via explicit injection in `main.py`.  
6. Never claim the physical robot works.  
7. Safety invariants enforced in code **and** tests.  
8. Every public function gets a docstring (inputs, outputs, failure behavior).

---

*M9 software milestones (M0–M9) are complete and mock-verified (`363 passed`). Hardware bring-up Stages A–G and team config answers (Q1–Q14) remain open.*
