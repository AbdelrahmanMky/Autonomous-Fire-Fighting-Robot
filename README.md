# Member 2 — Autonomous Fire-Fighting Robot (Navigation, Priority & Bluetooth)

Subsystem for the **Autonomous Fire-Fighting Robot for Malls** team project (Member 2: Navigation, Priority Scoring, State Machine, and HC-05 Bluetooth Control).

> **NOT VERIFIED ON PHYSICAL HARDWARE**  
> All 360+ automated tests pass in **software simulation only** (`MockArduinoTransport`, `SimulatedWorld`, fake `serial.Serial`, and fake `vision.detector`). Physical HC-05 pairing, real Arduino firmware responses, real OpenCV camera capture, real ArUco pose latency, and physical motor/pump timing have **not** been tested on hardware.

---

## 0. Full System Quick Start (all members, Windows cmd)

```bat
python -m pip install -r requirements.txt -r requirements-dev.txt
REM Dashboard only (select "Simulation Mode")
python run_system.py sim
REM main.py mock scenario + mock BT + dashboard
python run_system.py demo --scenario one_fire
REM Live webcam fire + virtual robot that drives cell by cell (mock BT, no hardware)
python run_system.py camera --camera 0 --virtual-robot 5,0,N
REM Camera + ArUco pose + real HC-05
python run_system.py hardware --port COM5 --camera 0
```

Open http://localhost:8501 and select **Live Mode** for `demo` / `camera` / `hardware`. `Ctrl+C` stops everything;
`main.py` still runs its normal shutdown (`X`, `S`, disconnect). `python run_system.py <mode> --dry-run` prints the
exact commands. The direct commands (`python main.py ...`, `streamlit run dashboard/app.py`) are unchanged.

| Module | Path | Notes |
|---|---|---|
| Dashboard + Simulation Mode | `dashboard/` | Reads `shared/state.json` (schema_v1), then legacy `shared/live_state.json`, plus `shared/latest_frame.jpg`. |
| RAG emergency co-pilot | `rag/` | Offline SOP retrieval; optional Gemini/Groq key. |
| Vision (Member 1) | `vision/detector.py` | `get_vision_state(frame)`; exports the HUD frame to `shared/latest_frame.jpg` (atomic, max 5 FPS). `VISION_VIRTUAL_ROBOT="row,col,HEADING"` is the start pose of a virtual robot; with `--mock-bt` it moves on every acknowledged `F`/`L`/`R` (`vision/virtual_robot.py`). With `--real-bt` the pose comes from ArUco only. |
| Config views | `shared/config_loader.py` / `shared/dashboard_config.py` | Member 2's strict validator (controller) / lenient render view (dashboard, RAG, vision). Same `shared/config.json`. |
| Launcher | `run_system.py` | `demo` also writes `shared/active_map.json` so Live Mode draws the scenario's own grid. |

Extra checks: `python tests/test_vision_detector.py`, `python tests/verify_rag_e2e.py`, `python tests/benchmark.py --assert`.

---

## 1. Project Purpose & Scope

Member 2 receives grid-space fire detections and robot pose from **Member 1** (Vision), plans the safest/highest-priority target and shortest path, translates moves into single-byte commands, transmits them over HC-05 Bluetooth to **Member 4** (Arduino), and publishes atomic schema-v1 JSON state for **Member 3** (Dashboard).

- **In scope:** Grid occupancy & zones (`5×5` 30 cm or `6×6` 25 cm), 4-connected fire clustering, multi-zone water-safety rules, priority scoring, deterministic BFS pathfinding, `F/L/R` + face-the-fire translation, pure `compute_decision()`, closed-loop `RobotController`, centralized pump interlocks, `pyserial` HC-05 sender, atomic state writer, mock simulation world/scenarios, and `tools/bt_console.py`.
- **Out of scope (R22):** No CNN retraining, no second camera, no computer-vision inference, no dashboard UI, and no Arduino firmware.

---

## 2. Architecture

```text
  Member 1 (vision/detector.py)          simulation/ (mock mode only, via main.py)
               \                                    /
                v                                  v
        +--------------------------------------------------+
        |         main.py  (build_controller / CLI)        |
        +--------------------------------------------------+
                 |                                |
                 v                                v
     +-----------------------+        +-----------------------+
     | controller/           |        | navigation/           |
     |  state_machine.py     |------->|  planner.py (PURE)    |
     |  (may_send_water)     |        |  grid / clustering /  |
     |  state_writer.py      |        |  pathfinding /        |
     +-----------------------+        |  priority / translator|
        |               |             +-----------------------+
        | atomic JSON   | 1 cmd/tick
        v               v
  shared/state.json   bluetooth/bt_sender.py  (shim: navigation/bt_sender.py)
  outputs/            ├── PySerialTransport   (real HC-05, 9600 8N1)
  navigation_state    └── MockArduinoTransport (software test tool only)
```

---

## 3. Repository Files & Responsibilities

| Path | Responsibility |
|---|---|
| `shared/config.json` | Team-shared config (`EXAMPLE_UNAPPROVED` map, zones, weights, timeouts, `COM5`). |
| `shared/config_loader.py` | Validates config shape/types (`ConfigError` with key path) and `mock_bt` alias. |
| `shared/models.py` | Schema-v1 `DECISION_KEYS`, `Heading`, `ActionState`, `ErrorCode`, `Command`, `AckResult`, `Cell`, `FireCluster`, `Decision`. |
| `navigation/grid.py` | `Grid` (`5×5`/`6×6`), `0=free`/`1=wall`, fixed `N,E,S,W` neighbors, rotation/step helpers, zone lookup. |
| `navigation/clustering.py` | 4-directional connected components, multi-zone `water_allowed` (AND) & `zone` (max weight, alphabetical tie-break), standoff candidates. |
| `navigation/pathfinding.py` | Pure FIFO `bfs_distance_map`, `bfs_path`, and `path_turn_count` in fixed `N,E,S,W` order. |
| `navigation/priority.py` | Single-BFS standoff selection and deterministic `w1*zone + w2*size - w3*dist` scoring. |
| `navigation/command_translator.py` | Modulo-4 rotation table (`180° = R,R`), `F/L/R` queue, face-the-fire turns, optional `Grid` validation (`TranslationError`). |
| `navigation/planner.py` | Pure `compute_decision(vision_state, config=None, context=None) -> dict` (never raises). |
| `navigation/bt_sender.py` | Thin Playbook-compatible re-export shim for `bluetooth/bt_sender.py` (D2). |
| `bluetooth/transport.py` | `Transport` Protocol and lazy-`pyserial` `PySerialTransport`. |
| `bluetooth/bt_sender.py` | `BluetoothSender`: FIFO pending-ack queue, `S`/`X` always permitted, `InvalidCommandError`, `AckPendingError`, `UncertainStateError`, `PumpInterlockError`. |
| `bluetooth/mock_arduino.py` | `MockArduinoTransport` & `MockFaults` (software test tool only, **not** firmware). |
| `controller/state_writer.py` | `AtomicStateWriter`: same-directory temp file + `os.replace`, `allow_nan=False`, mirror path. |
| `controller/state_machine.py` | `RobotController` closed-loop state machine and centralized `may_send_water` interlock. |
| `simulation/world.py` | `SimulatedWorld` virtual arena (`WorldHook` physics, multi-tick spray, `violations`). |
| `simulation/mock_vision.py` | `MockVisionProvider` and `StepSequenceProvider` matching `get_vision_state(frame)`. |
| `simulation/scenarios.py` | 15 named `"MOCK DATA:"` walled scenarios (`5×5` and `6×6`). |
| `main.py` | CLI entry point and `build_controller()` wiring (no silent mock fallback). |
| `tools/bt_console.py` | Manual real-link HC-05 bring-up console & `--ping` tool (never runs mock). |
| `docs/` | `CONTRACTS.md`, `ARDUINO_CONTRACT.md`, `HC05_WINDOWS_PAIRING.md`, `INTEGRATION_GUIDE.md`, `OPEN_QUESTIONS.md`, `REQUIREMENTS_CHECKLIST.md`, `COVERAGE_NOTES.md`, `VERIFICATION_LOG.md`. |
| `tests/` | Unit, contract (`golden/schema_v1.json`), `SafetyMonitor` (`invariants.py`), integration, and 200-seed soak tests. |

---

## 4. Installation & Virtual Environment (Python 3.10+)

### Windows PowerShell

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt -r requirements-dev.txt
```

### Git Bash (Windows)

```bash
python -m venv .venv
source .venv/Scripts/activate
python -m pip install -r requirements.txt -r requirements-dev.txt
```

Runtime dependency: `pyserial>=3.5`. Development dependencies: `pytest>=8.0`, `pytest-cov>=5.0`, `ruff>=0.8.0`.

---

## 5. Running the System

### Mock Mode (No Hardware)

List all 15 mock scenarios:

```powershell
.\.venv\Scripts\python.exe main.py --list-scenarios
```

Run any scenario end-to-end in closed-loop mock mode (writes `shared/state.json` and `outputs/navigation_state.json`):

```powershell
.\.venv\Scripts\python.exe main.py --scenario one_fire --mock-bt
.\.venv\Scripts\python.exe main.py --scenario two_separate_fires --mock-bt
.\.venv\Scripts\python.exe main.py --scenario large_cluster --mock-bt
.\.venv\Scripts\python.exe main.py --scenario electrical_room_fire --mock-bt
.\.venv\Scripts\python.exe main.py --scenario blocked_corridor --mock-bt
.\.venv\Scripts\python.exe main.py --scenario unreachable_fire --mock-bt
.\.venv\Scripts\python.exe main.py --scenario missing_robot --mock-bt
.\.venv\Scripts\python.exe main.py --scenario no_fire --mock-bt
.\.venv\Scripts\python.exe main.py --scenario different_zone_weights --mock-bt
.\.venv\Scripts\python.exe main.py --scenario smoke_only --mock-bt
.\.venv\Scripts\python.exe main.py --scenario fire_on_wall_invalid --mock-bt
.\.venv\Scripts\python.exe main.py --scenario robot_on_fire_cell --mock-bt
.\.venv\Scripts\python.exe main.py --scenario fire_clears_mid_run --mock-bt
.\.venv\Scripts\python.exe main.py --scenario obstacle_mid_path --mock-bt
.\.venv\Scripts\python.exe main.py --scenario five_by_five_grid --mock-bt
```

Single tick (`--once`) or bounded run (`--max-ticks`):

```powershell
.\.venv\Scripts\python.exe main.py --scenario one_fire --mock-bt --once
.\.venv\Scripts\python.exe main.py --scenario one_fire --mock-bt --max-ticks 200
```

### Real Hardware Mode (HC-05 + Detector Vision)

1. Pair the HC-05 on Windows and find the **Outgoing** COM port (see [`docs/HC05_WINDOWS_PAIRING.md`](docs/HC05_WINDOWS_PAIRING.md)).
2. Verify the serial link first with `tools/bt_console.py`:
   ```powershell
   .\.venv\Scripts\python.exe tools\bt_console.py --port COM5 --ping
   ```
3. Run with Member 1's `vision/detector.py` and real Bluetooth (`--real-bt` with `--vision-source mock` is refused with exit code `2`):
   ```powershell
   .\.venv\Scripts\python.exe main.py --vision-source detector --real-bt --port COM5 --camera-index 0
   ```

---

## 6. Configuration Reference (`shared/config.json`)

| Key | Type | Example / Default | Meaning | Status |
|---|---|---|---|---|
| `_status` | `str` | `"EXAMPLE_UNAPPROVED..."` | Marks unapproved example data | Required label |
| `grid.size` | `int` (`5` or `6`) | `6` | Arena dimension (`5×5` or `6×6`) | `EXAMPLE_UNAPPROVED` |
| `grid.cell_cm` | `int > 0` | `25` (`30` for `5×5`) | Physical cell width (cm) | `EXAMPLE_UNAPPROVED` |
| `grid.walls` | `list[list[0\|1]]` | All `0` (in shipped file) | `0 = free`, `1 = wall` | `EXAMPLE_UNAPPROVED` |
| `zones.<name>.cells` | `list[[r, c]]` | See `config.json` | Non-overlapping free cells in zone | `EXAMPLE_UNAPPROVED` |
| `zones.<name>.weight` | `float` | `10` / `6` / `8` / `1` | Zone priority weight | `EXAMPLE_UNAPPROVED` |
| `zones.<name>.water_allowed` | `bool` | `false` (`electrical_room`), `true` (others) | Whether water spraying is permitted | `EXAMPLE_UNAPPROVED` |
| `priority.w1`, `w2`, `w3` | `float` | `3.0`, `2.0`, `1.0` | Zone, fire-size, and BFS-distance weights | `EXAMPLE_UNAPPROVED` |
| `navigation.approach_when_water_forbidden` | `bool` | `false` | Hold in place vs approach standoff when `water_allowed=false` | Default |
| `navigation.skip_water_forbidden_if_alternatives` | `bool` | `false` | Skip `water_allowed=false` fire if water-allowed fire exists | Default |
| `navigation.min_fire_conf` | `float` `[0,1]` | `0.0` | Minimum fire confidence accepted | Default |
| `controller.settle_time_s` | `float >= 0` | `0.5` | Post-`K` camera settle wait (s) | `EXAMPLE_UNAPPROVED` |
| `controller.robot_lost_grace_frames` | `int >= 0` | `3` | Consecutive missing-pose frames tolerated before `PLANNING_ERROR` | Default |
| `controller.max_obstacle_replans` | `int >= 0` | `3` | Max obstacle replans before latching `OBSTACLE_BLOCKED` | Default |
| `controller.tick_interval_s` | `float >= 0` | `0.5` | Sleep between `run()` ticks (s) | `EXAMPLE_UNAPPROVED` |
| `controller.resync_frames` | `int >= 1` | `2` | Stable pose frames required after timeout/reconnect | Default |
| `controller.blocked_cell_ttl_ticks` | `int >= 1` | `10` | Lifetime (ticks) of temporary obstacle cell blocks | Default |
| `controller.max_spray_s` | `float > 0` | `30.0` | Pump watchdog timeout (`SPRAY_TIMEOUT`) | Default |
| `controller.auto_reconnect` | `bool` | `false` | Attempt at most 1 reconnect per tick when disconnected | Default |
| `bluetooth.enabled` | `bool` | `true` | Master Bluetooth enable flag (`false` raises error) | Default |
| `bluetooth.mock` | `bool` | `true` | `true` = `MockArduinoTransport`, `false` = `PySerialTransport` | Default |
| `bluetooth.port` | `str` | `"COM5"` | Windows outgoing COM port | `EXAMPLE_UNAPPROVED` |
| `bluetooth.baudrate` | `int > 0` | `9600` | HC-05 baud rate (`9600` required for data mode) | Standard |
| `bluetooth.timeout` / `write_timeout` | `float > 0` | `1` / `1` | Serial read/write timeouts (s) | `EXAMPLE_UNAPPROVED` |
| `bluetooth.ack_timeout_s` | `dict[str, float]` | `F:6, L:4, R:4, S:2, W:2, X:2` | Per-command ack wait timeouts (s) | `EXAMPLE_UNAPPROVED` |
| `bluetooth.ack_commands` | `list[str]` | `["F","L","R","S","W","X"]` | Subset of commands expecting Arduino `K`/`O` | Default |
| `bluetooth.command_log_size` | `int > 0` | `50` | Bounded command log capacity | Default |
| `vision.source` | `"mock"\|"detector"` | `"mock"` | Vision provider selector | Default |
| `vision.scenario` | `str` | `"one_fire"` | Default mock scenario name | Default |
| `output.state_path` / `mirror_path` | `str` | `"shared/state.json"` / `"outputs/navigation_state.json"` | Atomic state JSON output and mirror paths | Default |

---

## 7. Public API Reference

- `navigation.planner.compute_decision(vision_state, config=None, context=None) -> dict` — Pure, never-raising planner returning schema-v1 dict.
- `navigation.priority.select_target(clusters, grid, robot_cell, robot_heading, config=None, *, extra_blocked=())` — Single-BFS standoff & priority selection.
- `navigation.pathfinding.bfs_path(grid, start, goal, blocked=()) -> list[Cell] | None` — Deterministic `N,E,S,W` shortest path.
- `navigation.command_translator.translate_path(path, initial_heading, *, fire_target=None, grid=None)` — Produces `F/L/R` commands (`180° = R,R`) + face-the-fire turns.
- `bluetooth.bt_sender.BluetoothSender(config, transport=None, clock=..., sleep=...)` — Thread-free protocol client with interlocks and FIFO pending-ack queue.
- `controller.state_machine.RobotController(config, sender, vision_provider, ...)` — Closed-loop controller (`step()`, `run()`, `shutdown()`, `reset_obstacle_block()`, `reset_hold()`).
- `main.build_controller(args_or_options, ...)` — Programmatic builder for CLI and Simulation Mode.
- `simulation.world.SimulatedWorld(...)`, `simulation.mock_vision.MockVisionProvider`, `simulation.mock_vision.StepSequenceProvider` — Software simulation providers.

---

## 8. Interface Contracts

Full normative details live in [`docs/CONTRACTS.md`](docs/CONTRACTS.md) and [`docs/ARDUINO_CONTRACT.md`](docs/ARDUINO_CONTRACT.md) (frozen by `tests/golden/schema_v1.json`).

- **Vision Input (Member 1 → 2):** `{"status": "SAFE"|"SMOKE"|"FIRE", "fire_cells": [{"row": int, "col": int, "conf": float}], "robot": {"detected": bool, "row": int, "col": int, "heading": "N"|"E"|"S"|"W"}}`.
- **State Output (Member 2 → 3):** Atomic JSON with `"schema_version": 1` and all 24 `DECISION_KEYS` (`action_state`, `selected_fire_zone`, `selected_fire_cluster`, `target_standoff_cell`, `path`, `next_command`, `commands_queue`, `water_allowed`, `priority_score`, `robot_position`, `robot_heading`, `fire_clusters`, `unreachable_clusters`, `last_ack`, `flame_confirmed`, `pump_on`, `bluetooth_connected`, `obstacle_detected`, `error_code`, `error_message`, `warnings`, `command_log`).
- **Arduino Protocol (Member 2 ↔ 4):** `9600` 8N1, 1 ASCII byte, no terminators:
  - Laptop → Arduino: `F` (forward 1 cell), `L`/`R` (90° turn), `S` (stop), `W`/`X` (pump ON/OFF — **`W1`/`W0` are rejected**).
  - Arduino → Laptop: `K` (ack), `O` (obstacle `< 15 cm`, no `K`), `B` (flame confirmed).

---

## 9. Safety Invariants (S1–S11)

| # | Invariant | Enforced In |
|---|---|---|
| **S1** | Paths never contain fire, wall, or out-of-bounds cells | `navigation/pathfinding.py`, `navigation/priority.py`, `tests/invariants.py` |
| **S2** | `W` never sent when `water_allowed == false` | `navigation/planner.py`, `controller/state_machine.py::may_send_water`, `bluetooth/bt_sender.py` |
| **S3** | `W` never sent before arrival at standoff AND facing fire | `navigation/command_translator.py`, `navigation/planner.py`, `may_send_water`, `BluetoothSender` |
| **S4** | `X` sent whenever spraying stops for any reason | `navigation/planner.py`, `controller/state_machine.py` (with per-tick `X` retry on timeout) |
| **S5** | No movement sent while a previous movement is un-acked (except `S`) | `controller/state_machine.py` (1 cmd/tick), `bluetooth/bt_sender.py` (`AckPendingError`) |
| **S6** | Timeout never triggers automatic movement retry | `bluetooth/bt_sender.py` (`UncertainStateError`), `controller/state_machine.py` (`COMMUNICATION_ERROR` + `resync_frames`) |
| **S7** | Unknown/invalid robot pose → no movement | `navigation/planner.py` (`ROBOT_NOT_DETECTED`), `controller/state_machine.py` (`robot_lost_grace_frames`) |
| **S8** | Real BT failure → explicit error, never silent mock fallback | `bluetooth/bt_sender.py`, `main.py`, `tools/bt_console.py` |
| **S9** | `W1`/`W0` or any non-protocol string rejected | `shared/models.py::Command.parse`, `bluetooth/bt_sender.py` (`InvalidCommandError`) |
| **S10** | On `O`: no further movement until replanned from fresh vision | `controller/state_machine.py` (`OBSTACLE_BLOCKED` + `blocked_cells` TTL) |
| **S11** | `main.py` always disconnects BT and sends `X`/`S` in `finally` | `main.py`, `controller/state_machine.py::shutdown()` |

---

## 10. Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| `FileNotFoundError` / hang on open | Wrong COM port (Incoming instead of Outgoing) or HC-05 off | Check **More Bluetooth options → COM Ports** for **Outgoing** `HC-05` port. |
| `PermissionError` / Access denied | Port already open in Arduino Serial Monitor / terminal | Close all other serial/BT apps; HC-05 allows one client at a time. |
| `Ack timeout` (`ACK_TIMEOUT`) | `ack_timeout_s` too short, wrong baud, or firmware doesn't ack `S/W/X` | Run `tools/bt_console.py --ping`, measure real times, or configure `bluetooth.ack_commands`. |
| Garbage bytes logged at WARNING | Wrong baud rate or loose RX/TX/GND jumper | Ensure `9600` baud on both PC and Arduino, common ground. |
| Windows fails immediately after pairing | Windows BT stack needs a few seconds after pairing | Wait 5 s, or remove/re-pair HC-05 and power-cycle module. |
| `POSE_MISMATCH` warnings | Wheel slip or uncalibrated `F`/`L`/`R` | Calibrate motor durations; controller automatically trusts overhead vision. |
| Pump keeps running on error | Missing `X` or firmware latch | Controller retries `X` every tick and sets `max_spray_s`; verify `X` wiring on Arduino. |
| `Atomic state write failed` on Windows | Dashboard holding an exclusive lock on `state.json` | Error is logged and non-fatal; dashboard should open read-only and close promptly. |
| Wrong baud warning | `bluetooth.baudrate != 9600` | Set `9600` unless HC-05 firmware was explicitly reprogrammed. |

---

## 11. Testing & Verification

Run the full automated suite (zero hardware, zero real sleeps):

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

Latest verified result (2026-12-08, `.venv`):

```text
........................................................................ [ 20%]
........................................................................ [ 40%]
........................................................................ [ 60%]
........................................................................ [ 80%]
........................................................................ [100%]
363 passed in 39.78s
```

*(Exact final `pytest -q` output after M9 verification is recorded in [`docs/VERIFICATION_LOG.md`](docs/VERIFICATION_LOG.md) and [`docs/REQUIREMENTS_CHECKLIST.md`](docs/REQUIREMENTS_CHECKLIST.md).)*

---

## 12. NOT VERIFIED ON PHYSICAL HARDWARE

The following have **not** been executed or verified on physical hardware:
- Real HC-05 Bluetooth pairing and `PySerialTransport` communication over RF
- Real Member 4 Arduino firmware (`F, L, R, S, W, X` → `K, O, B`, ultrasonic `< 15 cm`, IR flame sensor, pump relay)
- Real Member 1 camera (`cv2.VideoCapture`) and ArUco / CNN fire detector
- Real physical arena dimensions, wheel calibration, and `ack_timeout_s` timings

See [`docs/INTEGRATION_GUIDE.md`](docs/INTEGRATION_GUIDE.md) for the 7-stage hardware bring-up plan (Stages A–G).
