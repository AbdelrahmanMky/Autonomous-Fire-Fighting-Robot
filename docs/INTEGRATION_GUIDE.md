# Team Integration Guide & Staged Hardware Bring-Up Plan

How Members 1, 3, 4, and 5 integrate with Member 2's subsystem **without** editing `navigation/`, `bluetooth/`, or `controller/` code.

---

## 1. Per-Member Integration Contracts

### Member 1 — Overhead Vision & ArUco (`vision/detector.py`)

- **What you give Member 2:** A module `vision/detector.py` exposing:
  ```python
  def get_vision_state(frame=None) -> dict:
      return {
          "status": "FIRE",  # "SAFE" | "SMOKE" | "FIRE"
          "fire_cells": [{"row": 2, "col": 4, "conf": 0.94}],
          "robot": {"detected": True, "row": 5, "col": 0, "heading": "N"},
      }
  ```
- **What Member 2 gives you:** Defensive validation (`INVALID_INPUT` on structural errors, per-cell `warnings` for wall/OOB cells, `robot_lost_grace_frames` smoothing) and zero silent fallback to mock.
- **How to run together:**
  ```powershell
  .\.venv\Scripts\python.exe main.py --vision-source detector --real-bt --port COM5 --camera-index 0
  ```

### Member 3 — Dashboard & Simulation Mode

- **What you give Member 2:** Confirmation of `shared/state.json` vs `outputs/navigation_state.json` (Q3) and real priority/zone weights in `shared/config.json` (Q4).
- **What Member 2 gives you:**
  - **Live Dashboard:** Atomic schema-v1 JSON written every tick to `shared/state.json` and mirrored to `outputs/navigation_state.json` (see [`docs/CONTRACTS.md`](CONTRACTS.md)).
  - **Simulation Mode:** Import `compute_decision` and `SimulatedWorld` directly without hardware:
    ```python
    from navigation import compute_decision
    from simulation import MockVisionProvider, get_scenario

    scenario = get_scenario("one_fire")
    world = scenario.build_world()
    vision = MockVisionProvider(world)

    frame = vision()
    decision = compute_decision(frame, scenario.config, context={"pump_on": world.pump_on})
    if decision["next_command"]:
        world.apply(decision["next_command"])
    ```

### Member 4 — Arduino Firmware & HC-05

- **What you give Member 2:** Firmware implementing [`docs/ARDUINO_CONTRACT.md`](ARDUINO_CONTRACT.md) (`F, L, R, S, W, X` → `K, O, B` at `9600` 8N1) and answers to Q8–Q12.
- **What Member 2 gives you:** `tools/bt_console.py` for interactive bring-up and `--ping` testing, plus configurable `bluetooth.ack_commands` and `bluetooth.ack_timeout_s`.

### Member 5 — Arena Map, Robot Chassis & Calibration

- **What you give Member 2:**
  1. Final `grid.size` (`5` or `6`), `grid.cell_cm` (`30` or `25`), and `grid.walls` (`0` = free, `1` = wall) in [`shared/config.json`](../shared/config.json).
  2. Real `zones` cell coordinates, `weight`, and `water_allowed` flags.
  3. Answers to Q13 (initial heading, ArUco "front" alignment, nozzle forward-axis alignment).
- **What Member 2 gives you:** Zero-code-change configuration — only `shared/config.json` needs to be updated.

---

## 2. Staged Hardware Bring-Up Plan

> **Status:** **NONE of Stages A–G have been executed.** All verification so far is software-only (`MockArduinoTransport` + `SimulatedWorld` + fake `serial.Serial`).

| Stage | Scope | Command / Tool | Pass Criteria | What to Record |
|---|---|---|---|---|
| **A** | HC-05 link only | Phone Serial Bluetooth Terminal (`9600` baud) | Pair with PIN `1234`/`0000`, send `S`, receive `K` | HC-05 MAC/name, PIN, baud confirmation |
| **B** | Laptop ↔ HC-05 link | `python tools/bt_console.py --port COMx --ping` | Exit `0`, `PING OK: ack=K`, no garbage bytes | Outgoing COM port number, ping latency (ms) |
| **C** | Single commands (robot **lifted** off floor) | `python tools/bt_console.py --port COMx` | Send `F`, `L`, `R`, `S` one by one; correct wheel spin directions & `K` acks | Wheel direction check, `K` behavior for `S` (Q8) |
| **D** | Floor calibration | `bt_console.py` on real arena grid | `F` moves 1 cell (`25`/`30 cm`); `L`/`R` turn `90°` | Measured `F`, `L`, `R` durations (Q12) → update `ack_timeout_s` |
| **E** | Ultrasonic obstacle safety | `bt_console.py` (`F` toward barrier `< 15 cm`) | Pre-check and mid-move stop immediately and return `O` (no `K`) | Stopping distance, confirmation of Q9 |
| **F** | Flame sensor & pump | `bt_console.py --allow-pump` (tank **empty** first, then **with water**) | Flame triggers `B`; `W` turns pump ON; `X` turns pump OFF | IR confirm behavior & watchdog check (Q10, Q11) |
| **G** | Full closed-loop | `python main.py --vision-source detector --real-bt --port COMx` | Camera detects robot + test fire, navigates to standoff, sprays, extinguishes, sends `X`, ends `IDLE` | Full run logs, `shared/state.json` trace, pose drift notes |
