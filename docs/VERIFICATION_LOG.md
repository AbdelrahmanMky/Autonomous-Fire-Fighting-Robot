# Verification Log — Member 2 (M9)

Every software command listed in [`README.md`](../README.md) was executed on **2026-12-08** in `.venv` (Python `3.12.10`). Physical hardware commands are explicitly **NOT VERIFIED**.

---

## 1. Automated Quality Checks

| Check | Command | Date | Result |
|---|---|---|---|
| Linter (`ruff`) | `.\.venv\Scripts\ruff.exe check .` | 2026-12-08 | `All checks passed!` (exit `0`) |
| Full test suite | `.\.venv\Scripts\python.exe -m pytest -q` | 2026-12-08 | **363 passed in 39.78s** (exit `0`) |
| Coverage run | `.\.venv\Scripts\python.exe -m pytest --cov=navigation --cov=bluetooth --cov=controller --cov=shared --cov=simulation --cov=main --cov-report=term-missing -q` | 2026-12-08 | **89% total** (`planner.py` 94%, `bt_sender.py` 93%, `state_machine.py` 89%) |

---

## 2. README Mock CLI Commands Executed

| Command | Exit Code | Real Output Summary |
|---|---|---|
| `python main.py --list-scenarios` | `0` | Listed all 15 scenarios (`one_fire` .. `five_by_five_grid`) |
| `python main.py --scenario one_fire --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=9 commands_sent=8` |
| `python main.py --scenario two_separate_fires --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=19 commands_sent=18` |
| `python main.py --scenario large_cluster --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=18 commands_sent=17` |
| `python main.py --scenario electrical_room_fire --mock-bt --max-ticks 60` | `4` | `Summary: state=SAFETY_HOLD ticks=60 commands_sent=0` |
| `python main.py --scenario blocked_corridor --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=13 commands_sent=12` |
| `python main.py --scenario unreachable_fire --mock-bt --max-ticks 60` | `1` | `Summary: state=PLANNING_ERROR ticks=60 commands_sent=0` |
| `python main.py --scenario missing_robot --mock-bt --max-ticks 60` | `1` | `Summary: state=PLANNING_ERROR ticks=60 commands_sent=0` |
| `python main.py --scenario no_fire --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=60 commands_sent=0` |
| `python main.py --scenario different_zone_weights --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=16 commands_sent=15` |
| `python main.py --scenario smoke_only --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=60 commands_sent=0` |
| `python main.py --scenario fire_on_wall_invalid --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=60 commands_sent=0` |
| `python main.py --scenario robot_on_fire_cell --mock-bt --max-ticks 60` | `4` | `Summary: state=SAFETY_HOLD ticks=60 commands_sent=1` |
| `python main.py --scenario fire_clears_mid_run --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=9 commands_sent=8` |
| `python main.py --scenario obstacle_mid_path --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=12 commands_sent=11` |
| `python main.py --scenario five_by_five_grid --mock-bt --max-ticks 60` | `0` | `Summary: state=IDLE ticks=9 commands_sent=8` |
| `python main.py --scenario one_fire --mock-bt --once` | `0` | `Summary: state=NAVIGATING ticks=1 commands_sent=1` |
| `python main.py --scenario one_fire --mock-bt --max-ticks 200` | `0` | `Summary: state=IDLE ticks=9 commands_sent=8` |

---

## 3. Physical Hardware Commands

| Command | Status |
|---|---|
| `python tools/bt_console.py --port COM5 --ping` | **NOT VERIFIED** (tested only against fake `serial.Serial` in `tests/test_bt_console.py`) |
| `python tools/bt_console.py --port COM5 --allow-pump` | **NOT VERIFIED** (tested only against fake `serial.Serial` in `tests/test_bt_console.py`) |
| `python main.py --vision-source detector --real-bt --port COM5 --camera-index 0` | **NOT VERIFIED** (tested only against fake `vision.detector` & fake `serial.Serial` in `tests/test_main.py`) |
