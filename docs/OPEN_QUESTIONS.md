# Open Questions — Member 2

Discrepancies between the Technical Documentation and the Team Playbook, plus unanswered team questions (`Q1–Q14`). **The Playbook wins** where the two documents disagree. Each item lists the current default Member 2 uses and the exact code/config key that implements it so a team answer requires only a config update.

Status of every question below: **unanswered by the team**.

---

## Spec Discrepancies (D1–D7)

| ID | Discrepancy | Decision Member 2 is using | Implemented in |
|---|---|---|---|
| D1 | Tech doc says pump `W1`/`W0`; Playbook says `W`/`X` | Use **`W`/`X`** only; reject `W1`/`W0` | `shared/models.py::Command.parse`, `bluetooth/bt_sender.py` (`InvalidCommandError`), `docs/CONTRACTS.md` |
| D2 | Playbook says `navigation/bt_sender.py`; architecture puts it in `bluetooth/` | Real code in `bluetooth/bt_sender.py`; thin re-export shim at `navigation/bt_sender.py` | `navigation/bt_sender.py` |
| D3 | Playbook says `shared/state.json`; prompt says `outputs/navigation_state.json` | Configurable `output.state_path` (default `shared/state.json`) + mirror `output.mirror_path` (`outputs/navigation_state.json`) | `controller/state_writer.py`, `shared/config.json` |
| D4 | Playbook says `mock_bt=True`; schema uses `bluetooth.mock` | Canonical `bluetooth.mock`; top-level `mock_bt` accepted as alias (`bluetooth.mock` wins with warning if they disagree) | `shared/config_loader.py::_apply_mock_bt_alias` |
| D5 | Playbook says "mock prints commands"; prompt wants mock Arduino `K/O/B` | Both: `MockArduinoTransport` logs every command and simulates `K/O/B` | `bluetooth/mock_arduino.py` |
| D6 | Zone→cell mapping never defined in either PDF | `zones` in `shared/config.json` labeled `EXAMPLE_UNAPPROVED` | `shared/config.json` |
| D7 | Playbook says `shared/config.json` is team-owned | Member 2 only adds namespaces; never renames `grid`/`zones`; unknown keys warned & preserved | `shared/config_loader.py` |

---

## For All / Member 3 (Shared Config Owners)

| ID | Question | Current Default | Code / Config Key |
|---|---|---|---|
| **Q1** | Who owns the real wall matrix and zone→cell mapping? | All-free 6×6 example map (`EXAMPLE_UNAPPROVED`) | `shared/config.json` → `grid.*`, `zones.*` |
| **Q2** | If highest-priority fire is in `electrical_room` (`water_allowed: false`), hold forever or fight next water-allowed fire? | Spec-literal `SAFETY_HOLD` (`false`) | `navigation.approach_when_water_forbidden`, `navigation.skip_water_forbidden_if_alternatives` |
| **Q3** | Does the dashboard read `shared/state.json` or an API? Any extra fields beyond schema v1? | Atomic JSON file, schema v1 | `output.state_path`, `output.mirror_path` |
| **Q4** | What are the real priority weights (`w1, w2, w3`) and zone weights? | `w1=3.0, w2=2.0, w3=1.0`; `electrical_room=10, food_court=6, main_exit=8, default=1` (`EXAMPLE_UNAPPROVED`) | `priority.*`, `zones.*.weight` |
| **Q14** | How should a fire cluster spanning multiple zones determine `zone` and `water_allowed`? | `water_allowed` = logical AND over touched zones; `zone` = highest-weight touched zone (tie → alphabetical); unassigned = `"default"` | `navigation/clustering.py::_resolve_cluster_zone` |

---

## For Member 1 (Vision)

| ID | Question | Current Default | Code / Config Key |
|---|---|---|---|
| **Q5** | Can `robot` be absent or `heading` missing when `detected: true`? Frame-to-frame latency? | Defensive validation (`ROBOT_NOT_DETECTED` / `INVALID_INPUT`), grace-frame smoothing | `controller.robot_lost_grace_frames` (default `3`), `navigation/planner.py` |
| **Q6** | Is fire `conf` already thresholded after temporal voting? | Accept all valid confidences in `[0, 1]` (`0.0`) | `navigation.min_fire_conf` (default `0.0`) |
| **Q7** | Can `get_vision_state` accept `frame=None` for testing? | Provider takes optional `frame=None` | `main.py::_wire_detector_vision` |

---

## For Member 4 (Arduino)

| ID | Question | Current Default | Code / Config Key |
|---|---|---|---|
| **Q8** | Does Arduino reply `K` after `S`/`W`/`X`, or only after `F`/`L`/`R`? | Expect `K` after all 6 commands; configurable subset | `bluetooth.ack_commands` (default `["F","L","R","S","W","X"]`) |
| **Q9** | When `O` fires mid-`F`, is robot guaranteed stopped and is `K` suppressed? | `O` only, no `K`; replan from fresh vision | `bluetooth/bt_sender.py`, `controller/state_machine.py` |
| **Q10** | Does `W` require local IR flame confirm? Auto-stop or watchdog on pump? | Laptop always sends `X` and enforces `max_spray_s` watchdog | `controller.max_spray_s` (default `30.0`) |
| **Q11** | Is `B` sent once or continuously while flame is visible? | Handled idempotently (`flame_confirmed` stays `True`) | `bluetooth/bt_sender.py`, `controller/state_machine.py` |
| **Q12** | Measured `F`, `L`, `R` durations for realistic ack timeouts? | `F: 6s, L: 4s, R: 4s, S/W/X: 2s` (`EXAMPLE_UNAPPROVED`) | `bluetooth.ack_timeout_s` |

---

## For Member 5 (Chassis / Arena)

| ID | Question | Current Default | Code / Config Key |
|---|---|---|---|
| **Q13** | Initial robot facing, ArUco "front", and nozzle forward-axis alignment? | Heading = nozzle direction; `[0,0]` = top-left (NW) | `navigation/grid.py`, `navigation/command_translator.py` |

---

## Assumptions That Must Stay Labeled

- Everything marked `_status: EXAMPLE_UNAPPROVED` in `shared/config.json` (map, walls, zones, weights, timeouts, `COM5`).
- `MockArduinoTransport`, `SimulatedWorld`, and all 15 scenarios in `simulation/scenarios.py` are **software test tools only** and prove nothing about physical hardware.
