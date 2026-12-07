# Open questions — Member 2

Discrepancies between the Technical Documentation and the Team Playbook, plus questions the team has not answered. **The Playbook wins** where the two documents disagree. Each item lists the default Member 2 will use until the team answers. A default is an assumption, not an official decision.

Status of every question below: **unanswered by the team**.

---

## Spec discrepancies

| ID | Discrepancy | Decision Member 2 is using | Still needs |
|----|-------------|----------------------------|-------------|
| D1 | Tech doc says pump commands `W1`/`W0`; Playbook says `W`/`X` | Use **W/X** only. Reject `W1`/`W0`. | Documented in `docs/CONTRACTS.md` and the M0 README note. Sender enforcement is M5. |
| D2 | Playbook says M2 owns `navigation/bt_sender.py`; the other prompt put it in `bluetooth/` | Real code will live in `bluetooth/bt_sender.py`. `navigation/bt_sender.py` will be a thin re-export shim so the Playbook path works. | Implement in M5. Not done in M0. |
| D3 | Playbook says shared `state.json`; the other prompt says `outputs/navigation_state.json` | Path is configurable: `output.state_path`. Default `shared/state.json`; also mirror to `outputs/navigation_state.json`. | Member 3 must say which path they read (Q3). |
| D4 | Playbook says `mock_bt=True`; the other prompt uses `bluetooth.mock` | Canonical key `bluetooth.mock`. Top-level `mock_bt` is an alias. If both disagree, `bluetooth.mock` wins and a warning is logged. | Implemented in `shared/config_loader.py`. |
| D5 | Playbook says "mock just prints commands"; the other prompt wants a mock Arduino with `K`/`O`/`B` | Do both: the mock transport echoes every command to the log **and** replies like a simulated Arduino. | Implement in M5. The mock is not firmware and proves nothing about the physical robot. |
| D6 | Zone→cell mapping is never defined in either PDF | `zones` in `shared/config.json` hold an **EXAMPLE_UNAPPROVED** mapping. | Team approval before any official map is claimed (Q1). |
| D7 | Playbook says `shared/config.json` is team-owned | Member 2 only **adds** namespaces (`bluetooth`, `priority`, `navigation`, `controller`, `output`, plus `vision` for the provider switch). Never rename `grid` / `zones` keys without team agreement. Unknown keys are warned and kept. | Team confirmation of ownership. |

---

## For all / Member 3 (shared config owners)

### Q1. Who owns the real wall matrix and zone→cell mapping?

**Default:** the example map in `shared/config.json`, labeled `EXAMPLE_UNAPPROVED`. Do not treat those cells or weights as the mall arena.

### Q2. If the highest-priority fire is in the electrical room (no water), should the robot hold forever, or fight the next fire that allows water?

**Default:** spec-literal `SAFETY_HOLD`. Config flags exist so this can change without a redesign:

- `navigation.approach_when_water_forbidden` default `false` (hold in place).
- `navigation.skip_water_forbidden_if_alternatives` default `false` (follow the spec literally; do not skip the electrical fire for a lower-priority water-allowed fire).

### Q3. Does the dashboard read `shared/state.json` or an API? Which fields does it need beyond the schema in CONTRACTS §4.2?

**Default:** JSON file, schema version 1, path `output.state_path` (default `shared/state.json`), mirrored to `output.mirror_path`.

### Q4. What are the real priority weights and zone weights?

**Default:** example values, `EXAMPLE_UNAPPROVED`:

- `priority`: `w1 = 3.0`, `w2 = 2.0`, `w3 = 1.0`
- Zone weights in the example file: electrical room 10, food court 6, main exit 8, default 1

Score formula (not negotiated here): `w1·zone_weight + w2·fire_size − w3·bfs_distance`.

### Q14. How should a fire cluster spanning multiple zones determine `zone` and `water_allowed`?

**Default:** `cluster.water_allowed` is the logical **AND** of `water_allowed` over all zones touched by the cluster's cells (any cell in a `water_allowed: false` zone forbids water for the entire cluster). `cluster.zone` is the touched zone with the highest `weight`, with ties broken alphabetically by zone name. Free cells in no named zone use `"default"`.

---

## For Member 1

### Q5. Does `robot` always exist (with `detected: false`) or can the key be absent? What is the frame-to-frame latency? Can `heading` be missing when `detected` is true?

**Default:** defensive validation. Missing or invalid pose does not guess a position. The controller tolerates `controller.robot_lost_grace_frames` (default 3) before escalating to `PLANNING_ERROR` / `ROBOT_NOT_DETECTED`.

### Q6. Is fire `conf` already thresholded after temporal voting?

**Default:** `navigation.min_fire_conf = 0` (accept every confidence the validator allows, which is `[0, 1]` once planning exists).

### Q7. Can `get_vision_state` also accept `frame=None` for testing?

**Default:** the provider takes an optional frame. `vision.source = "detector"` imports Member 1's function and does not fall back to mock if that import fails.

---

## For Member 4 (Arduino)

### Q8. Does the Arduino reply `K` after `S`, `W`, and `X`, or only after `F` / `L` / `R`?

**Default:** expect `K` after every command. Ack timeouts are per command in `bluetooth.ack_timeout_s` so this can change after calibration.

### Q9. When `O` fires mid-`F`, is the robot guaranteed stopped, and is a `K` also sent?

**Default:** `O` only, no `K`. `O` has priority over `K` if both arrive. No further movement until a replan from fresh vision.

### Q10. Does the Arduino require the IR flame sensor to confirm before honoring `W`, and does it auto-stop the pump when the flame disappears? Is there a pump watchdog timeout?

**Default:** the laptop still sends `X` when spraying stops. No assumption that the Arduino auto-stops the pump.

### Q11. Is `B` sent once, or continuously while the flame is visible?

**Default:** handle repeats idempotently (`flame_confirmed` stays true).

### Q12. What are the turn and forward durations, so ack timeouts are realistic?

**Default example (unapproved):** `F` 6 s, `L`/`R` 4 s, `S`/`W`/`X` 2 s.

---

## For Member 5

### Q13. Which way does the robot face at the start, and which side is the ArUco "front"? Is the nozzle exactly on the forward axis?

**Default:** heading is the nozzle direction. `N`/`E`/`S`/`W` follow Playbook Rule 1 (N up, E right, S down, W left). `[0, 0]` is top-left = North-West.

---

## Assumptions that must stay labeled

- Anything under `_status: EXAMPLE_UNAPPROVED` in config.
- The all-open 6×6 wall matrix in the example file. No official walls were specified, so none were invented; every cell is free (`0`) until the team supplies a matrix.
- Mock Bluetooth and the simulated arena (later milestones) are software test tools. They are not the firmware and they do not show that the physical robot works.
