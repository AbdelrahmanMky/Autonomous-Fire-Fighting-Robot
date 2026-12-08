# Contracts — Member 2

Single source of truth for the vision input, the decision/state output, the Bluetooth byte protocol, and the shared config schema.

**Pump commands are `W` / `X` only.** `W1` / `W0` from the technical PDF are rejected (Playbook wins). See discrepancy D1.

Schema version of the decision object is **1**.

---

## 4.1 Vision input (Member 1 → Member 2)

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

`status` values used by Member 2: `SAFE`, `SMOKE`, `FIRE`.

### What Member 1 may send (validation & edge-case behavior)

| Input / Variant | Outcome | Reason / `warnings` / `error_code` |
|---|---|---|
| Standard Playbook shape (`status`, `fire_cells`, `robot`) | **Accepted** | Normal planning |
| Extra unknown top-level or cell keys (e.g. `"_mock": true`, `"frame_id": 42`) | **Accepted** | Ignored by `compute_decision` |
| `conf` as integer `0` or `1` (instead of float) | **Accepted** | Treated as numeric confidence in `[0, 1]` |
| `robot` key absent, or `robot.detected: false` | **Accepted as no-pose** | `IDLE` if `SAFE`/`SMOKE`; `PLANNING_ERROR` (`ROBOT_NOT_DETECTED`) if `FIRE` |
| Individual bad fire cell (on wall, out of bounds, `conf` outside `[0, 1]`, string/float `row`/`col`) | **Dropped with warning** | Other valid fire cells still planned; warning added to `warnings` |
| `status: "FIRE"` with `fire_cells: null` or non-list | **Rejected** | `PLANNING_ERROR` (`INVALID_INPUT`) |
| `robot.heading` lowercase (e.g. `"n"`) or invalid (e.g. `"NE"`) when `detected: true` | **Rejected** | `PLANNING_ERROR` (`INVALID_INPUT`) |
| `robot.row` / `robot.col` as float, string, `bool`, huge out-of-bounds integer, or on a wall when `detected: true` | **Rejected** | `PLANNING_ERROR` (`INVALID_INPUT`) |
| Non-dict `vision_state` (`null`, list, string) or unknown `status` | **Rejected** | `PLANNING_ERROR` (`INVALID_INPUT`) |

---

## 4.2 Decision / state output (Member 2 → Member 3)

Include `"schema_version": 1`. Required keys are never missing (use `null`, not omission):

```json
{
  "schema_version": 1,
  "timestamp": "2026-12-07T12:00:00+00:00",
  "action_state": "NAVIGATING",
  "selected_fire_zone": "food_court",
  "selected_fire_cluster": {
    "id": 0,
    "cells": [[2, 4], [2, 5]],
    "size": 2,
    "zone": "food_court",
    "water_allowed": true,
    "candidate_standoff_cells": [[1, 4], [1, 5], [2, 3], [3, 4], [3, 5]]
  },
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

`action_state` enum (so Member 3 can build badges):

`IDLE`, `PLANNING`, `NAVIGATING`, `ARRIVED`, `SPRAYING`, `SAFETY_HOLD`, `OBSTACLE_BLOCKED`, `COMPLETED`, `COMMUNICATION_ERROR`, plus **`PLANNING_ERROR`** (no reachable standoff / invalid input / robot not detected / config error / internal error; distinguished by `error_code`).

- **Returned directly by `navigation.planner.compute_decision` (M4):** `IDLE`, `NAVIGATING`, `ARRIVED`, `SPRAYING`, `SAFETY_HOLD`, `COMPLETED`, `PLANNING_ERROR`.
- **Owned by `controller/state_machine.py` (M7):** `PLANNING` (internal dispatch transition), `OBSTACLE_BLOCKED` (entered on Arduino `O`, holds during obstacle replan or when `max_obstacle_replans` is reached until `reset_obstacle_block()`), `COMMUNICATION_ERROR` (entered on `ACK_TIMEOUT` or `BT_DISCONNECTED`), plus latched `SAFETY_HOLD` on `SPRAY_TIMEOUT` until `reset_hold()`.

`ARRIVED` means the robot is at the standoff cell **and** its heading faces the fire. Reaching an adjacent cell is not enough. When a standoff cell is 4-adjacent to more than one cell of the selected fire cluster, the face-the-fire tie-break selects the adjacent fire cell requiring the **fewest 90-degree turns** from the robot's arrival heading, breaking ties by **smallest `(row, col)`** of the fire cell.

**Pump authority, centralized interlock (`may_send_water`), & error shutoff rule:** in `ARRIVED` (when `water_allowed` is `true` and `context.pump_on` is `false`), `compute_decision` suggests `next_command = "W"`. Before transmitting `"W"`, `controller.state_machine.may_send_water(decision, state)` enforces that **all** of the following hold simultaneously:

1. Planner `action_state == "ARRIVED"`.
2. `decision["water_allowed"] is True` (never `False` or `None`).
3. `robot_position == target_standoff_cell` and `robot_heading` faces an orthogonally adjacent cell of `selected_fire_cluster`.
4. Controller is not in `COMMUNICATION_ERROR`.
5. `BluetoothSender` is connected.
6. `BluetoothSender` is not `uncertain` and has zero pending acks.
7. Robot pose was freshly observed in the current tick (not stale).

Any failure refuses `"W"` and transitions to `SAFETY_HOLD`. When `water_allowed` is `false`, `compute_decision` never outputs `"W"` in `next_command` or `commands_queue`. Whenever `context.pump_on` is `true` and `compute_decision` returns `PLANNING_ERROR` (`ROBOT_NOT_DETECTED`, `INVALID_INPUT`, `NO_REACHABLE_STANDOFF`, `CONFIG_ERROR`, or `INTERNAL_ERROR`), `next_command` is set to `"X"` (`"X"` takes priority over `"S"` in the single `next_command` field; when `context.moving` is also `true`, the M7 controller sends `"S"` and `"X"`).

### Fire cluster object & multi-zone rule

Each entry in `fire_clusters`, `unreachable_clusters`, and `selected_fire_cluster` carries:

- `id`: deterministic integer `0 .. k-1`, ordered by the cluster's smallest `(row, col)` cell.
- `cells`: sorted `[row, col]` list of 4-connected valid fire cells (diagonals are **not** merged; duplicates are deduplicated; out-of-bounds and wall fire cells are dropped and reported in `warnings`).
- `size`: `len(cells)`.
- `zone`: config zone name or `"default"` (cells not listed in any named zone belong to `"default"`).
- `water_allowed`: boolean indicating whether water may be sprayed on this cluster.
- `candidate_standoff_cells`: sorted `[row, col]` list of free, in-bounds, non-fire cells 4-adjacent to any cell in `cells`.

**Multi-zone rule (open question Q14):** when a 4-connected fire cluster touches cells in more than one zone (including `"default"`):

- `cluster.water_allowed` is the logical **AND** of `water_allowed` across every zone its cells touch (if any cell touches a `water_allowed: false` zone, water is forbidden for the entire cluster).
- `cluster.zone` is the touched zone with the **highest `weight`**; ties are broken **alphabetically** by zone name.

### Planner `context` parameter (optional keys)

`compute_decision(vision_state, config=None, context=None)` accepts an optional `context` dictionary from the controller:

| Key | Type | Default | Meaning |
|-----|------|---------|---------|
| `pump_on` | `bool` | `false` | Whether the water pump is currently active (`ARRIVED` vs `SPRAYING`, and `"X"` shutoff when fire clears or water is forbidden) |
| `moving` | `bool` | `false` | Whether a movement command is currently active (`"S"` on `ROBOT_NOT_DETECTED` or `SAFETY_HOLD`) |
| `flame_confirmed` | `bool` | `false` | Echoed into `decision["flame_confirmed"]` |
| `blocked_cells` | `list[[row, col]]` | `[]` | Extra cells treated as blocked during BFS (used after obstacle `O` events) |
| `last_ack` | `str \| null` | `null` | Echoed into `decision["last_ack"]` |
| `timestamp` | `str \| null` | `null` | Echoed into `decision["timestamp"]` (the pure planner never reads the wall clock; the controller populates it in M7) |
| `bluetooth_connected` | `bool` | `false` | Echoed into `decision["bluetooth_connected"]` |

`error_code` enum:

`INVALID_INPUT`, `ROBOT_NOT_DETECTED`, `ROBOT_IN_FIRE_CELL`, `NO_REACHABLE_STANDOFF`, `CONFIG_ERROR`, `ACK_TIMEOUT`, `BT_DISCONNECTED`, `OBSTACLE`, `INTERNAL_ERROR`, `SPRAY_TIMEOUT`.

### `main.py` CLI exit codes

| Exit code | Meaning |
|-----------|---------|
| `0` | Success / mission completed (`IDLE` / `COMPLETED`, `--list-scenarios`, or `--once` in normal active state) |
| `1` | Runtime error (unhandled exception, or terminal `PLANNING_ERROR` / `OBSTACLE_BLOCKED`) |
| `2` | CLI / config error (bad config, unknown scenario, `--real-bt` with mock vision, or missing `vision.detector` / `cv2`) |
| `3` | `COMMUNICATION_ERROR` (initial Bluetooth connection failure or terminal `ACK_TIMEOUT` / `BT_DISCONNECTED`) |
| `4` | `SAFETY_HOLD` terminal state (e.g. `water_allowed=false`, `ROBOT_IN_FIRE_CELL`, or `SPRAY_TIMEOUT`) |

State-file writing is **atomic** (write a temp file in the same directory, then `os.replace`) so the dashboard never reads half a file. A failed write is logged and does not crash the main loop.

Paths (discrepancy D3):

- Default `output.state_path` is `shared/state.json`.
- Also mirror to `output.mirror_path`, default `outputs/navigation_state.json`.
- Member 3 still needs to confirm which path the dashboard reads (open question Q3).

---

## 4.3 Bluetooth protocol (Member 2 ↔ Member 4)

The standalone `docs/ARDUINO_CONTRACT.md` is written in M9. This section is the normative protocol until then.

| Byte | Dir | Meaning |
|------|-----|---------|
| `F` | PC→Ard | Forward exactly 1 cell (calibrated by Member 4) |
| `L` / `R` | PC→Ard | Turn 90° left / right |
| `S` | PC→Ard | Emergency stop (motors off) |
| `W` / `X` | PC→Ard | Pump ON / OFF (**not** `W1`/`W0`) |
| `K` | Ard→PC | Command completed, ready |
| `O` | Ard→PC | Obstacle < 15 cm; motors already stopped by Arduino |
| `B` | Ard→PC | Flame confirmed in front of nozzle |

Link: HC-05, 9600 baud, 8N1, no line terminators. One ASCII byte per command.

Arduino local safety (ultrasonic stop, flame confirm) works even if the laptop is silent.

Questions Member 4 still has to answer (defaults Member 2 will use until then are in `docs/OPEN_QUESTIONS.md`):

- Q8. Does `K` follow `S` / `W` / `X`, or only `F` / `L` / `R`?
- Q9. When `O` fires mid-`F`, is the robot guaranteed stopped, and is a `K` also sent?
- Q10. Does the Arduino require the IR flame sensor to confirm before honoring `W`, and does it auto-stop the pump when the flame disappears? Is there a pump watchdog timeout?
- Q11. Is `B` sent once or continuously while flame is visible?
- Q12. Turn and forward durations (so ack timeouts are realistic).

Canonical mock flag is `bluetooth.mock`. A top-level `mock_bt` key is accepted as an alias. If both are present and disagree, `bluetooth.mock` wins and a warning is logged (discrepancy D4).

---

## 4.4 Shared config schema

Member 2 **adds** the `priority`, `navigation`, `controller`, `bluetooth`, `vision`, and `output` namespaces. It does not rename `grid` or `zones` without team agreement (discrepancy D7).

`shared/config.json` in this repo is an example. `"_status": "EXAMPLE_UNAPPROVED"` means the wall matrix, zone cells, zone weights, priority weights, timeouts, and `port` are **not** official project data. `"port": "COM5"` is an example only.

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
  "navigation": {
    "approach_when_water_forbidden": false,
    "skip_water_forbidden_if_alternatives": false,
    "min_fire_conf": 0.0
  },
  "controller": {
    "settle_time_s": 0.5,
    "robot_lost_grace_frames": 3,
    "max_obstacle_replans": 3,
    "tick_interval_s": 0.5,
    "resync_frames": 2,           // optional >= 1; stable vision frames after timeout/reconnect
    "blocked_cell_ttl_ticks": 10, // optional >= 1; temporary obstacle block lifetime
    "max_spray_s": 30.0,          // optional > 0; pump watchdog timeout -> SPRAY_TIMEOUT
    "auto_reconnect": false       // optional bool; at most 1 reconnect attempt per tick
  },
  "bluetooth": {
    "enabled": true,
    "mock": true,
    "port": "COM5",
    "baudrate": 9600,
    "timeout": 1,
    "write_timeout": 1,
    "ack_timeout_s": {"F": 6, "L": 4, "R": 4, "S": 2, "W": 2, "X": 2},
    "ack_commands": ["F", "L", "R", "S", "W", "X"],  // optional; subset expecting K/O
    "command_log_size": 50                          // optional; bounded log maxlen
  },
  "vision": {"source": "mock", "scenario": "one_fire"},
  "output": {
    "state_path": "shared/state.json",
    "mirror_path": "outputs/navigation_state.json"
  }
}
```

The on-disk file is plain JSON (no comments). Zone-to-cell mapping was not defined in either PDF; the cells above are an example pending team approval (discrepancy D6, open question Q1).

### Loader rules

Hard errors (`ConfigError`, clear key path in the message):

- Root and each required section must be objects.
- `grid.size` is 5 or 6. `grid.walls` is a square matrix of that size containing only integer `0` or `1` (`true`/`false` are rejected).
- `grid.cell_cm` is a positive integer.
- Every named zone has a numeric `weight`, a boolean `water_allowed`, and in-bounds `[row, col]` cells that are not walls and are not claimed by another zone.
- `zones.default` has `weight` and `water_allowed` and must not list cells.
- `priority.w1`, `w2`, `w3` are finite numbers.
- Navigation flags are booleans. `min_fire_conf` is a finite number in `[0, 1]`.
- Controller times are `>= 0`. `robot_lost_grace_frames` and `max_obstacle_replans` are integers `>= 0`. Optional `resync_frames` and `blocked_cell_ttl_ticks` are integers `>= 1` (defaults `2` and `10`). Optional `max_spray_s` is a finite number `> 0` (default `30.0`). Optional `auto_reconnect` is a boolean (default `false`). All shipped values are `EXAMPLE_UNAPPROVED`.
- `bluetooth.mock` and `bluetooth.enabled` are booleans. `port` is a non-empty string. Timeouts are `> 0`. `ack_timeout_s` includes `F`, `L`, `R`, `S`, `W`, and `X`. Optional `bluetooth.ack_commands` (default `["F", "L", "R", "S", "W", "X"]`) must be a duplicate-free list of commands from `{F, L, R, S, W, X}`; commands omitted from `ack_commands` are sent without adding a pending-ack entry (supporting firmware that only replies `K` to `F/L/R`, open question Q8). Optional `bluetooth.command_log_size` is an integer `> 0`.
- `vision.source` is `"mock"` or `"detector"`. `vision.scenario` is a non-empty string.
- `output.state_path` and `output.mirror_path` are non-empty strings.
- `mock_bt`, when present, is a boolean.

Warnings (not fatal; unknown keys are kept):

- Unknown keys at the top level or inside a known section.
- `bluetooth.baudrate` other than `9600`.
- `cell_cm` other than 30 on a 5×5 grid or 25 on a 6×6 grid (example convention only).
- Expected zone names `electrical_room`, `food_court`, or `main_exit` absent (the team owns zone names).
- `mock_bt` used as an alias, or `mock_bt` disagreeing with `bluetooth.mock` (canonical key wins).
