# Coverage Notes — Safety-Critical Modules (M8)

Measured with:
`.\.venv\Scripts\python.exe -m pytest --cov=navigation --cov=bluetooth --cov=controller --cov=shared --cov=simulation --cov=main --cov-report=term-missing -q`

Classification legend:
- **(a)** logging / repr / defensive-unreachable guard
- **(b)** real non-safety behavior
- **(c)** safety branch (can send `S`/`X`/`W`, change pump state, raise `AckPending`/`Uncertain`/`Interlock` errors, or decide `COMMUNICATION_ERROR`/`SAFETY_HOLD`)

All `(c)` and cheap `(b)` branches identified in the initial M8 coverage pass were covered by new tests in `tests/test_planner.py`, `tests/test_bluetooth.py`, and `tests/test_state_machine.py`. Remaining uncovered lines are classified below:

## 1. `navigation/planner.py` (94% — 16 missed of 267 statements)

| Line range | Class | Context / Justification |
|---|---|---|
| `394-396` | (a) | Defensive `TranslationError` catch inside `_plan_water_forbidden` (`approach_when_water_forbidden=True`); unreachable for valid BFS paths. |
| `557, 563-564` | (a) | Defensive `_InvalidInputError` guards for non-list / invalid `context.blocked_cells` entries. |
| `584, 595` | (a) | Defensive `_InvalidInputError` guards for non-bool / non-string `context` fields (`_optional_bool`, `_optional_str`). |
| `607-608, 611` | (a) | Defensive `_PlannerConfigError` when `load_config()` fails or `config` is not a `dict`. |
| `629, 631, 635, 641, 652` | (a) | Defensive `_PlannerConfigError` guards on `config["navigation"]` when called without `config_loader`. |

## 2. `bluetooth/bt_sender.py` (93% — 22 missed of 311 statements)

| Line range | Class | Context / Justification |
|---|---|---|
| `121, 139, 251` | (a) | Defensive type/range guards on `config["bluetooth"]`, `command_log_size`, and `set_pump_permitted(bool)`. |
| `339-341, 417-419, 557-559` | (a) | Generic `Exception` wrappers around non-`BluetoothConnectionError` errors from custom `Transport` implementations. |
| `498` | (a) | `wait_for_ack()` fallback `effective_timeout = self._timeout` when both `timeout` and `target` are `None` (requires explicit `timeout=None` with empty `pending_acks`). |
| `549-550` | (a) | `_read_and_parse` disconnected guard (covered via `read_response`, guarded redundantly here). |
| `640, 652` | (a) | `_timeout_pending_through(None)` early return and `_resolve_all_pending` loop body when multiple entries are pending during disconnect. |
| `684, 690, 695-696, 700` | (a) | `_parse_ack_commands` defensive validation for malformed/duplicate `bluetooth.ack_commands` when `config_loader` is bypassed. |

## 3. `controller/state_machine.py` (89% — 78 missed of 703 statements)

| Line range | Class | Context / Justification |
|---|---|---|
| `48` | (a) | Default `_default_utc_now()` clock helper; deterministic tests inject `FakeClock.utc_now`. |
| `120, 129, 133-134` | (a) | `may_send_water` defensive refusals for malformed decision payloads missing `robot_heading` / `selected_fire_cluster` or failing `is_facing_fire`. |
| `184, 187, 227` | (a) | `RobotController.__init__` / `vision_provider` property guards for non-mapping `config` or missing `controller` section. |
| `441-442, 500-503, 526-527, 547-550` | (c) defensive | Mid-tick Bluetooth disconnect occurring *during* `VISION_ERROR` / `ROBOT_LOST_GRACE` / `X`-retry stop commands (same transition path already tested in `_handle_ack_timeout` and `_enforce_latched_safety_hold`). |
| `536, 583-586` | (a) | `COMMUNICATION_ERROR` resync loop when `observed_pose` is missing during resync or `X` is already off. |
| `646, 674, 700-701, 709-710, 723-724` | (a) | `run(max_ticks<=0)` guard and `shutdown()` defensive error-swallowing `except` blocks around `set_pump_permitted` / `send_command` / `disconnect`. |
| `776-777, 815-817, 839, 859-860, 983, 1010-1011, 1034` | (c) defensive | Mid-stop disconnect branches in `PLANNING_ERROR` / `SAFETY_HOLD` / `SPRAYING` watchdog and `INTERNAL_ERROR` guard if a custom planner emits a non-movement command in `NAVIGATING`. |
| `1112-1116, 1140-1143, 1149, 1185-1190` | (c) defensive | Mid-stop disconnect branches inside latched `SAFETY_HOLD`, latched `OBSTACLE_BLOCKED`, and async obstacle pump-shutoff handlers. |
| `1264, 1306-1308, 1345-1346, 1419` | (a) | `O` reply on `W` during `ARRIVED`, `S` ack timeout warning, and best-effort `set_pump_permitted(False)` error log while disconnected. |
| `1467, 1479, 1483, 1486, 1499, 1503, 1509, 1512, 1515, 1521, 1530, 1539, 1542` | (a) | `_extract_valid_pose_if_present` and `_require_*` / `_optional_*` config-type guards already validated by `config_loader` and `planner`. |
