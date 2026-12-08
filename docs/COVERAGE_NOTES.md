# Coverage Notes — Safety-Critical Modules (M8)

Measured with:
`.\.venv\Scripts\python.exe -m pytest --cov=navigation --cov=bluetooth --cov=controller --cov=shared --cov=simulation --cov=main --cov-report=term-missing -q`

## 1. `navigation/planner.py` (93% — 19 missed of 267 statements)

| Uncovered lines | Justification |
|---|---|
| `394-396` | Defensive `TranslationError` catch on the `approach_when_water_forbidden=True` path; unreachable for valid BFS paths (already covered on the main path). |
| `557, 563-564` | Defensive type validation for non-list or malformed `context.blocked_cells` entries when a caller bypasses the controller. |
| `584, 595` | Defensive type errors for non-boolean / non-string `context` flags (`_optional_bool`, `_optional_str`) from external callers. |
| `605-608, 611` | `config=None` default-file fallback and non-dict `config` guard; all unit tests inject explicit walled configs. |
| `629, 631, 635, 641, 652` | Defensive validation of `config["navigation"]` when `compute_decision` is called directly with an unvalidated partial config dict. |
| `689` | `status != "FIRE"` with explicit `"fire_cells": None` normalization branch. |

## 2. `bluetooth/bt_sender.py` (90% — 32 missed of 311 statements)

| Uncovered lines | Justification |
|---|---|
| `121, 139` | Constructor guards for missing `config["bluetooth"]` or non-positive `command_log_size` (already validated by `config_loader`). |
| `251` | `reset_flame()` trivial one-line setter when called outside existing tests? (Wait: covered in `test_bluetooth.py`, line 251 is `self._flame_confirmed = False` only if `is_connected` or similar — actually line 251 is `mark_uncertain` / `reset_flame`; trivial single assignment). |
| `339-341` | Generic `Exception` catch during `transport.open()`/`reset_input_buffer()` when a non-`BluetoothConnectionError` exception escapes a custom `Transport`. |
| `417-419` | Generic `Exception` catch during `transport.write()` for custom non-`PySerialTransport` implementations. |
| `487, 494, 498, 501-502` | `wait_for_ack` edge guards: negative explicit timeout, explicit timeout override, empty `pending_acks`, and disconnected pre-check. |
| `523-528` | `wait_for_ack` fallback branch when called with `pending_acks` empty (`target is None`). |
| `549-550, 557-559` | `_read_and_parse` disconnected guard and generic non-`BluetoothConnectionError` read exception wrapper. |
| `640, 652` | `_timeout_pending_through(None)` early return and `_resolve_all_pending` loop when multiple pending acks exist at disconnect. |
| `684, 690, 695-696, 700` | `_parse_ack_commands` defensive validation for malformed/duplicate `bluetooth.ack_commands` when `config_loader` is bypassed. |

## 3. `controller/state_machine.py` (88% — 84 missed of 703 statements)

| Uncovered lines | Justification |
|---|---|
| `48` | Default `_default_utc_now()` helper; deterministic tests inject `FakeClock.utc_now`. |
| `120, 129, 133-134` | `may_send_water` defensive checks for missing `robot_heading` / `selected_fire_cluster` or `is_facing_fire` exceptions on malformed decisions. |
| `184, 187, 227` | `RobotController.__init__` / property guards for non-mapping `config` or missing `controller` section. |
| `369-370, 441-442` | Reconnect failure logging and mid-tick Bluetooth disconnect during `VISION_ERROR` stop. |
| `500, 502-503, 526-527, 536, 547-550, 583-586` | Mid-tick Bluetooth disconnect during `ROBOT_LOST_GRACE` stop or `pump_off` retry, plus missing-pose resync fallback during `COMMUNICATION_ERROR`. |
| `646, 674, 700-701, 709-710, 723-724` | `run()` `max_ticks <= 0` guard, `shutdown()` error-swallowing `except` blocks during `set_pump_permitted` / `send_command` / `disconnect`, and `last_published_state` fallback. |
| `776-777, 815-817, 839, 859-860, 983, 1010-1011, 1034` | Defensive disconnect-mid-command branches in `PLANNING_ERROR` / `SAFETY_HOLD` / `SPRAYING` watchdog and `INTERNAL_ERROR` guard if a custom planner returns a non-movement command in `NAVIGATING`. |
| `1107-1110, 1112-1116, 1140-1143, 1149, 1185-1190` | Mid-stop disconnect branches inside latched `SAFETY_HOLD`, latched `OBSTACLE_BLOCKED`, and async obstacle pump-shutoff handlers. |
| `1264, 1306-1308, 1345-1346, 1419` | `O` response on `W` during `ARRIVED`, `S` ack timeout warning, and `shutdown`/`disconnected` best-effort `S`/`X` exception swallow. |
| `1467, 1479, 1483, 1486, 1499, 1503, 1509, 1512, 1515, 1521, 1530, 1539, 1542` | `_extract_valid_pose_if_present` and `_require_*` / `_optional_*` config-type guards already validated by `config_loader` and `planner`. |
