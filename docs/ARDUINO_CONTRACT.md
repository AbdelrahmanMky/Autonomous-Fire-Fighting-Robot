# Arduino Firmware Contract — Member 2 ↔ Member 4

Normative serial protocol between the laptop (Member 2 `BluetoothSender`) and the Arduino Uno/Nano + HC-05 Bluetooth module (Member 4).

> **Important:** Mock tests (`MockArduinoTransport`) do **not** verify this firmware contract on physical hardware. Member 4 must verify every item below on the real Arduino + HC-05.

---

## 1. Serial Link Parameters

- **Module:** HC-05 Bluetooth Classic SPP (data mode)
- **Baud rate:** `9600` bps
- **Framing:** `8N1` (8 data bits, no parity, 1 stop bit)
- **Terminators:** **None.** Send and receive **exactly 1 ASCII byte per command/event** (no `\r`, no `\n`, no JSON).
- **Boot behavior (recommended):** Motors OFF, pump OFF, do **not** transmit a spurious `K` at boot (any stale boot bytes are flushed by `BluetoothSender.connect()`, but a silent boot is cleaner).
- **Unknown bytes:** Ignore any byte outside `{F, L, R, S, W, X}` on the Arduino side. Never toggle motors or pump on unknown bytes.

---

## 2. Byte Protocol Table

| Byte | Direction | Meaning | Required Arduino Behavior |
|---|---|---|---|
| `F` | PC → Arduino | Forward 1 cell | Check ultrasonic **before** starting `F`. If `< 15 cm`, do **not** move and reply `O` (no `K`). While moving forward 1 calibrated cell, keep polling ultrasonic; if `< 15 cm`, stop motors immediately and reply `O` (no `K`). Otherwise complete 1 cell and reply `K`. |
| `L` | PC → Arduino | Turn 90° left | Rotate 90° counter-clockwise in place, stop motors, reply `K`. |
| `R` | PC → Arduino | Turn 90° right | Rotate 90° clockwise in place, stop motors, reply `K`. |
| `S` | PC → Arduino | Emergency stop | Immediately cut motor PWM/enable to 0 (and pump off if the team agrees). Reply `K` (unless omitted from `bluetooth.ack_commands`). |
| `W` | PC → Arduino | Pump ON | Energize water pump relay/driver. (**Never** use `W1` from the older PDF; Playbook wins.) Reply `K` (if in `ack_commands`). |
| `X` | PC → Arduino | Pump OFF | De-energize water pump relay/driver immediately. Reply `K` (if in `ack_commands`). |
| `K` | Arduino → PC | Command completed | Sent once after a command completes normally. |
| `O` | Arduino → PC | Obstacle `< 15 cm` | Motors already stopped locally by Arduino. Sent instead of `K` (do **not** also send `K`). Note: the robot may stop mid-cell, which is why Member 2's controller replans from fresh overhead vision after `O`. |
| `B` | Arduino → PC | Flame confirmed | IR flame sensor sees flame in front of the nozzle. May be sent once per detection or repeatedly while visible — Member 2 handles repeats idempotently. |

---

## 3. Local Safety & Pump Recommendations

1. **Autonomous local safety:** Ultrasonic stop (`< 15 cm` → stop motors + `O`) and IR flame sensing (`B`) must work locally on the Arduino **even if the laptop stops sending commands or disconnects**.
2. **Pump watchdog (recommended):** Member 2 enforces a laptop-side `controller.max_spray_s` watchdog (default `30.0` s) and always sends `X` when stopping. We also **strongly recommend** a firmware-side pump watchdog (e.g. auto-off after 15–30 s without a fresh command, or auto-off on IR flame loss) as defense-in-depth. Member 2 never *assumes* auto-off and always sends `X`.
3. **180° turns:** The laptop never sends a 180° command; it sends `R` twice (`R`, wait for `K`, `R`, wait for `K`).

---

## 4. Calibration Targets (Member 4 + Member 5)

- `F` distance: **1 grid cell** (`30 cm` on 5×5 arena, `25 cm` on 6×6 arena — confirm final grid size with Member 5).
- `L` / `R` angle: **90°** in-place turn with minimal lateral drift.
- Measure real `F` and `L/R` durations so `bluetooth.ack_timeout_s` in `shared/config.json` (`F: 6s`, `L/R: 4s`, `S/W/X: 2s` — currently `EXAMPLE_UNAPPROVED`) can be tuned above real execution time.

---

## 5. Open Questions Member 4 Must Answer (Q8–Q12)

See [`docs/OPEN_QUESTIONS.md`](OPEN_QUESTIONS.md) for the defaults Member 2 currently uses:

- **Q8:** Does Arduino reply `K` after `S`, `W`, `X`, or only after `F`, `L`, `R`? *(Config key: `bluetooth.ack_commands`)*
- **Q9:** When `O` fires mid-`F`, are motors guaranteed stopped and is `K` suppressed?
- **Q10:** Does `W` require local IR flame confirmation, and is there a firmware pump watchdog?
- **Q11:** Is `B` sent once or continuously while flame is visible?
- **Q12:** Actual measured durations for `F`, `L`, `R` (so `bluetooth.ack_timeout_s` is realistic).

---

## 6. Manual Bring-Up Checklist for Member 4

You can test with a phone **Serial Bluetooth Terminal** app or Member 2's `tools/bt_console.py`:

```powershell
.\.venv\Scripts\python.exe tools\bt_console.py --port COM5 --ping
.\.venv\Scripts\python.exe tools\bt_console.py --port COM5
```

1. **Boot check:** Power Arduino + HC-05; verify motors and pump are OFF.
2. **Ping check (`S`):** Send `S`; confirm `K` returns within 2 s.
3. **Ultrasonic pre-check (`F`):** Hold hand `< 15 cm` in front of ultrasonic, send `F`; confirm wheels do **not** spin and `O` (not `K`) is received.
4. **Mid-move obstacle (`F`):** Clear path, send `F`, place hand `< 15 cm` mid-move; confirm motors stop immediately and `O` is received.
5. **Motion calibration (`F`, `L`, `R`):** With robot on floor, verify `F` travels ~1 cell and `L`/`R` turn ~90°, each returning `K`.
6. **Flame sensor (`B`):** Hold lighter/IR source in front of flame sensor; confirm `B` is received.
7. **Pump (`W` / `X`):** With `--allow-pump` (water tank empty first!), send `W` → relay clicks ON; send `X` → relay clicks OFF.
