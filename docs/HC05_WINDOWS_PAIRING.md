# HC-05 Windows Bluetooth Pairing & COM Port Guide

Step-by-step guide for pairing the HC-05 Bluetooth module on Windows 10/11 and finding the correct **Outgoing** COM port for Member 2's `shared/config.json` or `--port`.

> **Note:** This guide documents the standard Windows HC-05 procedure. Physical HC-05 pairing has **not** been tested on this repository yet.

---

## 1. Pair the HC-05 in Windows Settings

1. Power on the Arduino + HC-05 (the HC-05 LED should blink rapidly, ~2 Hz, indicating pairing/discoverable mode).
2. Open **Windows Settings → Bluetooth & devices → Add device → Bluetooth**.
3. Select **HC-05** (or your module's advertised name).
4. Enter the default pairing PIN: **`1234`** (or **`0000`** if `1234` fails).
5. Wait until Windows shows **Paired** (note: Windows may show "Connected" only briefly until a serial port is opened — that is normal for SPP).

---

## 2. Find the **Outgoing** COM Port

Windows creates **two** COM ports for an HC-05: one **Incoming** and one **Outgoing**. You **must** use the **Outgoing** port.

1. Open **Windows Settings → Bluetooth & devices → Devices → More Bluetooth settings** (or run `bthprops.cpl` from Win+R).
2. Click the **COM Ports** tab.
3. Look for the row with Direction = **Outgoing** and Name = **HC-05** (e.g., `COM5` — `'HC-05' Dev B`).
4. You can also verify the port exists under **Device Manager → Ports (COM & LPT) → Standard Serial over Bluetooth link (COMx)**.

| Direction | Purpose | Use in `shared/config.json`? |
|---|---|---|
| **Outgoing** | Laptop initiates connection to HC-05 | **YES** (`"port": "COM5"`) |
| **Incoming** | Remote device initiates connection to laptop | **NO** (will fail or hang) |

---

## 3. Baud Rate & AT Mode Note

- **HC-05 Data Mode:** `9600` baud, `8N1` (default for Member 2).
- **HC-05 AT Mode:** Uses `38400` baud (with EN/KEY pin held high at power-on) and is **not needed** for normal robot operation. Do not set `bluetooth.baudrate` to `38400` unless the module was explicitly reconfigured.

---

## 4. Configure Member 2 to Use the Port

Option A — Edit `shared/config.json`:

```json
"bluetooth": {
  "enabled": true,
  "mock": false,
  "port": "COM5",
  "baudrate": 9600
}
```

Option B — Override on the command line:

```powershell
.\.venv\Scripts\python.exe tools\bt_console.py --port COM5 --ping
.\.venv\Scripts\python.exe main.py --vision-source detector --real-bt --port COM5
```

---

## 5. Unpair / Re-pair & Common Failures

- **Port busy / Access denied (`PermissionError`):** Close Arduino IDE Serial Monitor, PuTTY, or any phone Serial Bluetooth Terminal connected to the HC-05 (HC-05 only allows one active SPP client at a time).
- **Wrong COM port (hangs or `FileNotFoundError`):** You selected the **Incoming** port instead of the **Outgoing** port, or the HC-05 is powered off.
- **Windows delay after pairing:** Wait 3–5 seconds after initial pairing before opening the COM port; if Windows fails to open it, remove/unpair **HC-05** in Bluetooth settings, power-cycle the HC-05, and re-pair.
- **Garbage bytes on connect:** Usually caused by mismatched `baudrate` or floating UART RX/TX pins on the Arduino. Verify `9600` baud and common ground between Arduino and HC-05.
