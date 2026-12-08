# Member 2 — Navigation & Bluetooth

Autonomous Fire-Fighting Robot for Malls. This file currently covers setup, tests, and a minimal **M7 "Run it"** CLI guide (the full architecture & HC-05 pairing README is milestone M9). Do not treat this checkout as a working physical robot.

The full architecture README (run modes, HC-05 pairing, function reference, troubleshooting) is milestone M9. Do not treat this checkout as a working robot.

**Not verified on physical hardware.** No HC-05, Arduino, or robot run has been performed.

Map, zone cells, zone weights, priority weights, timeouts, and `bluetooth.port` (`COM5`) in `shared/config.json` are **EXAMPLE_UNAPPROVED**. They are not the team's official arena.

**Pump commands are `W` (on) and `X` (off).** `W1` / `W0` are not part of the protocol.

## Requirements

- Python 3.10 or newer
- Windows PowerShell commands below match the development machine used for M0

## Virtual environment

From this directory:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt -r requirements-dev.txt
```

Runtime dependency: `pyserial`. Development dependency: `pytest`.

## Tests

```powershell
pytest -q
```

M0 covers loading and validating `shared/config.json`. A bad config raises `shared.config_loader.ConfigError` and names the broken key. The latest real `pytest -q` output is recorded in `docs/REQUIREMENTS_CHECKLIST.md`.

## Run it (Mock Simulation CLI — M7)

List available mock scenarios:

```powershell
.\.venv\Scripts\python.exe main.py --list-scenarios
```

Run a full closed-loop mock scenario (mock vision + mock Arduino, zero hardware, writes `shared/state.json` and `outputs/navigation_state.json`):

```powershell
.\.venv\Scripts\python.exe main.py --scenario one_fire --mock-bt
```

Run a single decision/control tick (`--once`):

```powershell
.\.venv\Scripts\python.exe main.py --scenario one_fire --mock-bt --once
```
