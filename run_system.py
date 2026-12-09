"""
One-command launcher for the whole system (Windows-friendly, also works on Linux/macOS).

    python run_system.py sim                                   Streamlit only, Simulation Mode
    python run_system.py demo [--scenario one_fire]            main.py mock scenario + mock BT + dashboard
    python run_system.py camera [--camera 0] [--virtual-robot 5,0,N]
                                                               live webcam fire + virtual robot that drives
                                                               on the map (mock BT, no hardware)
    python run_system.py hardware --port COM5 [--camera 0]     camera + ArUco pose + real HC-05 Bluetooth

Common options: --ui-port 8501, --no-browser, --dry-run (print the commands and exit).

The direct commands keep working unchanged (`python main.py ...`, `streamlit run dashboard/app.py`).
Ctrl+C stops every child process. main.py receives the interrupt itself and runs its normal
shutdown (pump off X, stop S, disconnect) before exiting.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time
import webbrowser
from dataclasses import dataclass, field
from importlib.util import find_spec
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SHARED = ROOT / "shared"
ACTIVE_MAP = SHARED / "active_map.json"
RUNTIME_FILES = (SHARED / "state.json", SHARED / "latest_frame.jpg", ACTIVE_MAP)
IS_WINDOWS = os.name == "nt"

# main.py exit codes (see docs/CONTRACTS.md)
EXIT_MEANING = {0: "mission finished", 1: "runtime error / planning error / obstacle blocked",
                2: "CLI, config, camera or missing-module error", 3: "Bluetooth communication error",
                4: "SAFETY_HOLD terminal state"}
FATAL_CONTROLLER_EXITS = (2, 3)          # nothing useful to show: stop the dashboard too


class LaunchError(Exception):
    """Invalid flag or missing dependency, reported as one clear line (exit code 2)."""


@dataclass
class Plan:
    mode: str
    dashboard_cmd: list[str]
    controller_cmd: list[str] | None = None
    env_set: dict[str, str] = field(default_factory=dict)
    env_unset: list[str] = field(default_factory=list)
    active_map: dict | None = None    # written to shared/active_map.json (demo only)
    clean_runtime: bool = False
    start_delay_s: float = 0.0
    url: str = "http://localhost:8501"
    live_mode: bool = True


# ============================================================== CLI
def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="run_system.py",
                                     description="Start the fire-fighting robot system in one command.")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--ui-port", type=int, default=8501, help="Streamlit port (default 8501).")
    common.add_argument("--no-browser", action="store_true", help="Do not open the dashboard in a browser.")
    common.add_argument("--dry-run", action="store_true", help="Print the commands that would run, then exit.")
    common.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO",
                        help="main.py log level (default INFO).")

    sub = parser.add_subparsers(dest="mode", required=True, metavar="{sim,demo,camera,hardware}")
    sub.add_parser("sim", parents=[common], help="Dashboard only (Simulation Mode).")

    demo = sub.add_parser("demo", parents=[common], help="Mock scenario + mock BT + dashboard (no hardware).")
    demo.add_argument("--scenario", default="one_fire", help="main.py scenario (default one_fire).")
    demo.add_argument("--tick-interval", type=float, default=0.5, help="Seconds per controller tick (default 0.5).")
    demo.add_argument("--start-delay", type=float, default=5.0,
                      help="Seconds to wait after the dashboard is up before the mission starts (default 5).")

    cam = sub.add_parser("camera", parents=[common], help="Live webcam fire + moving virtual robot + mock BT.")
    cam.add_argument("--camera", type=int, default=0, help="OpenCV camera index (default 0).")
    cam.add_argument("--virtual-robot", default=None, metavar="ROW,COL,HEADING",
                     help="Start pose of the virtual robot (no hardware), e.g. 5,0,N. It then drives "
                          "cell by cell on every acknowledged mock F/L/R command.")
    cam.add_argument("--tick-interval", type=float, default=0.7,
                     help="Seconds per controller tick = one robot step (default 0.7, easy to follow live).")

    hw = sub.add_parser("hardware", parents=[common], help="Camera + ArUco pose + real HC-05 Bluetooth.")
    hw.add_argument("--port", required=True, help="HC-05 outgoing COM port, e.g. COM5.")
    hw.add_argument("--camera", type=int, default=0, help="OpenCV camera index (default 0).")
    hw.add_argument("--tick-interval", type=float, default=None,
                    help="Override controller.tick_interval_s (default: shared/config.json).")
    return parser


# ============================================================== validation
def list_scenarios() -> list[str]:
    from simulation.scenarios import list_scenarios as _list
    return list(_list())


def validate_virtual_robot(spec: str) -> str:
    """'row,col,HEADING' on a free cell of shared/config.json. Returns the normalized spec."""
    parts = [p.strip() for p in spec.split(",")]
    if len(parts) != 3 or not all(parts):
        raise LaunchError(f"--virtual-robot {spec!r}: use ROW,COL,HEADING, e.g. 5,0,N")
    try:
        row, col = int(parts[0]), int(parts[1])
    except ValueError:
        raise LaunchError(f"--virtual-robot {spec!r}: ROW and COL must be integers") from None
    heading = parts[2].upper()
    if heading not in ("N", "E", "S", "W"):
        raise LaunchError(f"--virtual-robot {spec!r}: HEADING must be N, E, S or W")
    from shared.dashboard_config import load_config
    cfg = load_config()
    if not (0 <= row < cfg["rows"] and 0 <= col < cfg["cols"]):
        raise LaunchError(f"--virtual-robot {spec!r}: cell is outside the {cfg['rows']}x{cfg['cols']} grid")
    if cfg["walls"][row][col]:
        raise LaunchError(f"--virtual-robot {spec!r}: cell [{row},{col}] is a wall in shared/config.json")
    return f"{row},{col},{heading}"


def validate_port(port: str) -> str:
    port = port.strip()
    if IS_WINDOWS or re.fullmatch(r"(?i)com\d+", port):
        if not re.fullmatch(r"(?i)com[1-9]\d*", port):
            raise LaunchError(f"--port {port!r}: use COM<n>, e.g. COM5 (Device Manager > Ports (COM & LPT), "
                              "pick the HC-05 'Outgoing' port)")
        return port.upper()
    if not port.startswith("/dev/"):
        raise LaunchError(f"--port {port!r}: use a serial device such as /dev/rfcomm0 or /dev/ttyUSB0")
    return port


def check_number(name: str, value: float | None, minimum: float = 0.0) -> None:
    if value is not None and value < minimum:
        raise LaunchError(f"{name} must be >= {minimum}, got {value}")


# ============================================================== plan
def build_plan(args: argparse.Namespace) -> Plan:
    """Validate flags and return what to run. No side effects."""
    if not (1 <= args.ui_port <= 65535):
        raise LaunchError(f"--ui-port must be 1..65535, got {args.ui_port}")
    url = f"http://localhost:{args.ui_port}"
    dashboard = [sys.executable, "-m", "streamlit", "run", str(Path("dashboard") / "app.py"),
                 "--server.port", str(args.ui_port), "--server.headless", "true",
                 "--browser.gatherUsageStats", "false"]
    main_py = [sys.executable, "main.py", "--log-level", args.log_level]

    if args.mode == "sim":
        return Plan("sim", dashboard, url=url, live_mode=False)

    if args.mode == "demo":
        names = list_scenarios()
        if args.scenario not in names:
            raise LaunchError(f"--scenario {args.scenario!r} is unknown. Available: {', '.join(names)}")
        check_number("--tick-interval", args.tick_interval)
        check_number("--start-delay", args.start_delay)
        from simulation.scenarios import get_scenario
        scenario_cfg = get_scenario(args.scenario).config
        active_map = {"_status": f"RUNTIME - map of main.py scenario '{args.scenario}' (written by run_system.py)",
                      "grid": scenario_cfg["grid"], "zones": scenario_cfg["zones"]}
        cmd = [*main_py, "--scenario", args.scenario, "--mock-bt", "--tick-interval", str(args.tick_interval)]
        return Plan("demo", dashboard, cmd, active_map=active_map, clean_runtime=True,
                    start_delay_s=args.start_delay, url=url)

    if args.mode == "camera":
        if args.camera < 0:
            raise LaunchError(f"--camera must be >= 0, got {args.camera}")
        check_number("--tick-interval", args.tick_interval)
        env_set = {"VISION_VIRTUAL_ROBOT": validate_virtual_robot(args.virtual_robot)} if args.virtual_robot else {}
        cmd = [*main_py, "--vision-source", "detector", "--mock-bt", "--camera-index", str(args.camera),
               "--tick-interval", str(args.tick_interval), "--settle-time", "0"]
        return Plan("camera", dashboard, cmd, env_set=env_set, clean_runtime=True, url=url)

    if args.mode == "hardware":
        if args.camera < 0:
            raise LaunchError(f"--camera must be >= 0, got {args.camera}")
        check_number("--tick-interval", args.tick_interval)
        cmd = [*main_py, "--vision-source", "detector", "--real-bt", "--port", validate_port(args.port),
               "--camera-index", str(args.camera)]
        if args.tick_interval is not None:
            cmd += ["--tick-interval", str(args.tick_interval)]
        return Plan("hardware", dashboard, cmd, env_unset=["VISION_VIRTUAL_ROBOT"], clean_runtime=True, url=url)

    raise LaunchError(f"unknown mode {args.mode!r}")


def check_dependencies(plan: Plan) -> None:
    missing = [m for m in ("streamlit", "plotly") if find_spec(m) is None]
    if plan.mode in ("camera", "hardware") and find_spec("cv2") is None:
        missing.append("opencv-python")
    if plan.mode == "hardware" and find_spec("serial") is None:
        missing.append("pyserial")
    if missing:
        raise LaunchError(f"missing packages: {', '.join(missing)}. Run: python -m pip install -r requirements.txt")


def child_env(plan: Plan) -> dict[str, str]:
    env = dict(os.environ)
    for key in plan.env_unset:
        env.pop(key, None)
    env.update(plan.env_set)
    env.setdefault("PYTHONIOENCODING", "utf-8")
    env["PYTHONUNBUFFERED"] = "1"
    return env


# ============================================================== runtime
def prepare_runtime_files(plan: Plan) -> None:
    """Remove stale state/frame/map files from earlier runs, then write the demo map sidecar."""
    if not plan.clean_runtime:
        return
    for path in RUNTIME_FILES:
        try:
            path.unlink()
        except FileNotFoundError:
            pass
        except OSError as exc:
            print(f"[run_system] warning: could not remove {path.name}: {exc}")
    if plan.active_map is not None:
        tmp = ACTIVE_MAP.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(plan.active_map, indent=2), encoding="utf-8")
        os.replace(tmp, ACTIVE_MAP)


def wait_for_port(port: int, proc: subprocess.Popen, timeout_s: float = 45.0) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if proc.poll() is not None:
            return False
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.3)
    return False


def stop_processes(procs: dict[str, subprocess.Popen], grace_s: float = 8.0) -> None:
    """Ask children to stop (Ctrl+C semantics), wait, then terminate/kill whatever is left.
    On Windows the console already delivered Ctrl+C to every child; on POSIX we forward SIGINT."""
    alive = {n: p for n, p in procs.items() if p.poll() is None}
    if not IS_WINDOWS:
        for proc in alive.values():
            try:
                proc.send_signal(signal.SIGINT)
            except OSError:
                pass
    deadline = time.time() + grace_s
    for name, proc in alive.items():
        try:
            proc.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            print(f"[run_system] {name} did not stop in time - terminating")
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        except KeyboardInterrupt:
            proc.kill()


def print_banner(plan: Plan) -> None:
    mode_hint = "Live Mode" if plan.live_mode else "Simulation Mode"
    print("=" * 72)
    print(f" Fire-Fighting Robot  |  mode: {plan.mode.upper()}")
    print(f" Dashboard : {plan.url}")
    print(f" Sidebar   : select '{mode_hint}'")
    if plan.controller_cmd:
        print(f" Controller: {' '.join(plan.controller_cmd[1:])}")
    for key, value in plan.env_set.items():
        print(f" Env       : {key}={value}")
    for key in plan.env_unset:
        print(f" Env       : {key} unset (real ArUco pose)")
    print(" Stop      : Ctrl+C (stops the dashboard and the controller cleanly)")
    print("=" * 72, flush=True)


def run(plan: Plan, open_browser: bool = True) -> int:
    check_dependencies(plan)
    prepare_runtime_files(plan)
    env = child_env(plan)
    print_banner(plan)
    procs: dict[str, subprocess.Popen] = {}
    try:
        procs["dashboard"] = subprocess.Popen(plan.dashboard_cmd, cwd=ROOT, env=env)  # noqa: S603 - fixed argv
        port = int(plan.dashboard_cmd[plan.dashboard_cmd.index("--server.port") + 1])
        if not wait_for_port(port, procs["dashboard"]):
            code = procs["dashboard"].poll()
            print(f"[run_system] ERROR: dashboard did not start on port {port}"
                  + (f" (exit code {code})" if code is not None else " (is the port already in use?)"))
            return 2
        print(f"[run_system] dashboard ready at {plan.url}", flush=True)
        if open_browser:
            webbrowser.open(plan.url)

        if plan.controller_cmd:
            if plan.start_delay_s > 0:
                print(f"[run_system] starting the mission in {plan.start_delay_s:.0f} s - "
                      "switch the sidebar to 'Live Mode' now", flush=True)
                time.sleep(plan.start_delay_s)
            procs["controller"] = subprocess.Popen(plan.controller_cmd, cwd=ROOT, env=env)  # noqa: S603

        reported = False
        while True:
            if procs["dashboard"].poll() is not None:
                print(f"[run_system] dashboard exited (code {procs['dashboard'].returncode}) - stopping")
                return procs["dashboard"].returncode or 0
            ctl = procs.get("controller")
            if ctl is not None and ctl.poll() is not None and not reported:
                code = ctl.returncode
                print(f"[run_system] controller exited with code {code}: {EXIT_MEANING.get(code, 'unknown')}")
                if code in FATAL_CONTROLLER_EXITS:
                    print("[run_system] see the controller log above for the reason - stopping the dashboard")
                    return code
                print("[run_system] dashboard keeps showing the final state - press Ctrl+C to quit", flush=True)
                reported = True
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n[run_system] Ctrl+C - shutting down", flush=True)
        return 0
    finally:
        stop_processes(procs)


def main(argv: list[str] | None = None) -> int:
    os.chdir(ROOT)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    args = build_parser().parse_args(argv)
    try:
        plan = build_plan(args)
        if args.dry_run:
            print_banner(plan)
            print("dashboard :", subprocess.list2cmdline(plan.dashboard_cmd))
            if plan.controller_cmd:
                print("controller:", subprocess.list2cmdline(plan.controller_cmd))
            if plan.active_map is not None:
                print(f"active map: {ACTIVE_MAP.relative_to(ROOT)} ({plan.active_map['grid']['size']}x"
                      f"{plan.active_map['grid']['size']} scenario grid)")
            return 0
        return run(plan, open_browser=not args.no_browser)
    except LaunchError as exc:
        print(f"run_system.py: error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
