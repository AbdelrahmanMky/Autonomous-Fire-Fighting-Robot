"""
Mall Fire-Fighting Robot - Fire-Safety Command Console (Member 3)

Run from the project root:
    streamlit run dashboard/app.py
"""

from __future__ import annotations

import html
import re
import sys
import time
from pathlib import Path
from string import Template

import plotly.graph_objects as go
import streamlit as st
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "dashboard"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from live_feed import ERROR_STATES, active_map_path, load_live_state  # noqa: E402
from rag import copilot  # noqa: E402
from shared.dashboard_config import zone_label  # noqa: E402
from simulator import MallMap, MallSimulator, load_config  # noqa: E402

SHARED_DIR = ROOT / "shared"
LATEST_FRAME = ROOT / "shared" / "latest_frame.jpg"
POLL_SECONDS = 0.5
AUTO_STEP_SECONDS = 0.6

# ================================================================ design tokens
C = {
    "bg": "#0A0C10", "panel": "#11151C", "panel2": "#0D1117", "border": "#222936",
    "border2": "#2A3240", "text": "#E6EDF3", "muted": "#8B949E", "dim": "#5C6370",
    "accent": "#39C5CF",                                   # neutral system accent (never an alert)
    "safe": "#3FB950", "smoke": "#D29922", "fire": "#F85149", "hold": "#A371F7",
    "orange": "#DB6D28", "standoff": "#E3B341", "teal": "#2BB5A0",
    # floor plan
    "corridor": "#131821", "wall": "#0C0F14", "hatch": "#1E2430",
    "electrical_room": "#191526", "food_court": "#1C1812", "main_exit": "#101C17",
}
ZONE_ACCENT = {"electrical_room": "#8E7CC3", "food_court": "#C69026", "main_exit": "#3FB950"}
ZONE_TAG = {"electrical_room": "ELEC RM", "food_court": "FOOD COURT", "main_exit": "MAIN EXIT"}
SANS = "'IBM Plex Sans', 'Segoe UI', system-ui, sans-serif"
MONO = "'IBM Plex Mono', 'JetBrains Mono', Consolas, monospace"
PLOT_MONO = "IBM Plex Mono, JetBrains Mono, Consolas, monospace"

CMD_COLORS = {"F": "#39C5CF", "L": "#58A6FF", "R": "#58A6FF", "S": "#8B949E",
              "W": "#388BFD", "X": "#D29922"}
CMD_NAMES = {"F": "FORWARD", "L": "TURN LEFT", "R": "TURN RIGHT", "S": "STOP / HOLD",
             "W": "WATER ON", "X": "WATER OFF"}
HEADING_ANGLE = {"N": 0, "E": 90, "S": 180, "W": 270}
SEVERITY_COLORS = {"LOW": C["safe"], "MEDIUM": C["smoke"], "HIGH": C["orange"], "CRITICAL": C["fire"]}

# Minimal monochrome line icons (24x24 viewBox, stroke = currentColor)
_ICON_PATHS = {
    "shield": '<path d="M12 22s8-4 8-10V5l-8-3-8 3v7c0 6 8 10 8 10z"/><path d="m9 12 2 2 4-4"/>',
    "alert": '<path d="M10.29 3.86 1.82 18a2 2 0 0 0 1.71 3h16.94a2 2 0 0 0 1.71-3L13.71 3.86a2 2 0 0 0-3.42 0z"/>'
             '<path d="M12 9v4"/><path d="M12 17h.01"/>',
    "flame": '<path d="M8.5 14.5A2.5 2.5 0 0 0 11 12c0-1.38-.5-2-1-3-1.07-2.14-.22-4.05 2-6 .5 2.5 2 4.9 4 '
             '6.5 2 1.6 3 3.5 3 5.5a7 7 0 1 1-14 0c0-1.15.43-2.29 1-3a2.5 2.5 0 0 0 2.5 2.5z"/>',
    "lock": '<rect x="3" y="11" width="18" height="11" rx="2"/><path d="M7 11V7a5 5 0 0 1 10 0v4"/>',
    "cpu": '<rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6"/>'
           '<path d="M9 1v3M15 1v3M9 20v3M15 20v3M20 9h3M20 14h3M1 9h3M1 14h3"/>',
    "video": '<path d="m23 7-7 5 7 5V7z"/><rect x="1" y="5" width="15" height="14" rx="2"/>',
    "terminal": '<path d="m4 17 6-6-6-6"/><path d="M12 19h8"/>',
    "grid": '<rect x="3" y="3" width="18" height="18" rx="1"/><path d="M3 9h18M3 15h18M9 3v18M15 3v18"/>',
    "exit": '<path d="M9 21H5a2 2 0 0 1-2-2V5a2 2 0 0 1 2-2h4"/><path d="m16 17 5-5-5-5"/><path d="M21 12H9"/>',
    "target": '<circle cx="12" cy="12" r="9"/><path d="M22 12h-4M6 12H2M12 6V2M12 22v-4"/>',
    "nowater": '<path d="M12 2.69l5.66 5.66a8 8 0 1 1-11.31 0z"/><path d="M2 2l20 20"/>',
    "help": '<circle cx="12" cy="12" r="10"/><path d="M9.09 9a3 3 0 0 1 5.83 1c0 2-3 3-3 3"/><path d="M12 17h.01"/>',
    "console": '<rect x="2" y="3" width="20" height="14" rx="2"/><path d="M8 21h8M12 17v4"/>',
    "link": '<path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><path d="M12 20h.01"/>',
}


def icon(name: str, size: int = 14, color: str = "currentColor") -> str:
    return (f'<svg class="ico" width="{size}" height="{size}" viewBox="0 0 24 24" fill="none" '
            f'stroke="{color}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">'
            f'{_ICON_PATHS[name]}</svg>')


def _favicon() -> Image.Image:
    img = Image.new("RGBA", (64, 64), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((2, 2, 62, 62), radius=12, fill=(17, 21, 28, 255), outline=(42, 50, 64, 255), width=2)
    d.polygon([(32, 12), (50, 32), (32, 52), (14, 32)], fill=(248, 81, 73, 255))
    d.polygon([(32, 22), (41, 32), (32, 42), (23, 32)], fill=(17, 21, 28, 255))
    return img


st.set_page_config(page_title="Fire-Safety Command Console", page_icon=_favicon(),
                   layout="wide", initial_sidebar_state="expanded")


def html_md(markup: str, target=None) -> None:
    """Render HTML safely: collapse to ONE line so Markdown never sees indented
    lines or blank lines (which turn the rest of the block into a raw code block)."""
    compact = " ".join(line.strip() for line in markup.splitlines() if line.strip())
    (target or st).markdown(compact, unsafe_allow_html=True)


# ================================================================ stylesheet
_CSS = Template("""
@import url('https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500;600&family=IBM+Plex+Sans:wght@400;500;600;700&display=swap');
.stApp { background:$bg; color:$text; font-family:$sans; }
.stApp p, .stApp label, .stApp li, .stApp input, .stApp textarea, .stApp button { font-family:$sans; }
header[data-testid="stHeader"] { background:rgba(10,12,16,.92); border-bottom:1px solid $border; }
.block-container { padding-top:3.6rem; padding-bottom:1.2rem; max-width:1560px; }
.mono, .mono * { font-family:$mono !important; font-variant-numeric:tabular-nums; }
.ico { display:inline-block; vertical-align:-2px; flex-shrink:0; }
.dim { color:$dim; } .muted { color:$muted; }

/* ---------- panels ---------- */
div[data-testid="stVerticalBlockBorderWrapper"] { background:$panel; border:1px solid $border !important; border-radius:8px; }
.card { background:$panel; border:1px solid $border; border-radius:8px; padding:14px 16px; margin-bottom:12px; color:$text; }
.hdr { display:flex; align-items:center; justify-content:space-between; gap:8px; margin:0 0 8px 0; }
.hdr .ttl { display:flex; align-items:center; gap:8px; font-size:11px; font-weight:600; letter-spacing:.08em; text-transform:uppercase; color:$muted; }
.hdr .ttl .ico { color:$accent; }
.hdr .meta { font-family:$mono; font-size:10.5px; color:$dim; letter-spacing:.06em; }
.micro { font-size:11px; font-weight:600; letter-spacing:.08em; text-transform:uppercase; color:$muted; margin:14px 0 6px 0; }
.sep { height:1px; background:$border; margin:12px 0; }

/* ---------- status bar ---------- */
.statusbar { display:flex; align-items:center; justify-content:space-between; gap:16px; background:$panel; border:1px solid $border;
             border-left:4px solid var(--acc); border-radius:6px; padding:12px 18px; margin-bottom:14px; }
.sb-left { display:flex; align-items:center; gap:14px; min-width:0; }
.sb-title { display:flex; align-items:center; gap:8px; font-size:17px; font-weight:700; letter-spacing:.06em; color:$text; }
.sb-title .ico { color:var(--acc); }
.sb-sub { font-size:12.5px; color:$muted; margin-top:2px; }
.sb-right { display:flex; align-items:center; gap:10px; white-space:nowrap; }
.pill { font-family:$mono; font-size:10.5px; font-weight:600; letter-spacing:.1em; padding:3px 9px; border-radius:999px;
        border:1px solid $border2; color:$muted; background:$panel2; }
.clock { font-family:$mono; font-size:12px; color:$dim; font-variant-numeric:tabular-nums; }
.dot { width:9px; height:9px; border-radius:50%; background:var(--acc); flex-shrink:0; }
.dot.live { animation:ping 1.6s ease-out infinite; }
@keyframes ping { 0% { box-shadow:0 0 0 0 var(--acc); } 70% { box-shadow:0 0 0 8px transparent; } 100% { box-shadow:0 0 0 0 transparent; } }

/* ---------- KPI strip ---------- */
.kpi { background:$panel; border:1px solid $border; border-top:2px solid var(--acc); border-radius:6px; padding:10px 14px 9px 14px; }
.kpi .lbl { display:flex; align-items:center; gap:6px; font-size:10.5px; font-weight:600; letter-spacing:.08em; text-transform:uppercase; color:$muted; }
.kpi .lbl .dot { width:6px; height:6px; }
.kpi .val { font-family:$mono; font-variant-numeric:tabular-nums; font-size:24px; font-weight:500; color:$text; margin-top:4px; line-height:1.15; }
.kpi .sub { font-family:$mono; font-size:10.5px; color:$dim; margin-top:2px; letter-spacing:.04em; }

/* ---------- legend ---------- */
.legend { display:flex; flex-wrap:wrap; gap:6px; margin-top:-4px; }
.lg { display:inline-flex; align-items:center; gap:6px; font-family:$mono; font-size:10.5px; letter-spacing:.06em; color:$muted;
      border:1px solid $border; background:$panel2; border-radius:999px; padding:3px 9px; }

/* ---------- camera ---------- */
.feed { position:relative; height:206px; border-radius:4px; background:
        repeating-linear-gradient(0deg, rgba(255,255,255,.012) 0 1px, transparent 1px 3px), radial-gradient(ellipse at center, #121821 0%, #0A0D12 75%);
        border:1px solid $border; display:flex; flex-direction:column; align-items:center; justify-content:center; overflow:hidden; }
.rt { position:absolute; width:16px; height:16px; border-color:$dim; border-style:solid; }
.rt.tl { top:10px; left:10px; border-width:1.5px 0 0 1.5px; } .rt.tr { top:10px; right:10px; border-width:1.5px 1.5px 0 0; }
.rt.bl { bottom:10px; left:10px; border-width:0 0 1.5px 1.5px; } .rt.br { bottom:10px; right:10px; border-width:0 1.5px 1.5px 0; }
.xh { position:absolute; width:26px; height:26px; border:1px solid $border2; border-radius:50%; }
.xh::before, .xh::after { content:""; position:absolute; background:$border2; }
.xh::before { left:50%; top:-8px; width:1px; height:42px; } .xh::after { top:50%; left:-8px; height:1px; width:42px; }
.feed .lbl { position:absolute; top:12px; left:34px; font-family:$mono; font-size:10.5px; color:$muted; letter-spacing:.1em; }
.feed .ts { position:absolute; top:12px; right:34px; font-family:$mono; font-size:10.5px; color:$dim; }
.feed .ro { position:absolute; bottom:12px; left:34px; right:34px; display:flex; justify-content:space-between;
            font-family:$mono; font-size:10.5px; color:$muted; letter-spacing:.06em; }
.feed .ctr { font-family:$mono; font-size:11px; letter-spacing:.2em; color:$dim; margin-top:54px; }

/* ---------- command log ---------- */
.badge-cmd { display:inline-block; min-width:20px; text-align:center; font-family:$mono; font-weight:600; font-size:11.5px;
             border-radius:4px; padding:1px 5px; color:#0A0C10; }
.nextcmd { display:flex; align-items:center; gap:10px; background:$panel2; border:1px solid $border; border-radius:6px; padding:8px 10px; margin-bottom:8px; }
.nextcmd .nm { font-family:$mono; font-size:12.5px; font-weight:600; color:$text; letter-spacing:.06em; }
.nextcmd .st { margin-left:auto; font-family:$mono; font-size:10.5px; color:$muted; letter-spacing:.08em; }
.reason { font-size:12px; color:$muted; margin:0 0 8px 2px; }
.log { font-family:$mono; font-size:11.5px; max-height:182px; overflow-y:auto; border-top:1px solid $border; }
.log .row { display:grid; grid-template-columns:44px 26px 1fr; gap:8px; align-items:center; padding:4px 2px; border-bottom:1px solid #181D26; color:#C9D1D9; }
.log .row .n { color:$dim; font-variant-numeric:tabular-nums; }

/* ---------- co-pilot ---------- */
.engine { font-family:$mono; font-size:10px; font-weight:600; letter-spacing:.1em; padding:2px 8px; border-radius:4px; border:1px solid; }
.standby { display:flex; gap:10px; align-items:flex-start; background:$panel2; border:1px solid $border; border-radius:6px; padding:10px 12px; }
.standby .t { font-size:12.5px; font-weight:700; letter-spacing:.1em; text-transform:uppercase; color:$safe; }
.standby .d { font-size:12px; color:$muted; margin-top:2px; }
.sev { font-family:$mono; font-size:10.5px; font-weight:600; letter-spacing:.1em; padding:2px 8px; border-radius:4px; color:#0A0C10; }
.zonehd { display:flex; align-items:center; gap:8px; margin:2px 0 10px 0; }
.zonehd b { font-size:14px; color:$text; letter-spacing:.02em; }
.interlock { display:flex; gap:10px; align-items:flex-start; border:1px solid $fire; border-left:4px solid $fire; background:rgba(248,81,73,.08);
             border-radius:6px; padding:9px 11px; margin:0 0 10px 0; }
.interlock .t { font-family:$mono; font-size:12px; font-weight:600; letter-spacing:.08em; color:#FF7B72; }
.interlock .d { font-size:12px; color:#E6EDF3; margin-top:2px; }
.warnline { display:flex; gap:8px; font-size:12.5px; color:#E3B341; margin-bottom:10px; line-height:1.45; }
.kv { display:flex; gap:8px; font-size:12.5px; color:$text; margin-bottom:6px; align-items:center; }
.kv .k { font-size:10.5px; font-weight:600; letter-spacing:.08em; text-transform:uppercase; color:$muted; min-width:86px; }
ol.steps { counter-reset:s; list-style:none; padding:0; margin:4px 0 10px 0; }
ol.steps li { counter-increment:s; position:relative; padding:5px 0 5px 30px; font-size:12.5px; line-height:1.45; color:#D0D7DE; border-bottom:1px solid #181D26; }
ol.steps li::before { content:counter(s, decimal-leading-zero); position:absolute; left:0; top:5px; font-family:$mono; font-size:11px; color:$accent; }
.srctag { display:inline-block; font-family:$mono; font-size:10.5px; color:#9ECBFF; background:$panel2; border:1px solid $border2;
          border-radius:4px; padding:1px 6px; margin:2px 4px 2px 0; letter-spacing:.04em; }
.qa-q { font-size:11.5px; color:$muted; margin-top:10px; }
.qa-q b { color:$text; font-weight:500; }
.answer { background:$panel2; border:1px solid $border; border-left:3px solid $accent; border-radius:6px; padding:9px 11px;
          font-size:12.5px; line-height:1.55; color:#D0D7DE; margin-top:6px; }
ul.ans { margin:6px 0 0 0; padding-left:16px; } ul.ans li { margin:3px 0; }
ul.ans li::marker { color:$accent; }
.answer .srctag { margin:0 0 0 2px; padding:0 5px; }
.qa-meta { margin-top:6px; display:flex; flex-wrap:wrap; align-items:center; gap:2px; }

/* ---------- widgets ---------- */
.stButton > button, .stDownloadButton > button, div[data-testid="stFormSubmitButton"] > button {
    background:#161B23; border:1px solid $border2; color:#C9D1D9; border-radius:6px; min-height:34px; }
.stButton > button:hover, .stDownloadButton > button:hover { border-color:$accent; color:$text; background:#1A212B; }
.stButton > button p, .stDownloadButton > button p { font-size:12.5px; font-weight:500; letter-spacing:.02em; }
div[data-testid="stFormSubmitButton"] > button { background:rgba(57,197,207,.10); border-color:$accent; color:$accent; }
div[data-testid="stFormSubmitButton"] > button:hover { background:rgba(57,197,207,.18); color:#7EE2E8; border-color:#7EE2E8; }
div[data-testid="stFormSubmitButton"] > button p { font-family:$mono; font-weight:600; font-size:12px; letter-spacing:.12em; text-transform:uppercase; }
.stDownloadButton > button { border-color:#2F4A55; color:$accent; }
div[class*="st-key-qq_"] { margin-bottom:-8px; }
div[class*="st-key-qq_"] button { border-radius:999px; min-height:28px; padding:2px 12px; background:$panel2; justify-content:flex-start; }
div[class*="st-key-qq_"] button p { font-size:11px !important; color:$muted; }
div[class*="st-key-qq_"] button:hover p { color:$text; }
div[data-testid="stTextInput"] div[data-baseweb="input"] { background:$panel2 !important; border:1px solid rgba(57,197,207,.55) !important; border-radius:6px; }
div[data-testid="stTextInput"] div[data-baseweb="input"]:focus-within { border-color:$accent !important; box-shadow:0 0 0 2px rgba(57,197,207,.15); }
div[data-testid="stTextInput"] input { color:$text !important; background:$panel2 !important; font-size:13px; }
div[data-testid="stTextInput"] input::placeholder { color:$dim !important; }
div[data-testid="stForm"] { padding:0 !important; border:none !important; }
div[data-baseweb="select"] > div { background:$panel2; border-color:$border2; }

/* ---------- sidebar ---------- */
section[data-testid="stSidebar"] { background:#0D1016; border-right:1px solid $border; }
.brand { display:flex; align-items:center; gap:10px; padding:2px 0 12px 0; border-bottom:1px solid $border; margin-bottom:6px; }
.brand .mk { width:30px; height:30px; border-radius:6px; border:1px solid $border2; background:$panel; display:flex; align-items:center; justify-content:center; color:$accent; }
.brand .t { font-size:13px; font-weight:700; letter-spacing:.1em; color:$text; }
.brand .s { font-family:$mono; font-size:10px; color:$dim; letter-spacing:.06em; }
.sbinfo { font-family:$mono; font-size:11px; color:$muted; background:$panel; border:1px solid $border; border-radius:6px; padding:9px 11px; line-height:1.7; }
.issues { font-family:$mono; font-size:11px; color:#E3B341; background:rgba(210,153,34,.06); border:1px solid rgba(210,153,34,.35);
          border-radius:6px; padding:7px 12px; margin:-6px 0 14px 0; line-height:1.6; }
.issues .t { font-weight:600; letter-spacing:.1em; color:$muted; }
.telemetry { display:grid; grid-template-columns:auto repeat(5, minmax(0, 1fr)) auto; align-items:stretch; gap:8px;
             background:$panel; border:1px solid $border; border-radius:6px; padding:8px; margin:-6px 0 14px 0; font-family:$mono; }
.telemetry .th { display:flex; flex-direction:column; justify-content:center; gap:3px; padding:0 10px 0 6px;
                 font-size:11px; font-weight:700; letter-spacing:.12em; color:$text; line-height:1.25; }
.telemetry .th .ico { color:$accent; }
.telemetry .tl { display:flex; flex-direction:column; justify-content:center; gap:3px; background:#0D1117;
                 border:1px solid #2A3240; border-left:3px solid var(--tc); border-radius:5px; padding:7px 10px; min-width:0; }
.telemetry .tl .k { font-size:11px; font-weight:600; letter-spacing:.12em; color:#AAB4BF; }
.telemetry .tl .v { font-size:16px; font-weight:700; letter-spacing:.06em; color:var(--tc); white-space:nowrap;
                    overflow:hidden; text-overflow:ellipsis; font-variant-numeric:tabular-nums; }
.telemetry .tn { display:flex; align-items:center; padding:0 6px; font-size:10.5px; color:#8B949E; letter-spacing:.06em; white-space:nowrap; }
.warn { font-family:$mono; font-size:11px; color:#E3B341; }
""")

html_md("<style>" + _CSS.substitute(
    bg=C["bg"], panel=C["panel"], panel2=C["panel2"], border=C["border"], border2=C["border2"],
    text=C["text"], muted=C["muted"], dim=C["dim"], accent=C["accent"], safe=C["safe"], fire=C["fire"],
    sans=SANS, mono=MONO) + "</style>")


def hex_rgba(hex_color: str, alpha: float) -> str:
    """'#RRGGBB' -> 'rgba(r,g,b,a)'. Plotly rejects 8-digit '#RRGGBBAA' hex."""
    h = hex_color.lstrip("#")
    return f"rgba({int(h[0:2], 16)},{int(h[2:4], 16)},{int(h[4:6], 16)},{alpha})"


def rc(r, c) -> str:
    return f"R{r}·C{c}"


def section_header(title: str, icon_name: str, meta: str = "") -> str:
    return (f'<div class="hdr"><span class="ttl">{icon(icon_name)}{title}</span>'
            f'<span class="meta">{meta}</span></div>')


def engine_label(mode_name: str) -> str:
    return "LLM + RAG" if mode_name == copilot.ENGINE_LLM else "OFFLINE RAG"


def engine_badge(mode_name: str) -> str:
    col = C["accent"] if mode_name == copilot.ENGINE_LLM else C["muted"]
    return f'<span class="engine" style="color:{col};border-color:{col}55">{engine_label(mode_name)}</span>'


TEL_ON = "#E6EDF3"        # readable neutral for "normal" values on the dark strip


def telemetry_strip(tel, source, schema) -> str:
    """HARDWARE / LINK TELEMETRY strip for Live Mode (schema_v1 fields), high contrast for demos."""
    def tile(label, value, color):
        return (f'<div class="tl" style="--tc:{color}"><span class="k">{label}</span>'
                f'<span class="v">{value}</span></div>')
    head = f'<div class="th">{icon("link", 13)}<span>HARDWARE /</span><span>LINK TELEMETRY</span></div>'
    if not tel:
        note = "legacy feed · no hardware fields" if source else "no controller connected"
        return (f'<div class="telemetry">{head}' + "".join(tile(k, "N/A", C["dim"]) for k in
                ("BT LINK", "PUMP", "IR FLAME", "OBSTACLE")) + tile("LAST ACK", "-", C["dim"])
                + f'<div class="tn">{note}</div></div>')
    bt, pump = tel.get("bluetooth_connected"), tel.get("pump_on")
    flame, obstacle = tel.get("flame_confirmed"), tel.get("obstacle_detected")
    ack = tel.get("last_ack") or "-"
    ack_col = {"K": C["safe"], "O": C["standoff"], "B": C["fire"]}.get(ack, C["dim"])
    return (f'<div class="telemetry">{head}'
            + tile("BT LINK", "CONNECTED" if bt else "MOCK-OFFLINE", C["safe"] if bt else C["standoff"])
            + tile("PUMP", "ON" if pump else "OFF", "#58A6FF" if pump else TEL_ON)
            + tile("IR FLAME", "CONFIRMED" if flame else "CLEAR", C["fire"] if flame else TEL_ON)
            + tile("OBSTACLE", "DETECTED" if obstacle else "CLEAR", C["standoff"] if obstacle else TEL_ON)
            + tile("LAST ACK", html.escape(ack), ack_col)
            + f'<div class="tn">{html.escape(source or "")}<br>{html.escape(schema or "")}</div></div>')


# ================================================================ state
@st.cache_resource
def get_map() -> MallMap:
    return MallMap(load_config())


@st.cache_resource
def _map_from_file(path: str, mtime: float) -> MallMap:
    return MallMap(load_config(Path(path)))


def get_live_map() -> MallMap:
    """Live Mode map: shared/active_map.json (written by run_system.py for main.py --scenario runs,
    whose walled grids differ from shared/config.json), else the shared config map."""
    path = active_map_path(SHARED_DIR)
    if path is None:
        return get_map()
    try:
        return _map_from_file(str(path), path.stat().st_mtime)
    except OSError:
        return get_map()


@st.cache_resource
def get_knowledge_base():
    """Parse + index the SOP once per server process (never on a live refresh)."""
    return copilot.get_kb()


if "sim" not in st.session_state:
    st.session_state.sim = MallSimulator()
    st.session_state.auto = False
    st.session_state.warn = []
sim: MallSimulator = st.session_state.sim
mall = get_map()
kb = get_knowledge_base()


# ================================================================ sidebar
# Runs only on full reruns (fragments below never touch it), and every full run now
# completes normally, so Streamlit removes widgets of the other mode: no stale or
# duplicated controls when switching between Simulation and Live Mode.
with st.sidebar:
    html_md(f"""<div class="brand"><div class="mk">{icon('console', 16)}</div>
        <div><div class="t">COMMAND CONSOLE</div><div class="s">MALL FIRE-SAFETY · UNIT FR-01</div></div></div>""")
    mode = st.radio("Mode", ["Simulation Mode", "Live Mode"], horizontal=False, key="mode",
                    help="Live Mode polls shared/state.json (Member 2), then shared/live_state.json")

    if mode == "Simulation Mode":
        html_md('<div class="micro">Scenarios</div>')
        for name in MallSimulator.SCENARIOS:
            if st.button(name, use_container_width=True):
                sim.load_scenario(name)
                st.session_state.auto = False

        html_md('<div class="micro">Manual cell control</div>')
        picked = st.multiselect(
            "Cells", sorted(mall.zone_of),
            format_func=lambda p: f"[{p[0]},{p[1]}] {zone_label(mall.zone_of[p])}")
        c1, c2, c3 = st.columns(3)
        if c1.button("Fire", use_container_width=True) and picked:
            st.session_state.warn = sim.set_hazard(picked, "FIRE")
        if c2.button("Smoke", use_container_width=True) and picked:
            st.session_state.warn = sim.set_hazard(picked, "SMOKE")
        if c3.button("Clear", use_container_width=True) and picked:
            st.session_state.warn = sim.set_hazard(picked, "CLEAR")
        for w in st.session_state.warn:
            html_md(f'<div class="warn">WARN · {html.escape(w)}</div>')

        html_md('<div class="micro">Robot control</div>')
        r1, r2 = st.columns(2)
        if r1.button("Step", use_container_width=True):
            sim.step()
        if r2.button("Reset", use_container_width=True):
            sim.reset()
            st.session_state.auto = False
            st.session_state.warn = []
        st.session_state.auto = st.toggle("Auto-run", value=st.session_state.auto)
    else:
        st.session_state.auto = False
        html_md(f"""<div class="micro">Live integration</div><div class="sbinfo">
            POLL&nbsp;&nbsp;&nbsp;{POLL_SECONDS:.1f} s<br>STATE&nbsp;&nbsp;shared/state.json<br>
            <span class="dim">&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;fallback: live_state.json</span><br>
            FRAME&nbsp;&nbsp;shared/latest_frame.jpg</div>""")

    html_md('<div class="sep"></div>')
    with st.expander("AI Co-pilot Settings"):
        api_key = st.text_input("Gemini or Groq API key (optional)", type="password", key="copilot_api_key",
                                help="Auto-detected: keys starting with gsk_ use Groq, others Gemini. "
                                     "Leave empty to use GEMINI_API_KEY / GROQ_API_KEY env vars, or offline mode.")
        copilot.set_api_key(api_key)
        es = copilot.engine_status()
        provider = f" · {es['provider'].upper()}" if es["configured"] and es["provider"] else ""
        html_md(f'<div style="margin:2px 0 4px 0">{engine_badge(es["mode"])}'
                f'<span class="dim mono" style="font-size:10.5px">{provider}</span></div>')
        if es["last_error"]:
            html_md(f'<div class="warn">LLM unreachable · local SOP fallback active<br>'
                    f'<span class="dim">{html.escape(es["last_error"][:70])}</span></div>')
    bt = mall.config["bluetooth"]
    html_md(f'<div class="sbinfo" style="margin-top:10px">{icon("link", 12)}&nbsp; LINK&nbsp;&nbsp;'
            f'{bt["port"]} · {bt["baud_rate"]} BAUD</div>')

LIVE = mode == "Live Mode"
if LIVE:
    mall = get_live_map()          # the map main.py is actually running on
REFRESH_S = POLL_SECONDS if LIVE else (AUTO_STEP_SECONDS if st.session_state.auto else None)


# ================================================================ view model (shared by all fragments)
def build_view() -> dict:
    """Read the active source once and derive everything the panels render."""
    v = {"plan": None, "stale": False, "has_live_vision": True, "live_issues": [], "live": {},
         "mission_state": None, "telemetry": None}
    if not LIVE:
        v.update(vision=sim.vision_state(), decision=sim.decision, smoke_cells=set(sim.smoke), log=list(sim.log))
    else:
        live = load_live_state(SHARED_DIR, mall)     # state.json (schema_v1) first, then live_state.json
        vision = live["vision"]
        rb = vision["robot"]
        decision = live["navigation"]
        if decision is None and rb.get("detected"):  # no controller yet: plan locally from vision
            fires = {(f["row"], f["col"]) for f in vision["fire_cells"]}
            decision = mall.decide(fires, (rb["row"], rb["col"]), rb["heading"])
        if decision is None:
            decision = {"action_state": "IDLE", "selected_fire_zone": None, "fire_cluster_cells": [],
                        "target_standoff_cell": None, "priority_score": 0.0, "water_allowed": True,
                        "path": [], "next_command": "S", "reason": "Waiting for live data..."}
        hist = st.session_state.setdefault("live_log", [])
        if not hist or hist[-1]["cmd"] != decision["next_command"] or hist[-1]["reason"] != decision["reason"]:
            hist.append({"tick": len(hist) + 1, "cmd": decision["next_command"],
                         "state": live["mission_state"] or decision["action_state"], "reason": decision["reason"]})
            del hist[:-200]
        v.update(vision=vision, decision=decision, smoke_cells=set(), log=live["command_log"] or list(hist),
                 plan=live["emergency_plan"], stale=live["stale"], has_live_vision=live["has_vision"],
                 live_issues=live["issues"] + [f"controller: {w}" for w in live["controller_warnings"]],
                 live=live, mission_state=live["mission_state"], telemetry=live["telemetry"])

    vision, decision, mission = v["vision"], v["decision"], v["mission_state"]
    v["fire_cells"] = {(f["row"], f["col"]) for f in vision["fire_cells"]}
    v["robot"] = vision["robot"]
    v["state"] = decision["action_state"]                  # internal state (drives logic)
    v["display_state"] = mission or v["state"]             # schema_v1 action_state when available
    v["zone_name"] = zone_label(decision.get("selected_fire_zone"))
    zone_engaged = bool(decision.get("selected_fire_zone")) and mission not in ("COMPLETED", "IDLE")
    v["incident_active"] = (vision["status"] != "SAFE" or v["state"] == "SAFETY_HOLD" or zone_engaged) \
        and v["has_live_vision"]
    if decision.get("selected_fire_zone"):
        v["plan_zone"], v["plan_water"] = decision["selected_fire_zone"], decision.get("water_allowed", True)
    elif v["smoke_cells"]:
        v["plan_zone"] = mall.zone_of[sorted(v["smoke_cells"])[0]]
        v["plan_water"] = mall.zones[v["plan_zone"]]["water_allowed"]
    else:
        v["plan_zone"], v["plan_water"] = "general", True
    v["plan_cells"] = decision.get("fire_cluster_cells") or [[f["row"], f["col"]] for f in vision["fire_cells"]]
    v["plan_status"] = "FIRE" if (v["state"] == "SAFETY_HOLD" or zone_engaged) else vision["status"]
    v["copilot_ctx"] = ({"zone": v["plan_zone"], "status": v["plan_status"], "water_allowed": v["plan_water"]}
                        if v["incident_active"] else None)
    return v


def get_view(refresh: bool = False) -> dict:
    """Simulation: always fresh (in-memory). Live: one file read per ~0.25 s shared by all fragments."""
    if not LIVE:
        return build_view()
    cached = st.session_state.get("_live_view")
    if refresh or cached is None or time.time() - cached[0] > 0.25:
        cached = (time.time(), build_view())
        st.session_state["_live_view"] = cached
    return cached[1]


# ================================================================ floor plan
@st.cache_resource
def static_floor_layers(rows: int, cols: int, walls_key: str, zones_key: str, exits_key: str):
    """Cells, wall hatching, zone tags, coordinates and exit labels never change:
    build them once per config instead of ~150 add_shape() calls on every refresh."""
    shapes, notes = [], []
    h = 0.47
    tagged = set()
    for r in range(rows):
        for c in range(cols):
            if mall.walls[r][c]:
                shapes.append(dict(type="rect", x0=c - h, x1=c + h, y0=r - h, y1=r + h, layer="below",
                                   fillcolor=C["wall"], line=dict(color="#1A1F28", width=1)))
                for d in (-0.47, -0.235, 0.0, 0.235, 0.47):          # 45-degree hatch, clipped to the cell
                    u0, u1 = max(-h, -h + d), min(h, h + d)
                    if u1 - u0 > 0.02:
                        shapes.append(dict(type="line", x0=c + u0, y0=r + u0 - d, x1=c + u1, y1=r + u1 - d,
                                           line=dict(color=C["hatch"], width=1), layer="below"))
                continue
            z = mall.zone_of[(r, c)]
            edge = ZONE_ACCENT.get(z)
            shapes.append(dict(type="rect", x0=c - h, x1=c + h, y0=r - h, y1=r + h, layer="below",
                               fillcolor=C.get(z, C["corridor"]),
                               line=dict(color=hex_rgba(edge, 0.4) if edge else C["border"], width=1)))
            if z in ZONE_TAG and z not in tagged:
                tagged.add(z)
                notes.append(dict(x=c - h + 0.05, y=r - h + 0.04, text=ZONE_TAG[z], showarrow=False,
                                  xanchor="left", yanchor="top", font=dict(family=PLOT_MONO, size=9, color=edge)))
            notes.append(dict(x=c + h - 0.04, y=r + h - 0.03, text=f"{r},{c}", showarrow=False,
                              xanchor="right", yanchor="bottom", font=dict(family=PLOT_MONO, size=8, color="#343B48")))
    for name, (er, ec) in mall.config.get("exits", {}).items():       # main exit already carries its zone tag
        if mall.zone_of.get((er, ec)) == "main_exit":
            continue
        code = name.split()[-1] if "-" in name.split()[-1] else "EXIT"
        notes.append(dict(x=ec + h - 0.05, y=er - h + 0.04, text=f"EXIT {code}", showarrow=False,
                          xanchor="right", yanchor="top", hovertext=name,
                          font=dict(family=PLOT_MONO, size=8.5, color=C["safe"])))
    return shapes, notes


def grid_figure(v: dict) -> go.Figure:
    decision, state, robot, fire_cells = v["decision"], v["state"], v["robot"], v["fire_cells"]
    rows, cols = mall.rows, mall.cols
    static_shapes, static_notes = static_floor_layers(
        rows, cols, str(mall.walls), str(sorted(mall.zones)), str(sorted(mall.config.get("exits", {}).items())))
    shapes, traces = list(static_shapes), []

    for r, c in decision.get("fire_cluster_cells") or []:              # selected fire cluster
        shapes.append(dict(type="rect", x0=c - .42, x1=c + .42, y0=r - .42, y1=r + .42,
                           line=dict(color=C["hold"] if state == "SAFETY_HOLD" else C["fire"], width=1.5, dash="dash")))
    path = decision.get("path") or []                                   # BFS path
    if len(path) > 1:
        traces.append(go.Scatter(x=[p[1] for p in path], y=[p[0] for p in path], mode="lines+markers",
                                 hoverinfo="skip", line=dict(color=C["accent"], width=2, dash="dash"),
                                 marker=dict(size=5, color=C["accent"])))
    so = decision.get("target_standoff_cell")                           # standoff: corner brackets
    if so:
        sr, sc, k, a = so[0], so[1], 0.40, 0.15
        for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
            x, y = sc + dx * k, sr + dy * k
            shapes.append(dict(type="line", x0=x, y0=y, x1=x - dx * a, y1=y, line=dict(color=C["standoff"], width=2)))
            shapes.append(dict(type="line", x0=x, y0=y, x1=x, y1=y - dy * a, line=dict(color=C["standoff"], width=2)))
    for r, c in v["smoke_cells"]:                                       # smoke: dashed rings
        for rad, dash in ((0.30, "dot"), (0.18, "dash")):
            shapes.append(dict(type="circle", x0=c - rad, x1=c + rad, y0=r - rad, y1=r + rad,
                               line=dict(color=C["smoke"], width=1.3, dash=dash), fillcolor="rgba(210,153,34,0.05)"))
    if fire_cells:                                                      # fire: glowing diamond beacon
        fx, fy = [c for _, c in fire_cells], [r for r, _ in fire_cells]
        for size, color in ((36, "rgba(248,81,73,0.14)"), (24, "rgba(248,81,73,0.30)")):
            traces.append(go.Scatter(x=fx, y=fy, mode="markers", hoverinfo="skip",
                                     marker=dict(symbol="diamond", size=size, color=color)))
        traces.append(go.Scatter(x=fx, y=fy, mode="markers", hoverinfo="text",
                                 hovertext=[f"FIRE {rc(r, c)}" for r, c in fire_cells],
                                 marker=dict(symbol="diamond", size=13, color=C["fire"],
                                             line=dict(color="#FFB4AE", width=1))))
    if robot.get("detected") and robot.get("row") is not None:          # robot: chevron + halo
        rx, ry = robot["col"], robot["row"]
        traces.append(go.Scatter(x=[rx], y=[ry], mode="markers", hoverinfo="skip",
                                 marker=dict(symbol="circle-open", size=38, color="rgba(57,197,207,0.35)",
                                             line=dict(width=1))))
        traces.append(go.Scatter(
            x=[rx], y=[ry], mode="markers", hoverinfo="text",
            hovertext=f"ROBOT {rc(ry, rx)} · HDG {robot['heading']}",
            marker=dict(symbol="triangle-up", size=22, angle=HEADING_ANGLE.get(robot["heading"], 0),
                        color=C["accent"], line=dict(color=C["bg"], width=2))))

    axis = dict(showgrid=False, zeroline=False, showline=False, ticks="",
                tickfont=dict(family=PLOT_MONO, size=10, color=C["dim"]))
    layout = dict(
        height=520, margin=dict(l=8, r=8, t=8, b=8), showlegend=False,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        shapes=shapes, annotations=list(static_notes),
        xaxis=dict(range=[-.55, cols - .45], tickvals=list(range(cols)), ticktext=[f"C{c}" for c in range(cols)],
                   side="top", **axis),
        yaxis=dict(range=[rows - .45, -.55], tickvals=list(range(rows)), ticktext=[f"R{r}" for r in range(rows)],
                   scaleanchor="x", scaleratio=1, **axis),
        hoverlabel=dict(bgcolor=C["panel"], bordercolor=C["border2"],
                        font=dict(family=PLOT_MONO, size=11, color=C["text"])),
    )
    return go.Figure(data=traces, layout=layout)


def legend_html() -> str:
    def sw(svg_body: str) -> str:
        return f'<svg width="14" height="14" viewBox="0 0 14 14" fill="none">{svg_body}</svg>'
    items = [
        (sw(f'<path d="M7 2 12 12 7 9.5 2 12Z" fill="{C["accent"]}"/>'), "ROBOT"),
        (sw(f'<path d="M1 7H13" stroke="{C["accent"]}" stroke-width="2" stroke-dasharray="3 2"/>'), "BFS PATH"),
        (sw(f'<path d="M2 5V2H5M9 2H12V5M12 9V12H9M5 12H2V9" stroke="{C["standoff"]}" stroke-width="1.6"/>'), "STANDOFF"),
        (sw(f'<path d="M7 1.5 12.5 7 7 12.5 1.5 7Z" fill="{C["fire"]}"/>'), "FIRE"),
        (sw(f'<circle cx="7" cy="7" r="5" stroke="{C["smoke"]}" stroke-width="1.3" stroke-dasharray="2 1.6"/>'), "SMOKE"),
        (sw(f'<rect x="1.5" y="1.5" width="11" height="11" fill="{C["wall"]}" stroke="#2A3240"/>'
            f'<path d="M1.5 7 7 1.5M1.5 12.5 12.5 1.5M7 12.5 12.5 7" stroke="#2A3240"/>'), "WALL"),
        (sw(f'<rect x="2" y="4" width="10" height="6" rx="1" stroke="{C["safe"]}" stroke-width="1.3"/>'), "EXIT"),
    ]
    return '<div class="legend">' + "".join(f'<span class="lg">{s}{t}</span>' for s, t in items) + "</div>"


# ================================================================ co-pilot helpers
DEFAULT_QUESTION = "Can we spray water in the electrical room?"
QUICK_QUESTIONS = {
    "Water in electrical room?": DEFAULT_QUESTION,
    "Food court evacuation?": "How do we evacuate the food court and shut off the gas?",
    "Main exit blocked?": "What do we do if the main exit is blocked?",
}


def run_copilot_question(question: str, ctx) -> None:
    """Ask the co-pilot and persist the result so robot steps / live refreshes never erase it."""
    result = copilot.ask_sop_copilot(question, ctx)
    st.session_state["copilot_last_qa"] = {"question": question, "answer": result["answer"],
                                           "sources": result["sources"],
                                           "engine_mode": result["engine_mode"]}


def format_answer(text: str) -> str:
    """Bullet lines -> list items; inline [SOP-XX] -> monospace chips."""
    intro, items = [], []
    for line in text.splitlines():
        line = html.escape(line.strip())
        if not line:
            continue
        line = re.sub(r"\[(SOP-\d+)\]", r'<span class="srctag">[\1]</span>', line)
        (items if line.startswith("- ") else intro).append(line[2:] if line.startswith("- ") else line)
    body = "<br>".join(intro)
    if items:
        body += '<ul class="ans">' + "".join(f"<li>{i}</li>" for i in items) + "</ul>"
    return body


def src_chips(sources) -> str:
    return "".join(f'<span class="srctag">[{html.escape(s)}]</span>' for s in sources)


# ================================================================ panels (fragments)
def panel_status() -> None:
    """Status bar + telemetry + data warnings. Also advances the simulator during Auto-run."""
    if not LIVE and st.session_state.auto:
        if sim.is_settled():
            st.session_state.auto = False
            st.rerun(scope="app")                       # full rerun: refresh the toggle, stop polling
        sim.step()
    v = get_view(refresh=True)
    vision, state, mission, live = v["vision"], v["state"], v["mission_state"], v["live"]
    zone_name, fire_cells = v["zone_name"], v["fire_cells"]
    if not v["has_live_vision"]:
        acc, ico_name, title = C["accent"], "link", "AWAITING LIVE DATA"
        sub = v["live_issues"][0] if v["live_issues"] else "Waiting for shared/state.json or shared/live_state.json"
    elif mission in ERROR_STATES:
        acc, ico_name, title = C["fire"], "alert", mission.replace("_", " ")
        sub = (f"{live.get('error_code') or 'NO ERROR CODE'} · "
               f"{live.get('error_message') or 'controller reported an error without a message'}")
    elif state == "SAFETY_HOLD":
        acc, ico_name, title = C["hold"], "lock", "SAFETY HOLD — WATER LOCKED"
        sub = f"Fire in {zone_name} · water interlock engaged · dispatch CO2 team and isolate power"
    elif mission == "OBSTACLE_BLOCKED":
        acc, ico_name, title = C["smoke"], "alert", "OBSTACLE BLOCKED"
        sub = f"Path obstructed · robot holding position · target zone: {zone_name or '—'}"
    elif vision["status"] == "FIRE":
        acc, ico_name, title = C["fire"], "flame", "ACTIVE FIRE"
        sub = (f"{v['display_state'].replace('_', ' ')} · target zone: {zone_name or '—'} · "
               f"{len(fire_cells)} cell(s) burning")
    elif vision["status"] == "SMOKE":
        acc, ico_name, title = C["smoke"], "alert", "SMOKE PRE-ALERT"
        sub = "Smoke detected · no flame confirmed · robot on standby, pump off"
    elif mission == "COMPLETED":
        acc, ico_name, title = C["teal"], "shield", "MISSION COMPLETE"
        sub = "All target fires extinguished · robot idle · pump off"
    else:
        acc, ico_name, title = C["safe"], "shield", "SYSTEM NOMINAL"
        sub = "All zones clear · no smoke or fire detected"
    if state == "BLOCKED" and mission is None:
        sub = "Robot path BLOCKED · " + v["decision"]["reason"]
    live_dot = "live" if (state == "SAFETY_HOLD" or vision["status"] != "SAFE"
                          or mission in (*ERROR_STATES, "OBSTACLE_BLOCKED")) else ""
    mode_pill = "LIVE FEED" if LIVE else "SIMULATION"
    src_pill = (f'<span class="pill">SRC {html.escape(live["source"])} · '
                f'{"V1" if live["schema"] == "schema_v1" else "LEGACY"}</span>' if LIVE and live.get("source") else "")
    stale_pill = (f'<span class="pill" style="color:{C["smoke"]};border-color:{C["smoke"]}66">STALE DATA</span>'
                  if v["stale"] and LIVE else "")
    html_md(f"""<div class="statusbar" style="--acc:{acc}">
      <div class="sb-left"><span class="dot {live_dot}"></span>
        <div><div class="sb-title">{icon(ico_name, 16)}{title}</div><div class="sb-sub">{html.escape(sub)}</div></div></div>
      <div class="sb-right">{stale_pill}{src_pill}<span class="pill">{mode_pill}</span>
        <span class="clock">{time.strftime('%H:%M:%S')}</span></div></div>""")
    if LIVE:
        html_md(telemetry_strip(v["telemetry"], live.get("source"), live.get("schema")))
        if v["live_issues"] and v["has_live_vision"]:
            html_md('<div class="issues"><span class="t">LIVE DATA WARNINGS</span>'
                    + "".join(f"<div>{html.escape(i)}</div>" for i in v["live_issues"][:5]) + "</div>")


def panel_left() -> None:
    """Floor plan, KPI strip, camera feed and command log."""
    v = get_view()
    vision, decision, robot, fire_cells, log = v["vision"], v["decision"], v["robot"], v["fire_cells"], v["log"]
    with st.container(border=True):
        html_md(section_header("Floor plan // Level G", "grid",
                               f"GRID {mall.rows}×{mall.cols} · ZONES {len(mall.zones)} · "  # noqa: RUF001
                               f"EXITS {len(mall.config.get('exits', {}))}"))
        st.plotly_chart(grid_figure(v), use_container_width=True, config={"displayModeBar": False},
                        key="floor_plan")
        html_md(legend_html())

    detected = robot.get("detected") and robot.get("row") is not None
    gate_open = decision.get("water_allowed", True)
    n_fire = len(fire_cells)
    kpis = [
        ("Active fires", f"{n_fire:02d}", "CELLS BURNING" if n_fire else "ALL CLEAR",
         C["fire"] if n_fire else C["safe"]),
        ("Priority score", f"{decision.get('priority_score', 0):.2f}", "2·Wz + N − 0.3·D", C["accent"]),  # noqa: RUF001
        ("Robot pose", rc(robot['row'], robot['col']) if detected else "R-·C-",
         f"HEADING {robot['heading']}" if detected else "NOT DETECTED", C["accent"] if detected else C["dim"]),
        ("Water gate", "OPEN" if gate_open else "LOCKED", "INTERLOCK CLEAR" if gate_open else "ELECTRICAL INTERLOCK",
         C["safe"] if gate_open else C["hold"]),
    ]
    for col, (lbl, val, subtxt, kc) in zip(st.columns(4), kpis):
        html_md(f"""<div class="kpi" style="--acc:{kc}"><div class="lbl"><span class="dot"></span>{lbl}</div>
            <div class="val" style="color:{kc if lbl == 'Water gate' else C['text']}">{val}</div>
            <div class="sub">{subtxt}</div></div>""", col)
    st.write("")

    cam, cmdlog = st.columns([1, 1.25], gap="medium")
    with cam:
        with st.container(border=True):
            rec_col = C["fire"] if LIVE and not v["stale"] else C["dim"]
            html_md(section_header("CAM-01 // Overhead feed", "video",
                                   f'<span class="dot" style="--acc:{rec_col};width:6px;height:6px;display:inline-block;'
                                   f'margin-right:5px;vertical-align:1px"></span>{"REC" if LIVE else "SIM"}'))
            shown = False
            if LIVE and LATEST_FRAME.exists():
                try:
                    with Image.open(LATEST_FRAME) as im:
                        st.image(im.copy(), use_container_width=True)
                    shown = True
                except Exception:  # noqa: S110 - frame mid-replace; the next refresh shows it
                    pass
            if not shown:
                label = "NO SIGNAL" if LIVE else "SIMULATED FEED"
                status_col = {"FIRE": C["fire"], "SMOKE": C["smoke"]}.get(vision["status"], C["safe"])
                html_md(f"""<div class="feed"><span class="rt tl"></span><span class="rt tr"></span>
                    <span class="rt bl"></span><span class="rt br"></span><span class="xh"></span>
                    <span class="lbl">CAM-01</span><span class="ts">{time.strftime('%Y-%m-%d %H:%M:%S')}</span>
                    <div class="ctr">{label}</div>
                    <div class="ro"><span>STATUS <b style="color:{status_col}">{vision['status']}</b></span>
                    <span>CONF {vision['confidence']:.2f}</span><span>FIRE CELLS {len(fire_cells)}</span></div></div>""")

    with cmdlog:
        nc = decision["next_command"]
        queue = decision.get("commands_queue") or []
        queue_html = ('<div class="reason mono" style="margin-top:-2px">QUEUE&nbsp; '
                      + " ".join(f'<span class="badge-cmd" style="background:{CMD_COLORS.get(q, C["muted"])}">{q}</span>'
                                 for q in queue[:12]) + "</div>") if queue else ""
        rows_html = "".join(
            f'<div class="row"><span class="n">#{e["tick"]:03d}</span>'
            f'<span class="badge-cmd" style="background:{CMD_COLORS.get(e["cmd"], C["muted"])}">{html.escape(e["cmd"])}</span>'
            f'<span>{html.escape(e["reason"])}</span></div>' for e in reversed(log[-40:]))
        html_md(f"""<div class="card">{section_header('Event log // Robot commands', 'terminal', f'{len(log)} EVENTS')}
            <div class="nextcmd"><span class="dim mono" style="font-size:10.5px">NEXT</span>
            <span class="badge-cmd" style="background:{CMD_COLORS.get(nc, C['muted'])}">{nc}</span>
            <span class="nm">{CMD_NAMES.get(nc, nc)}</span><span class="st">{v['display_state'].replace('_', ' ')}</span></div>
            {queue_html}
            <div class="reason">{html.escape(decision['reason'])}</div>
            <div class="log">{rows_html or '<div class="row"><span class="n">---</span><span></span><span class="dim">No commands issued</span></div>'}</div></div>""")


def panel_plan() -> None:
    """Co-pilot header + active emergency plan + incident report download."""
    v = get_view()
    active_plan = None
    if v["incident_active"]:
        active_plan = v["plan"] or copilot.get_emergency_plan(v["plan_zone"], v["plan_status"],
                                                              v["plan_water"], v["plan_cells"])
    badge_mode = (active_plan or {}).get("engine_mode") or copilot.engine_status()["mode"]
    html_md(f'<div class="hdr"><span class="ttl">{icon("cpu")}AI Emergency Co-pilot</span>'
            f'{engine_badge(badge_mode)}</div>')
    if not active_plan:
        html_md(f"""<div class="standby" style="--acc:{C['safe']}"><span class="dot" style="margin-top:4px"></span>
            <div><div class="t">Standby</div>
            <div class="d">SOP Knowledge Base Indexed · <span class="mono">{len(kb.chunks)}</span> sections ready.
            An emergency plan loads automatically on SMOKE, FIRE or SAFETY HOLD.</div></div></div>""")
        return
    pl = active_plan
    sev = pl.get("severity", "HIGH")
    interlock = "" if pl.get("water_allowed", True) else (
        f'<div class="interlock">{icon("nowater", 16, "#FF7B72")}<div>'
        f'<div class="t">ELECTRICAL INTERLOCK — NO WATER</div>'
        f'<div class="d">Water spray is forbidden in this zone. Use CO2 / dry-chemical only.</div></div></div>')
    steps = "".join(f"<li>{html.escape(s)}</li>" for s in pl.get("evacuation_steps", []))
    exits = html.escape(" · ".join(pl.get("nearest_exits", [])) or "—")
    html_md(f"""<div class="micro" style="margin-top:4px">Active emergency plan</div>
        <div class="zonehd"><span class="sev" style="background:{SEVERITY_COLORS.get(sev, C['fire'])}">{sev}</span>
        <b>{html.escape(zone_label(pl.get('zone')) or 'General')}</b></div>
        {interlock}
        <div class="warnline">{icon('alert', 14)}<span>{html.escape(pl.get('safety_warning', ''))}</span></div>
        <div class="kv"><span class="k">{icon('exit', 12)} Exits</span><span>{exits}</span></div>
        <div class="micro">Response &amp; evacuation steps</div>
        <ol class="steps">{steps}</ol>
        <div class="qa-meta"><span class="dim mono" style="font-size:10px;margin-right:6px">SOURCES</span>
        {src_chips(pl.get('retrieved_sources', []))}</div>""")
    report = copilot.generate_incident_report(v["vision"], v["decision"], pl)
    st.download_button("Download Incident Report (.md)", data=report, key="dl_report",
                       file_name=f"incident_report_{pl.get('zone', 'mall')}_{time.strftime('%Y%m%d')}.md",
                       mime="text/markdown", use_container_width=True)


def panel_qa() -> None:
    """Ask Safety Co-pilot. Deliberately NOT polled: live refreshes never re-render the input box."""
    html_md(f'<div class="sep"></div><div class="hdr"><span class="ttl">{icon("help")}Ask Safety Co-pilot</span>'
            f'<span class="meta">SOP-GROUNDED</span></div>')
    with st.form("sop_qa_form", clear_on_submit=False, border=False):   # Enter or Ask submits
        question = st.text_input("Ask Safety Co-pilot", key="sop_question",
                                 placeholder=DEFAULT_QUESTION, label_visibility="collapsed")
        asked = st.form_submit_button("Ask", use_container_width=True)
    if asked:
        run_copilot_question(question.strip() or DEFAULT_QUESTION, get_view(refresh=LIVE)["copilot_ctx"])
    html_md('<div class="micro" style="margin:6px 0 4px 0">Quick questions</div>')
    for i, (label, full_q) in enumerate(QUICK_QUESTIONS.items()):
        if st.button(label, key=f"qq_{i}", help=full_q, use_container_width=True):
            run_copilot_question(full_q, get_view(refresh=LIVE)["copilot_ctx"])
    qa = st.session_state.get("copilot_last_qa")
    if qa:
        html_md(f"""<div class="qa-q">Q · <b>{html.escape(qa['question'])}</b></div>
            <div class="answer">{format_answer(qa['answer'])}</div>
            <div class="qa-meta">{src_chips(qa['sources']) or '<span class="dim mono" style="font-size:10.5px">NO SOP MATCH</span>'}
            <span class="dim mono" style="font-size:10px;margin-left:auto">{engine_label(qa['engine_mode'])}</span></div>""")


def panel_decision() -> None:
    v = get_view()
    decision = v["decision"]
    cluster = decision.get("fire_cluster_cells") or []
    standoff = decision.get("target_standoff_cell")
    html_md(f"""<div class="card">{section_header('Current decision', 'target')}
        <div class="kv"><span class="k">State</span><span class="mono">{v['display_state']}</span></div>
        <div class="kv"><span class="k">Zone</span><span>{v['zone_name'] or '—'}</span></div>
        <div class="kv"><span class="k">Cluster</span><span class="mono">{' '.join(rc(r, c) for r, c in cluster) or '—'}</span></div>
        <div class="kv"><span class="k">Standoff</span><span class="mono">{rc(*standoff) if standoff else '—'}</span></div>
        <div class="kv" style="margin-bottom:0"><span class="k">Path</span>
        <span class="mono">{max(len(decision.get('path') or []) - 1, 0)} STEPS</span></div></div>""")


# ================================================================ layout
# Polled panels refresh themselves every REFRESH_S seconds (Live Mode / Auto-run) without a
# full-script rerun; panel_qa is never polled so typing a question is never interrupted.
polled = st.fragment(run_every=REFRESH_S)
polled(panel_status)()
left, right = st.columns([2.3, 1], gap="medium")
with left:
    polled(panel_left)()
with right:
    with st.container(border=True):
        polled(panel_plan)()
        st.fragment(panel_qa)()
    polled(panel_decision)()
