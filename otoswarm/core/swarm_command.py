"""Natural-language swarm command parser.

DroneSwarmGPT-inspired. Parse free-text → control state mutations.

Commands supported:
  "form heart" / "make star" / "shape:circle"
  "spell hello"
  "follow target" / "chase d4"
  "stop" / "pause"
  "go to (5, 3, 5)" / "fly to 5 3 5"
  "rtl" / "return"
  "speed 3" / "faster" / "slower"
  "separation 2.5" / "gap 3"
  "patrol circle" / "target patrol figure8"
  "encircle" / "trail"
  "tighter" / "looser"
"""
from __future__ import annotations
import re


SHAPES = {"circle", "triangle", "square", "star", "cross", "arrow", "heart", "line"}
FORMATIONS = {"trailing_diamond", "v", "line", "encircle"}
PATROLS = {"circle", "figure8", "line", "square", "hover"}


def parse_command(cmd: str) -> dict:
    """Parse text → dict of control_state updates."""
    s = cmd.lower().strip()
    if not s:
        return {}
    out: dict = {}

    # --- shape ---
    m = re.match(r"^(?:form|make|do)\s+(?:a\s+)?(\w+)$", s)
    if m and m.group(1) in SHAPES:
        out["formation"] = f"shape:{m.group(1)}"
        return out

    # --- spell ---
    m = re.match(r"^spell\s+(.+)$", s)
    if m:
        word = re.sub(r"[^a-z0-9 ]", "", m.group(1)).upper().strip()
        if word:
            out["formation"] = f"text:{word}"
            return out

    # --- text/word direct ---
    m = re.match(r"^(?:type|write|display)\s+(.+)$", s)
    if m:
        word = re.sub(r"[^a-z0-9 ]", "", m.group(1)).upper().strip()
        if word:
            out["formation"] = f"text:{word}"
            return out

    # --- pause / stop ---
    if s in ("stop", "pause", "halt", "freeze"):
        out["paused"] = True
        return out
    if s in ("resume", "go", "start", "continue"):
        out["paused"] = False
        return out

    # --- RTL ---
    if s in ("rtl", "return", "home", "land"):
        out["formation"] = "line"
        out["manual_goal"] = [0.0, 0.0, 5.0]
        return out

    # --- goal: "go to X Y Z" ---
    m = re.match(r"^(?:go\s+to|fly\s+to|move\s+to|goto)\s*\(?\s*(-?[\d.]+)[,\s]+(-?[\d.]+)(?:[,\s]+(-?[\d.]+))?\)?$", s)
    if m:
        x = float(m.group(1)); y = float(m.group(2))
        z = float(m.group(3)) if m.group(3) else 5.0
        out["manual_goal"] = [x, y, z]
        return out

    # --- speed ---
    m = re.match(r"^speed\s+([\d.]+)$", s)
    if m:
        out["max_vel_mps"] = float(m.group(1))
        return out
    if s in ("faster", "speed up"):
        out["max_vel_mps"] = 5.0
        return out
    if s in ("slower", "slow down", "slow"):
        out["max_vel_mps"] = 2.0
        return out

    # --- separation ---
    m = re.match(r"^(?:sep|separation|gap|spacing)\s+([\d.]+)$", s)
    if m:
        out["min_separation_m"] = float(m.group(1))
        return out
    if s in ("tighter", "tight", "close"):
        out["min_separation_m"] = 1.2
        return out
    if s in ("looser", "loose", "spread"):
        out["min_separation_m"] = 3.0
        return out

    # --- patrol ---
    m = re.match(r"^(?:target\s+)?patrol\s+(\w+)$", s)
    if m and m.group(1) in PATROLS:
        out["patrol"] = m.group(1)
        return out

    # --- formation by name ---
    if s in FORMATIONS:
        out["formation"] = s
        return out
    m = re.match(r"^(?:form|formation)\s+(\w+)$", s)
    if m and m.group(1) in FORMATIONS:
        out["formation"] = m.group(1)
        return out

    # --- "follow target" / "chase" ---
    if s in ("follow target", "chase", "follow", "chase target", "pursue"):
        out["manual_goal"] = None
        out["formation"] = "encircle"
        return out

    # --- auto tune triggers ---
    if s in ("auto", "auto tune", "auto-tune", "optimal"):
        out["__auto_tune__"] = True
        return out

    # Unrecognized
    out["__error__"] = f"unknown command: {cmd}"
    return out


HELP_TEXT = """Commands:
  form <shape>           e.g. "form heart", "make star"
  spell <word>           e.g. "spell HELLO"
  go to X Y Z            e.g. "go to 5 3 5"
  speed <n>              e.g. "speed 3"
  sep <n>                e.g. "sep 2.5"
  patrol <name>          e.g. "patrol circle"
  encircle / v / line    formation by name
  stop / pause           halt all drones
  resume / go            unpause
  rtl / return           return to origin
  faster / slower        preset speed
  tighter / looser       preset separation
  auto                   auto-tune scenario
"""
