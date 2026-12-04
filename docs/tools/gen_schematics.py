#!/usr/bin/env python3
"""Generates the wiring schematics, the pin tables and the Wokwi diagrams.

Everything is drawn from docs/tools/wiring.json, so the pictures, the tables
and the simulator projects cannot drift apart:

    python3 docs/tools/gen_schematics.py          # write all outputs
    python3 docs/tools/gen_schematics.py --check  # fail if any output is stale

Outputs:
    docs/schematic-mega.svg, docs/schematic-uno.svg   block-level schematics
    docs/layout-top-view.svg                          where the parts sit
    README.md, docs/wiring.md                         pin tables between the
                                                      GENERATED markers
    sim/wokwi/*/diagram.json                          Wokwi projects

Only the Python standard library is used.
"""
import json
import os
import re
import sys
from html import escape

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WIRING = os.path.join(ROOT, "docs", "tools", "wiring.json")

# Wire colour by function.
KINDS = {
    "pwm":         ("#e65100", "PWM output"),
    "digital-out": ("#1565c0", "digital output"),
    "digital-in":  ("#2e7d32", "digital input (interrupt)"),
    "analog":      ("#6a1b9a", "analog input"),
    "i2c":         ("#00838f", "I2C (software)"),
    "bus":         ("#546e7a", "parallel display bus"),
    "serial":      ("#795548", "serial"),
}
POWER = {"5V": "#c62828", "3.3V": "#ad1457", "VBAT": "#c62828", "GND": "#212121"}

FONT = "font-family='Helvetica, Arial, sans-serif'"
ROW = 26          # height of one pin row
HEADER = 46       # module header: name and evidence line
GAP = 18          # vertical gap between modules
MODULE_W = 300
LEFT_X = 40
BOARD_X = 580
BOARD_W = 280
RIGHT_X = BOARD_X + BOARD_W + (BOARD_X - LEFT_X - MODULE_W)
WIDTH = RIGHT_X + MODULE_W + 40
TOP = 86


def load():
    with open(WIRING, encoding="utf-8") as f:
        return json.load(f)


# --------------------------------------------------------------------------
# Schematics
# --------------------------------------------------------------------------

def text(x, y, s, size=13, anchor="start", fill="#111", weight="normal", style="normal"):
    return (f"<text x='{x}' y='{y}' font-size='{size}' text-anchor='{anchor}' "
            f"fill='{fill}' font-weight='{weight}' font-style='{style}' {FONT}>"
            f"{escape(s)}</text>")


def tag(x, y, label, color, anchor):
    """A small power flag next to a pin."""
    w = 8 * len(label) + 12
    x0 = x if anchor == "start" else x - w
    return (f"<rect x='{x0}' y='{y - 9}' width='{w}' height='18' rx='4' fill='{color}'/>"
            + text(x0 + w / 2, y + 4.5, label, 12, "middle", "#fff", "bold"))


def draw_side(modules, side, board_rows):
    """Draws one column of modules. Returns (svg parts, bottom y)."""
    out = []
    y = TOP
    box_x = LEFT_X if side == "left" else RIGHT_X
    # The edge of the module that faces the board, and the board edge.
    pin_x = box_x + MODULE_W if side == "left" else box_x
    board_edge = BOARD_X if side == "left" else BOARD_X + BOARD_W
    out_dir = 1 if side == "left" else -1
    for m in modules:
        h = HEADER + ROW * len(m["pins"]) + 8
        out.append(f"<rect x='{box_x}' y='{y}' width='{MODULE_W}' height='{h}' rx='8' "
                   f"fill='#fafafa' stroke='#37474f' stroke-width='1.5'/>")
        out.append(f"<rect x='{box_x}' y='{y}' width='{MODULE_W}' height='{HEADER}' rx='8' fill='#eceff1'/>")
        out.append(text(box_x + 12, y + 19, m["name"], 14, weight="bold"))
        out.append(text(box_x + 12, y + 36, m["evidence"], 11, fill="#546e7a", style="italic"))
        for i, p in enumerate(m["pins"]):
            py = y + HEADER + ROW * i + ROW / 2 + 2
            label_x = pin_x - 10 * out_dir
            anchor = "end" if side == "left" else "start"
            out.append(text(label_x, py + 4.5, p["pin"], 13, anchor))
            out.append(f"<circle cx='{pin_x}' cy='{py}' r='3.5' fill='#37474f'/>")
            if "board" in p:
                color = KINDS[p["kind"]][0]
                out.append(f"<line x1='{pin_x}' y1='{py}' x2='{board_edge}' y2='{py}' "
                           f"stroke='{color}' stroke-width='2.5'/>")
                mid = (pin_x + board_edge) / 2
                note = p.get("note", "")
                if "Ω" in note and "to GND" not in note:
                    # Series resistor drawn on the wire.
                    out.append(f"<rect x='{mid - 16}' y='{py - 6}' width='32' height='12' "
                               f"fill='#fff' stroke='{color}' stroke-width='2'/>")
                if note:
                    out.append(text(mid, py - 9, note, 10.5, "middle", "#455a64"))
                board_rows.append((side, py, p["board"], color))
            elif "power" in p:
                stub = pin_x + 26 * out_dir
                color = POWER[p["power"]]
                out.append(f"<line x1='{pin_x}' y1='{py}' x2='{stub}' y2='{py}' stroke='{color}' stroke-width='2'/>")
                out.append(tag(stub, py, p["power"], color, "start" if side == "left" else "end"))
            elif "to" in p:
                stub = pin_x + 26 * out_dir
                out.append(f"<line x1='{pin_x}' y1='{py}' x2='{stub}' y2='{py}' stroke='#78909c' "
                           f"stroke-width='2' stroke-dasharray='5 3'/>")
                out.append(text(stub + 6 * out_dir, py + 4.5, p["to"], 12,
                                "start" if side == "left" else "end", "#37474f", style="italic"))
        y += h + GAP
    return out, y - GAP


def schematic(board):
    rows = []
    left, left_bottom = draw_side(board["left"], "left", rows)
    right, right_bottom = draw_side(board["right"], "right", rows)
    bottom = max(left_bottom, right_bottom)
    out = []
    out.append(text(LEFT_X, 36, board["title"], 22, weight="bold"))
    out.append(text(LEFT_X, 60, "Block-level wiring of the firmware in this repository.", 13, fill="#455a64"))
    # Board
    out.append(f"<rect x='{BOARD_X}' y='{TOP}' width='{BOARD_W}' height='{bottom - TOP}' rx='10' "
               f"fill='#e3f2fd' stroke='#0d47a1' stroke-width='2'/>")
    out.append(text(BOARD_X + BOARD_W / 2, TOP + 26, board["board"], 16, "middle", "#0d47a1", "bold"))
    out += left + right
    for side, py, pin, color in rows:
        if side == "left":
            out.append(f"<circle cx='{BOARD_X}' cy='{py}' r='4' fill='{color}'/>")
            out.append(text(BOARD_X + 10, py + 4.5, pin, 13, weight="bold"))
        else:
            out.append(f"<circle cx='{BOARD_X + BOARD_W}' cy='{py}' r='4' fill='{color}'/>")
            out.append(text(BOARD_X + BOARD_W - 10, py + 4.5, pin, 13, "end", weight="bold"))
    # Legend and notes
    y = bottom + 40
    out.append(text(LEFT_X, y, "Wire colours", 13, weight="bold"))
    x = LEFT_X + 100
    used = [k for k in KINDS if any(
        p.get("kind") == k for side in ("left", "right") for m in board[side] for p in m["pins"])]
    for k in used:
        color, label = KINDS[k]
        out.append(f"<line x1='{x}' y1='{y - 4}' x2='{x + 30}' y2='{y - 4}' stroke='{color}' stroke-width='3'/>")
        out.append(text(x + 36, y, label, 12))
        x += 50 + 7 * len(label)
    out.append(tag(x, y - 4, "5V", POWER["5V"], "start"))
    out.append(tag(x + 34, y - 4, "GND", POWER["GND"], "start"))
    out.append(text(x + 78, y, "power flags: join all pins with the same flag", 12))
    y += 28
    for note in board["notes"]:
        out.append(text(LEFT_X, y, "• " + note, 12.5, fill="#263238"))
        y += 20
    height = y + 10
    return svg(WIDTH, height, out)


def svg(width, height, parts):
    return (f"<svg xmlns='http://www.w3.org/2000/svg' width='{width}' height='{int(height)}' "
            f"viewBox='0 0 {width} {int(height)}'>\n"
            f"<rect width='100%' height='100%' fill='#ffffff'/>\n"
            + "\n".join(parts) + "\n</svg>\n")


# --------------------------------------------------------------------------
# Top view: where the parts sit on the car
# --------------------------------------------------------------------------

def top_view():
    out = []
    W, H = 900, 860
    out.append(text(40, 36, "Where the parts sit on the car (top view)", 22, weight="bold"))
    out.append(text(40, 60, "Drawn from the 2022 photos. Not to scale.", 13, fill="#455a64"))
    cx, top, cw, ch = 300, 160, 300, 600   # chassis
    out.append(f"<rect x='{cx}' y='{top}' width='{cw}' height='{ch}' rx='46' fill='#f3e5ab' stroke='#8d6e63' stroke-width='2'/>")
    for wy in (top + 90, top + ch - 190):
        for wx in (cx - 34, cx + cw + 4):
            out.append(f"<rect x='{wx}' y='{wy}' width='30' height='100' rx='8' fill='#263238'/>")
    out.append(text(cx + cw / 2, top - 58, "FRONT", 13, "middle", "#8d6e63", "bold"))
    out.append(text(cx + cw / 2, top + ch + 68, "REAR", 13, "middle", "#8d6e63", "bold"))

    def part(x, y, w, h, label, seen=True, fill="#e3f2fd", sub=None):
        dash = "" if seen else " stroke-dasharray='6 4'"
        out.append(f"<rect x='{x}' y='{y}' width='{w}' height='{h}' rx='5' fill='{fill}' "
                   f"stroke='#37474f' stroke-width='1.5'{dash}/>")
        lines = label.split("\n")
        ty = y + h / 2 + 4 - 7 * (len(lines) - 1)
        for i, line in enumerate(lines):
            out.append(text(x + w / 2, ty + 14 * i, line, 11.5, "middle"))
        if sub:
            out.append(text(x + w / 2, y + h + 13, sub, 10, "middle", "#546e7a", style="italic"))

    def beam(x, y, dx, dy):
        # A small fan showing which way an ultrasonic sensor looks.
        px, py = -dy, dx
        out.append(f"<polygon points='{x},{y} {x + 46 * dx + 20 * px},{y + 46 * dy + 20 * py} "
                   f"{x + 46 * dx - 20 * px},{y + 46 * dy - 20 * py}' fill='#2e7d32' fill-opacity='0.18'/>")

    beam(cx + cw / 2, top + 4, 0, -1)
    beam(cx + cw / 2, top + ch - 4, 0, 1)
    beam(cx + 4, top + 300, -1, 0)
    beam(cx + cw - 4, top + 70, 1, 0)
    part(cx + 95, top + 6, 110, 30, "HC-SR04 front", fill="#e8f5e9")
    part(cx + 95, top + ch - 36, 110, 30, "HC-SR04 rear", seen=False, fill="#e8f5e9")
    part(cx + 6, top + 255, 34, 90, "HC-\nSR04\nleft", seen=False, fill="#e8f5e9")
    part(cx + cw - 40, top + 30, 34, 90, "HC-\nSR04\nright", fill="#e8f5e9")
    part(cx + 20, top + 10, 62, 44, "SG90\nwiper", fill="#fff3e0")
    part(cx + 60, top + 66, 180, 96, "TFT touch screen\n(radio: play, stop, -, +)")
    part(cx + 60, top + 172, 180, 44, "Arduino Uno", fill="#e1f5fe")
    part(cx + 100, top + 232, 150, 72, "breadboard with\n7-segment display", fill="#ffebee")
    part(cx + 48, top + 316, 96, 84, "L298N\nmotor driver", fill="#ffcdd2")
    part(cx + 48, top + 406, 96, 36, "9 V battery", fill="#eeeeee")
    part(cx + 100, top + 452, 150, 100, "Arduino Mega 2560", fill="#e1f5fe")
    part(cx + 10, top + 470, 80, 70, "raindrop\nsensor", fill="#ede7f6")
    part(cx + 156, top + 316, 96, 44, "FM radio\nmodule", seen=False, fill="#e0f2f1")
    part(cx + 156, top + 366, 96, 36, "amplifier", seen=False, fill="#e0f2f1")
    part(cx + 156, top + 408, 96, 36, "speaker", seen=False, fill="#e0f2f1")
    out.append(f"<circle cx='{cx + cw - 30}' cy='{top + 250}' r='9' fill='#b0bec5' stroke='#37474f' stroke-width='1.5'/>")
    out.append(text(cx + cw + 46, top + 254, "telescopic antenna", 11.5))
    out.append(f"<line x1='{cx + cw - 20}' y1='{top + 250}' x2='{cx + cw + 42}' y2='{top + 250}' stroke='#78909c'/>")
    part(700, top + 300, 150, 44, "water level sensor\n(fuel)", seen=False, fill="#ede7f6",
         sub="on a lead, dipped in a cup")
    part(700, top + 400, 150, 44, "battery pack\n(VBAT)", fill="#eeeeee", sub="blue pack beside the car; motor supply")
    # Legend
    lx, ly = 40, 150
    out.append(f"<rect x='{lx}' y='{ly}' width='28' height='18' rx='4' fill='#fff' stroke='#37474f' stroke-width='1.5'/>")
    out.append(text(lx + 36, ly + 13, "seen in the photos", 12))
    out.append(f"<rect x='{lx}' y='{ly + 28}' width='28' height='18' rx='4' fill='#fff' stroke='#37474f' "
               f"stroke-width='1.5' stroke-dasharray='6 4'/>")
    out.append(text(lx + 36, ly + 41, "not visible in the", 12))
    out.append(text(lx + 36, ly + 56, "photos; position", 12))
    out.append(text(lx + 36, ly + 71, "approximate", 12))
    out.append(f"<polygon points='{lx},{ly + 100} {lx + 28},{ly + 90} {lx + 28},{ly + 110}' fill='#2e7d32' fill-opacity='0.3'/>")
    out.append(text(lx + 36, ly + 104, "direction a sensor looks", 12))
    return svg(W, H, out)


# --------------------------------------------------------------------------
# Pin tables (Markdown)
# --------------------------------------------------------------------------

def pin_sort_key(pin):
    m = re.match(r"([AD])(\d+)$", pin)
    return (2, 0) if not m else (0 if m.group(1) == "D" else 1, int(m.group(2)))


def pin_table(board):
    rows = []
    for side in ("left", "right"):
        for m in board[side]:
            for p in m["pins"]:
                if "board" not in p:
                    continue
                what = f"{m['name']}: {p['pin']}"
                const = f"`{p['config']}`" if "config" in p else "fixed by the display library"
                if p["board"] == "USB":
                    const = "`SERIAL_BAUD`"
                rows.append((pin_sort_key(p["board"]), p["board"], what, const, p.get("note", "")))
    rows.sort()
    lines = ["| Pin | Connected to | Constant in `config.h` | Note |", "| --- | --- | --- | --- |"]
    lines += [f"| {pin} | {what} | {const} | {note} |" for _, pin, what, const, note in rows]
    return "\n".join(lines)


def replace_block(content, name, body):
    begin, end = f"<!-- BEGIN GENERATED: {name} -->", f"<!-- END GENERATED: {name} -->"
    if begin not in content or end not in content:
        raise SystemExit(f"marker {name} not found")
    head, rest = content.split(begin, 1)
    _, tail = rest.split(end, 1)
    return f"{head}{begin}\n{body}\n{end}{tail}"


# --------------------------------------------------------------------------
# Wokwi diagrams
# --------------------------------------------------------------------------

def wokwi_pin(board_id, pin):
    return f"{board_id}:{pin[1:] if pin.startswith('D') else pin}"


def wokwi_mega(board):
    parts = [
        {"type": "wokwi-arduino-mega", "id": "mega", "top": 0, "left": 0, "attrs": {}},
        {"type": "wokwi-hc-sr04", "id": "sonarFront", "top": -260, "left": -40, "attrs": {"distance": "150"}},
        {"type": "wokwi-hc-sr04", "id": "sonarRear", "top": -260, "left": 160, "attrs": {"distance": "150"}},
        {"type": "wokwi-hc-sr04", "id": "sonarLeft", "top": -260, "left": 360, "attrs": {"distance": "150"}},
        {"type": "wokwi-hc-sr04", "id": "sonarRight", "top": -260, "left": 560, "attrs": {"distance": "15"}},
        {"type": "wokwi-servo", "id": "servo", "top": 260, "left": -40, "attrs": {}},
        {"type": "wokwi-potentiometer", "id": "potRain", "top": 260, "left": 200, "attrs": {"value": "1000"}},
        {"type": "wokwi-potentiometer", "id": "potWater", "top": 260, "left": 320, "attrs": {"value": "400"}},
        {"type": "wokwi-7segment", "id": "sevseg", "top": 250, "left": 460, "attrs": {"common": "cathode"}},
        {"type": "wokwi-logic-analyzer", "id": "logic", "top": 60, "left": 520,
         "attrs": {"channelNames": "ENA,ENB,IN1,IN2,IN3,IN4,SERVO,TRIG_FRONT"}},
    ]
    leds = [("ledEna", "orange"), ("ledIn1", "blue"), ("ledIn2", "blue"),
            ("ledIn3", "blue"), ("ledIn4", "blue"), ("ledEnb", "orange")]
    for i, (led, color) in enumerate(leds):
        parts.append({"type": "wokwi-led", "id": led, "top": -110, "left": 440 + 40 * i,
                      "attrs": {"color": color, "label": led[3:].upper()}})
    conns = []
    signal = {}
    for side in ("left", "right"):
        for m in board[side]:
            for p in m["pins"]:
                if "wokwi" in p:
                    conns.append([wokwi_pin("mega", p["board"]), p["wokwi"], KINDS[p["kind"]][0], []])
                    signal[p["config"]] = wokwi_pin("mega", p["board"])
    for s in ("sonarFront", "sonarRear", "sonarLeft", "sonarRight"):
        conns.append([f"{s}:VCC", "mega:5V", "red", []])
        conns.append([f"{s}:GND", "mega:GND.1", "black", []])
    conns.append(["servo:V+", "mega:5V", "red", []])
    conns.append(["servo:GND", "mega:GND.2", "black", []])
    for pot in ("potRain", "potWater"):
        conns.append([f"{pot}:VCC", "mega:5V", "red", []])
        conns.append([f"{pot}:GND", "mega:GND.2", "black", []])
    conns.append(["sevseg:COM", "mega:GND.3", "black", []])
    for led, _ in leds:
        conns.append([f"{led}:C", "mega:GND.1", "black", []])
    channels = ["PIN_MOTOR_ENA", "PIN_MOTOR_ENB", "PIN_MOTOR_IN1", "PIN_MOTOR_IN2",
                "PIN_MOTOR_IN3", "PIN_MOTOR_IN4", "PIN_WIPER_SERVO", "PIN_SONAR_TRIG_FRONT"]
    for i, name in enumerate(channels):
        conns.append([signal[name], f"logic:D{i}", "gray", []])
    conns.append(["logic:GND", "mega:GND.3", "black", []])
    return {"version": 1, "author": "RTOS auto-parking car", "editor": "wokwi",
            "parts": parts, "connections": conns}


def wokwi_uno(sim):
    parts = [
        {"type": "wokwi-arduino-uno", "id": "uno", "top": 0, "left": 0, "attrs": {}},
        {"type": "wokwi-ili9341", "id": "lcd", "top": -420, "left": 20, "attrs": {}},
        {"type": "wokwi-logic-analyzer", "id": "logic", "top": 20, "left": 360,
         "attrs": {"channelNames": "SDA,SCL,D2,D3,D4,D5,D6,D7"}},
    ]
    buttons = [("btnPlay", "play", "1"), ("btnStop", "stop", "2"), ("btnDown", "-", "3"), ("btnUp", "+", "4")]
    for i, (bid, label, key) in enumerate(buttons):
        parts.append({"type": "wokwi-pushbutton", "id": bid, "top": 240, "left": 20 + 90 * i,
                      "attrs": {"color": "blue", "label": label, "key": key}})
    conns = [[wokwi_pin("uno", p["board"]), p["wokwi"], "green", []] for p in sim["pins"]]
    conns += [
        ["lcd:MISO", "uno:12", "green", []],
        ["lcd:VCC", "uno:5V", "red", []],
        ["lcd:LED", "uno:5V", "red", []],
        ["lcd:GND", "uno:GND.1", "black", []],
        ["logic:GND", "uno:GND.2", "black", []],
    ]
    for bid, _, _ in buttons:
        conns.append([f"{bid}:2.l", "uno:GND.3", "black", []])
    return {"version": 1, "author": "RTOS auto-parking car", "editor": "wokwi",
            "parts": parts, "connections": conns}


# --------------------------------------------------------------------------

def outputs():
    """Returns {relative path: content} for every generated file."""
    w = load()
    out = {
        "docs/schematic-mega.svg": schematic(w["mega"]),
        "docs/schematic-uno.svg": schematic(w["uno"]),
        "docs/layout-top-view.svg": top_view(),
        "sim/wokwi/mega_vehicle/diagram.json": json.dumps(wokwi_mega(w["mega"]), indent=2) + "\n",
        "sim/wokwi/uno_infotainment/diagram.json": json.dumps(wokwi_uno(w["uno_wokwi"]), indent=2) + "\n",
    }
    for path in ("README.md", "docs/wiring.md"):
        with open(os.path.join(ROOT, path), encoding="utf-8") as f:
            content = f.read()
        content = replace_block(content, "pins-mega", pin_table(w["mega"]))
        content = replace_block(content, "pins-uno", pin_table(w["uno"]))
        out[path] = content
    return out


def main():
    check = "--check" in sys.argv
    stale = []
    for path, content in outputs().items():
        full = os.path.join(ROOT, path)
        current = None
        if os.path.exists(full):
            with open(full, encoding="utf-8") as f:
                current = f.read()
        if current == content:
            continue
        if check:
            stale.append(path)
        else:
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "w", encoding="utf-8") as f:
                f.write(content)
            print("wrote", path)
    if stale:
        print("out of date (run docs/tools/gen_schematics.py):", ", ".join(stale))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
