#!/usr/bin/env python3
"""Checks that the pin map is the same everywhere.

Fails (exit code 1) if any of these disagree:

  - docs/tools/wiring.json and the PIN_ constants in each sketch's config.h
  - the generated schematics, pin tables and Wokwi diagrams and wiring.json
  - a board pin used for two different things

Run from anywhere:  python3 docs/tools/check_pins.py
It is also run by `make test` in firmware/tests.
"""
import json
import os
import re
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_schematics as gen  # noqa: E402

ROOT = gen.ROOT
errors = []


def parse_config(path, wokwi_sim):
    """Returns {constant: 'D5' | 'A0'} for the PIN_ constants in a config.h.

    Follows the one `#ifndef WOKWI_SIM / #else / #endif` block: wokwi_sim
    selects which branch counts.
    """
    pins = {}
    branch = None  # None: outside, True: real hardware branch, False: sim branch
    with open(os.path.join(ROOT, path), encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if s.startswith("#ifndef WOKWI_SIM"):
                branch = True
            elif s.startswith("#else") and branch is not None:
                branch = False
            elif s.startswith("#endif") and branch is not None:
                branch = None
            if branch is not None and branch == wokwi_sim:
                continue
            m = re.match(r"const uint8_t (PIN_\w+) = (A?\d+);", s)
            if m:
                value = m.group(2)
                pins[m.group(1)] = value if value.startswith("A") else "D" + value
            m = re.match(r"const uint8_t (PIN_\w+)\[\d*\] = \{([^}]*)\};", s)
            if m and re.fullmatch(r"[\dA,\s]+", m.group(2)):
                for i, value in enumerate(v.strip() for v in m.group(2).split(",")):
                    pins[f"{m.group(1)}[{i}]"] = value if value.startswith("A") else "D" + value
    return pins


def check_board(name, board):
    config = parse_config(board["config"], wokwi_sim=False)
    listed = {}
    used = {}
    for side in ("left", "right"):
        for m in board[side]:
            for p in m["pins"]:
                if "board" not in p or p["board"] == "USB":
                    continue
                where = f"{name}: {m['name']} {p['pin']}"
                if p["board"] in used:
                    errors.append(f"{where}: {p['board']} is already used by {used[p['board']]}")
                used[p["board"]] = where
                if "config" in p:
                    listed[p["config"]] = p["board"]
                    actual = config.get(p["config"])
                    if actual is None:
                        errors.append(f"{where}: {p['config']} is not in {board['config']}")
                    elif actual != p["board"]:
                        errors.append(f"{where}: wiring.json says {p['board']}, "
                                      f"{board['config']} says {p['config']} = {actual}")
    for const, pin in config.items():
        if "[" in const:
            continue  # array elements repeat scalar constants
        if const not in listed:
            errors.append(f"{name}: {const} = {pin} in {board['config']} is missing from wiring.json")
    return len(listed)


def check_wokwi_variant(sim):
    config = parse_config(sim["config"], wokwi_sim=True)
    for p in sim["pins"]:
        if "config" in p and config.get(p["config"]) != p["board"]:
            errors.append(f"uno (Wokwi build): wiring.json says {p['config']} = {p['board']}, "
                          f"config.h says {config.get(p['config'])}")


def check_diagram(path, board_id, expected):
    """Every expected (board pin, part pin) pair must be wired in the diagram."""
    with open(os.path.join(ROOT, path), encoding="utf-8") as f:
        diagram = json.load(f)
    ids = [p["id"] for p in diagram["parts"]]
    if len(ids) != len(set(ids)):
        errors.append(f"{path}: duplicate part ids")
    wired = {frozenset(c[:2]) for c in diagram["connections"]}
    for c in diagram["connections"]:
        if len(c) != 4:
            errors.append(f"{path}: connection {c} must have four items")
        for end in c[:2]:
            if end.split(":")[0] not in ids:
                errors.append(f"{path}: {end} refers to a part that does not exist")
    for pin, part in expected:
        if frozenset((gen.wokwi_pin(board_id, pin), part)) not in wired:
            errors.append(f"{path}: {pin} is not wired to {part}")


def main():
    wiring = gen.load()
    count = check_board("mega", wiring["mega"]) + check_board("uno", wiring["uno"])
    check_wokwi_variant(wiring["uno_wokwi"])
    check_diagram("sim/wokwi/mega_vehicle/diagram.json", "mega",
                  [(p["board"], p["wokwi"]) for side in ("left", "right")
                   for m in wiring["mega"][side] for p in m["pins"] if "wokwi" in p])
    check_diagram("sim/wokwi/uno_infotainment/diagram.json", "uno",
                  [(p["board"], p["wokwi"]) for p in wiring["uno_wokwi"]["pins"]])
    stale = [path for path, content in gen.outputs().items()
             if not os.path.exists(os.path.join(ROOT, path))
             or open(os.path.join(ROOT, path), encoding="utf-8").read() != content]
    for path in stale:
        errors.append(f"{path} is out of date: run python3 docs/tools/gen_schematics.py")
    if errors:
        print("PIN MAP CHECK FAILED")
        for e in errors:
            print("  -", e)
        return 1
    print(f"pin map check: {count} pin constants agree in config.h, wiring.json, "
          "the pin tables, the schematics and the Wokwi diagrams")
    return 0


if __name__ == "__main__":
    sys.exit(main())
