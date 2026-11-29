#!/usr/bin/env python3
"""
IR wall sensor distance test (for Table 5-9).

You place the robot at each marked distance from the surface (measure from the
sensor face to the surface with a ruler), press Enter, and the script reads the
sensor 25 times and takes the majority vote.

Usage:
    python3 ir_distance_test.py white              # all four sensors, white wall
    python3 ir_distance_test.py dark               # all four sensors, black card / glossy surface
    python3 ir_distance_test.py dark FRONT_L       # one sensor only

Do not touch the potentiometers between runs.
"""
import csv
import glob
import sys
import time

import gpiod
from gpiod.line import Bias, Direction, Value

# >>> Copy these pin numbers from the IR test script that produced Figure 5-9 <<<
PINS = {"FRONT_L": 17, "FRONT_R": 27, "LEFT": 22, "RIGHT": 23}
ACTIVE_LOW = True                      # FC-51 pulls its output LOW when it sees an object
DISTANCES_CM = [3, 5, 7, 10, 14, 20]   # change if you want finer steps
SAMPLES = 25

surface = sys.argv[1] if len(sys.argv) > 1 else "white"
names = sys.argv[2:] or list(PINS)
for n in names:
    if n not in PINS:
        sys.exit(f"Unknown sensor {n}. Choose from {list(PINS)}")


def find_chip():
    """Pi 5: the header GPIOs are on the RP1 chip, not always gpiochip0."""
    for path in sorted(glob.glob("/dev/gpiochip*")):
        try:
            with gpiod.Chip(path) as chip:
                if "rp1" in chip.get_info().label.lower():
                    return path
        except Exception:
            pass
    return "/dev/gpiochip0"


chip_path = find_chip()
print(f"Using {chip_path}")
settings = gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.PULL_UP)
req = gpiod.request_lines(
    chip_path,
    consumer="ir-distance-test",
    config={pin: settings for pin in PINS.values()},
)


def sees_object(pin):
    hits = 0
    for _ in range(SAMPLES):
        raw = req.get_value(pin)
        on = (raw == Value.INACTIVE) if ACTIVE_LOW else (raw == Value.ACTIVE)
        hits += 1 if on else 0
        time.sleep(0.01)
    return hits > SAMPLES // 2


results = {}
try:
    for name in names:
        print(f"\n=== {name} on {surface} surface ===")
        results[name] = {}
        for d in DISTANCES_CM:
            input(f"  Put the {name} face {d} cm from the surface, press Enter: ")
            seen = sees_object(PINS[name])
            results[name][d] = seen
            print(f"    {d:>2} cm -> {'DETECTED' if seen else 'not detected'}")
finally:
    req.release()

print("\nSummary (detection must be unbroken from the closest distance):")
rows = []
for name in names:
    last_ok = None
    first_lost = None
    for d in DISTANCES_CM:
        if results[name][d]:
            last_ok = d
        else:
            first_lost = d
            break
    if last_ok is None:
        text = "no detection at the closest distance"
    elif first_lost is None:
        text = f"detected out to at least {last_ok} cm"
    else:
        text = f"detects at {last_ok} cm, lost by {first_lost} cm  (report as {last_ok}-{first_lost} cm)"
    print(f"  {name}: {text}")
    rows.append([name, surface] + ["1" if results[name][d] else "0" for d in DISTANCES_CM] + [text])

fname = f"ir_test_{surface}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
with open(fname, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["sensor", "surface"] + [f"{d}cm" for d in DISTANCES_CM] + ["summary"])
    w.writerows(rows)
print(f"\nSaved {fname}")