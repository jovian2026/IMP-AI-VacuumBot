#!/usr/bin/env python3
"""
Floor classifier -> blower, on its own (no SLAM, no driving).

1. Upload suction_uno.ino to the Uno (blower PWM wire on pin 11).
2. python3 floor_blower_test.py
3. Show the camera a floor (or a phone photo of one). The blower level follows the floor once it is stable:
       marble -> low 30 %    wood / concrete -> medium 65 %    carpet -> high 90 %   (edit DUTY in floor_suction.py)

The blower starts OFF. Press Enter to switch it ON / OFF. Type q then Enter to quit (blower off).
"""
import sys
import threading
import time
from pathlib import Path

import serial

from floor_suction import CONF_MIN, DUTY, LABELS, FloorSuction

PREVIEW = "--nopreview" not in sys.argv     # live window of what the camera sees (needs the Pi desktop)
if PREVIEW:
    import cv2
    import numpy as np

UNO_PORT = "/dev/ttyACM0"
REFRESH_S = 1.0          # the Uno switches the blower off if it hears nothing for 3 s

ser = serial.Serial(UNO_PORT, 115200, timeout=0.05)
time.sleep(2)            # the Uno resets when the port opens
ser.reset_input_buffer()
floor = FloorSuction().start()

blower_on = True
quit_now = False


def draw_preview(s, d):
    """Camera crop (what the model sees) + the 4 class probabilities + the decision."""
    img = floor.frame
    if img is None or floor.probs is None:
        return
    img = cv2.resize(img, (480, 480))
    panel = np.zeros((480, 260, 3), np.uint8)
    for i, name in enumerate(LABELS):
        p = float(floor.probs[i])
        y = 30 + i * 38
        top = (p == float(floor.probs.max()))
        cv2.rectangle(panel, (10, y), (10 + int(p * 150), y + 20), (0, 200, 0) if top else (120, 120, 120), -1)
        cv2.putText(panel, f"{name} {p:.2f}", (10, y + 36), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.line(panel, (10 + int(CONF_MIN * 150), 20), (10 + int(CONF_MIN * 150), 190), (0, 0, 255), 1)   # 0.80 line
    for j, t in enumerate([f"stable: {s['stable']}", f"level: {s['level']}",
                           f"blower: {'ON' if blower_on else 'OFF'} {d} %",
                           "Enter/space = blower", "s = save photo", "q = quit"]):
        cv2.putText(panel, t, (10, 230 + j * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255) if j < 3 else (200, 200, 200), 1)
    cv2.imshow("Floor classifier", np.hstack([img, panel]))
    k = cv2.waitKey(1) & 0xFF
    return k, img


def keys():
    global blower_on, quit_now
    while not quit_now:
        try:
            s = input().strip().lower()
        except EOFError:
            return
        if s == "q":
            quit_now = True
        else:
            blower_on = not blower_on
            print("Blower", "ON" if blower_on else "OFF")


threading.Thread(target=keys, daemon=True).start()
print("Floor -> blower test. Enter = blower on/off, q + Enter = quit. Suction:",
      {"marble": DUTY["low"], "wood": DUTY["medium"], "concrete": DUTY["medium"], "carpet": DUTY["high"]})

sent, sent_t, last_line = -1, 0.0, None
try:
    while not quit_now:
        s = floor.state()
        d = floor.duty() if blower_on else 0
        if d != sent or time.time() - sent_t > REFRESH_S:
            ser.write(f"S,{d}\n".encode())
            sent, sent_t = d, time.time()
        line = (f"now {s['label']:<9} {s['conf']:.2f} | stable {s['stable']:<9} | "
                f"level {s['level']:<6} | blower {'ON ' if blower_on else 'OFF'} duty {d} %")
        if line != last_line:
            print(time.strftime("%H:%M:%S"), line)
            last_line = line
        if PREVIEW:
            r = draw_preview(s, d)
            if r:
                k, img = r
                if k == ord("q"):
                    quit_now = True
                elif k in (13, 32):
                    blower_on = not blower_on
                    print("Blower", "ON" if blower_on else "OFF")
                elif k == ord("s"):
                    name = f"floor_{s['label']}_{time.strftime('%H%M%S')}.jpg"
                    cv2.imwrite(str(Path(__file__).resolve().parent / name), floor.frame)
                    print("Saved", name)
        time.sleep(0.05 if PREVIEW else 0.1)
except KeyboardInterrupt:
    pass
finally:
    try:
        ser.write(b"S,0\n")
    except Exception:
        pass
    floor.stop()
    ser.close()
    if PREVIEW:
        cv2.destroyAllWindows()
    print("Blower off. Done.")