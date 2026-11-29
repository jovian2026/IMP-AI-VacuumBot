#!/usr/bin/env python3
"""
Floor classifier -> blower, on its own (no SLAM, no driving).

1. Upload suction_uno.ino to the Uno (blower PWM wire on pin 11).
2. python3 floor_blower_test.py
3. Show the camera a floor (or a phone photo of one). The blower level follows the floor once it is stable:
       marble -> low 30 %    wood / concrete -> medium 65 %    carpet -> high 90 %   (edit DUTY in floor_suction.py)

The blower starts OFF. Press Enter to switch it ON / OFF. Type q then Enter to quit (blower off).
"""
import threading
import time

import serial

from floor_suction import DUTY, FloorSuction

UNO_PORT = "/dev/ttyACM0"
REFRESH_S = 1.0          # the Uno switches the blower off if it hears nothing for 3 s

ser = serial.Serial(UNO_PORT, 115200, timeout=0.05)
time.sleep(2)            # the Uno resets when the port opens
ser.reset_input_buffer()
floor = FloorSuction().start()

blower_on = True
quit_now = False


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
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    try:
        ser.write(b"S,0\n")
    except Exception:
        pass
    floor.stop()
    ser.close()
    print("Blower off. Done.")