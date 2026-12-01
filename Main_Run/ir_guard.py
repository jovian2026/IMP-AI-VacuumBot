#!/usr/bin/env python3
"""
IR wall guard for the vacuum robot: 4 x FC-51 on the Pi 5 (gpiod v2).

Run it on its own to watch the sensors live (this also confirms which name
lights up for which physical sensor):

    python3 ir_guard.py

Use it from the route script:

    from ir_guard import IRGuard
    ir = IRGuard(); ir.start()
    ir.front()          # True if FRONT_L or FRONT_R sees a wall
    ir.left(), ir.right()
    ir.try_nudge()      # degrees to turn away from a close side wall (0 = none)
    ir.reset_nudges()   # call once per waypoint
    ir.hits             # running detection count per sensor (like Figure 5-9)
    ir.stop()
"""
import glob
import threading
import time

# Same pins and names as the Figure 5-9 test script
PINS = {"FRONT_L": 17, "LEFT": 22, "RIGHT": 23, "FRONT_R": 27}    # this order is the order shown on screen and on the dashboard
ACTIVE_LOW = True      # FC-51 pulls its output LOW when it sees an object
POLL_S = 0.02          # 50 Hz
DEBOUNCE = 3           # this many agreeing reads before a state change counts
NUDGE_DEG = 5          # turn this much away from a close side wall (keep below HEADING_TOL_DEG)
MAX_NUDGES = 4         # per waypoint


def _find_chip():
    """Pi 5: the header GPIOs live on the RP1 chip, found by label."""
    import gpiod
    for path in sorted(glob.glob("/dev/gpiochip*")):
        try:
            with gpiod.Chip(path) as chip:
                if "rp1" in chip.get_info().label.lower():
                    return path
        except Exception:
            pass
    return "/dev/gpiochip0"


def _gpiod_reader(pins):
    """Return (read(name) -> bool, close()) using the gpiod v2 API."""
    import gpiod
    from gpiod.line import Bias, Direction, Value
    settings = gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.PULL_UP)
    req = gpiod.request_lines(_find_chip(), consumer="ir-guard",
                              config={p: settings for p in pins.values()})

    def read(name):
        raw = req.get_value(pins[name])
        return (raw == Value.INACTIVE) if ACTIVE_LOW else (raw == Value.ACTIVE)

    return read, req.release


class IRGuard:
    def __init__(self, reader=None, pins=PINS):
        self.pins = dict(pins)
        self._reader = reader            # fake reader for tests: read(name) -> bool
        self._close = lambda: None
        self._state = {n: False for n in self.pins}
        self._count = {n: 0 for n in self.pins}      # consecutive disagreeing reads
        self.hits = {n: 0 for n in self.pins}        # rising edges seen
        self._nudges = 0
        self._run = False
        self._thread = None

    # ---- background polling -------------------------------------------------
    def poll_once(self):
        """One debounced pass over all sensors (also used by the tests)."""
        for n in self.pins:
            seen = bool(self._reader(n))
            if seen == self._state[n]:
                self._count[n] = 0
            else:
                self._count[n] += 1
                if self._count[n] >= DEBOUNCE:
                    self._state[n] = seen
                    self._count[n] = 0
                    if seen:
                        self.hits[n] += 1

    def _loop(self):
        while self._run:
            try:
                self.poll_once()
            except Exception as e:      # never let the sensor thread kill the run
                print("IR read error:", e)
                time.sleep(0.5)
            time.sleep(POLL_S)

    def start(self):
        if self._reader is None:
            self._reader, self._close = _gpiod_reader(self.pins)
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._run = False
        if self._thread:
            self._thread.join(timeout=1)
        self._close()

    # ---- what the route script asks -----------------------------------------
    def state(self):
        return dict(self._state)

    def front(self):
        return self._state["FRONT_L"] or self._state["FRONT_R"]

    def left(self):
        return self._state["LEFT"]

    def right(self):
        return self._state["RIGHT"]

    def reset_nudges(self):
        self._nudges = 0

    def try_nudge(self):
        """Degrees to turn (positive = left) to move away from a close side wall,
        or 0 if no nudge is needed or the per-waypoint limit is used up."""
        if self._nudges >= MAX_NUDGES:
            return 0
        if self.left() and not self.right():
            self._nudges += 1
            return -NUDGE_DEG            # wall on the left -> turn right
        if self.right() and not self.left():
            self._nudges += 1
            return NUDGE_DEG             # wall on the right -> turn left
        return 0


if __name__ == "__main__":
    guard = IRGuard().start()
    print("Touch or wave a card at each sensor; Ctrl+C to quit.")
    last = None
    try:
        while True:
            s = guard.state()
            line = "  ".join(f"{n}:{'WALL' if v else '----'}" for n, v in s.items())
            if line != last:
                print(time.strftime("%H:%M:%S"), line, " hits=", guard.hits)
                last = line
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        guard.stop()
