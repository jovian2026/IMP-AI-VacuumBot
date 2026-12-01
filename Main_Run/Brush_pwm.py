#!/usr/bin/env python3
"""
Brush roller motor on the Pi 5: GPIO18 (pin 12) -> 330 ohm -> L298N #2 ENA (10 k pull-down to GND).
Software PWM in a small thread with the gpiod v2 API (the same one ir_guard.py uses, since gpiozero/lgpio
did not open the gpiochip on your Pi). Direction is fixed by the IN1 / IN2 jumpers; only the speed changes.

    from brush_pwm import Brush
    brush = Brush().start()
    brush.set(40)        # percent, 0 = off
    brush.stop()         # off and release the pin

Run on its own:  python3 brush_pwm.py     (type a speed 0-100, q to quit)
"""
import glob
import threading
import time

BRUSH_PIN = 18         # BCM number = physical pin 12
PWM_HZ = 200           # fine for a DC motor on an L298N
MAX_PCT = 100
MIN_RUN_PCT = 35
# below this the brush does not turn (30 % was too low), so any request from 1 to 39 runs at 40


def _find_chip():
    """Pi 5: the header GPIOs live on the RP1 chip, found by label (same method as ir_guard.py)."""
    import gpiod
    for path in sorted(glob.glob("/dev/gpiochip*")):
        try:
            with gpiod.Chip(path) as chip:
                if "rp1" in chip.get_info().label.lower():
                    return path
        except Exception:
            pass
    return "/dev/gpiochip0"


class Brush:
    def __init__(self, pin=BRUSH_PIN, hz=PWM_HZ, setter=None):
        """setter: optional function setter(bool) used by the tests instead of the real pin."""
        self.pin, self.period = pin, 1.0 / hz
        self._setter = setter
        self._close = lambda: None
        self._duty = 0.0
        self._run = False
        self._thread = None

    def _open(self):
        import gpiod
        from gpiod.line import Direction, Value
        req = gpiod.request_lines(_find_chip(), consumer="brush",
                                  config={self.pin: gpiod.LineSettings(direction=Direction.OUTPUT,
                                                                        output_value=Value.INACTIVE)})
        self._setter = lambda on: req.set_value(self.pin, Value.ACTIVE if on else Value.INACTIVE)
        self._close = req.release

    def _loop(self):
        while self._run:
            d = self._duty
            if d <= 0.0:
                self._setter(False)
                time.sleep(0.02)
            elif d >= 1.0:
                self._setter(True)
                time.sleep(0.02)
            else:
                self._setter(True)
                time.sleep(self.period * d)
                self._setter(False)
                time.sleep(self.period * (1.0 - d))

    def start(self):
        if self._setter is None:
            self._open()
        self._setter(False)
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def set(self, pct):
        pct = max(0.0, min(MAX_PCT, float(pct)))
        if 0 < pct < MIN_RUN_PCT:
            pct = MIN_RUN_PCT
        self._duty = pct / 100.0

    def pct(self):
        return round(self._duty * 100)

    def stop(self):
        self._duty = 0.0
        self._run = False
        if self._thread:
            self._thread.join(timeout=1)
        try:
            self._setter(False)
            self._close()
        except Exception:
            pass


if __name__ == "__main__":
    b = Brush().start()
    print("Brush test. Speed 0-100 + Enter, q to quit. Anything from 1 to 39 runs at 40 (the lowest speed that turns); keep the bristles clear.")
    try:
        while True:
            s = input("speed %> ").strip().lower()
            if s in ("q", "quit", "exit"):
                break
            try:
                b.set(int(s))
                print("Brush", b.pct(), "%")
            except ValueError:
                print("Type a number 0-100 or q")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        b.stop()
        print("Brush off.")