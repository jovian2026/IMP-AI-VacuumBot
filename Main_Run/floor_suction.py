"""
Floor classifier -> suction level, for the vacuum robot (no preview window, runs in a background thread).

Uses the same Edge Impulse float32 model and the same smoothing as your floor classifier script
(7 of the last 10 frames above 0.80), but maps the 4 floors to 3 suction levels:

    marble            -> low
    wood, concrete    -> medium
    carpet            -> high        (never 100 %: full power is too strong)

Use it from the route script:

    from floor_suction import FloorSuction
    floor = FloorSuction().start()
    floor.duty()        # blower duty in percent for the floor seen now (default level until a floor is stable)
    floor.state()       # dict: label, conf, stable, level, duty
    floor.stop()

Run on its own to watch it:   python3 floor_suction.py
"""
import os
import threading
import time
from collections import Counter, deque
from pathlib import Path

import numpy as np

MODEL = "ei-imp_vacuum_floorclassifier-transfer-learning-tensorflow-lite-float32-model.3.lite"    # look up for model file
LABELS = ["carpet", "concrete", "marble", "wood"]      # Edge Impulse = alphabetical order
CONF_MIN, WINDOW, VOTES = 0.80, 10, 7                  # same smoothing as the preview script
HZ = 4                                                 # classifications per second (keeps the CPU free for SLAM)

LEVEL_OF = {"marble": "low", "wood": "medium", "concrete": "medium", "carpet": "high"}
DUTY = {"low": 43, "medium": 59, "high": 75}           # <-- EDIT to your Table 5-9 duties (keep high below 100)
DEFAULT_LEVEL = "low"                                  # used until a floor has been stable


class FloorSuction:
    def __init__(self, model=MODEL, predict=None):
        """predict: optional function returning the 4 class probabilities (used by the tests)."""
        self.model = model
        self._predict = predict
        self._history = deque(maxlen=WINDOW)
        self._state = dict(label="-", conf=0.0, stable="-", level=DEFAULT_LEVEL, duty=DUTY[DEFAULT_LEVEL])
        self._lock = threading.Lock()
        self._run = False
        self._thread = None
        self._cam = None
        self.frame = None                                   # last centre-cropped BGR frame (for a preview window)
        self.probs = None                                   # last 4 class probabilities

    # ---- model + camera (only imported on the Pi) ----------------------------------------------
    def _open(self):
        import cv2
        from picamera2 import Picamera2
        from tflite_runtime.interpreter import Interpreter
        path = Path(__file__).resolve().parent / self.model
        if not path.exists():
            path = Path(self.model)
        interp = Interpreter(str(path))
        interp.allocate_tensors()
        inp, out = interp.get_input_details()[0], interp.get_output_details()[0]
        H, W = inp["shape"][1], inp["shape"][2]
        cam = Picamera2()
        cam.configure(cam.create_preview_configuration(main={"size": (640, 480), "format": "RGB888"}))
        cam.start()
        self._cam = cam

        def predict():
            bgr = cam.capture_array()                       # "RGB888" is BGR order, as in OpenCV
            h, w = bgr.shape[:2]
            s = min(h, w)
            y0, x0 = (h - s) // 2, (w - s) // 2
            crop = bgr[y0:y0 + s, x0:x0 + s]
            self.frame = crop.copy()
            rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
            x = cv2.resize(rgb, (W, H)).astype(np.float32) / 255.0
            interp.set_tensor(inp["index"], x[None])
            interp.invoke()
            return interp.get_tensor(out["index"])[0]

        self._predict = predict

    # ---- one classification step (also used by the tests) ---------------------------------------
    def step(self):
        p = np.asarray(self._predict())
        self.probs = p
        label, conf = LABELS[int(p.argmax())], float(p.max())
        if conf >= CONF_MIN:
            self._history.append(label)
        stable = self._state["stable"]
        if len(self._history) == WINDOW:
            top, count = Counter(self._history).most_common(1)[0]
            if count >= VOTES:
                stable = top
        level = LEVEL_OF.get(stable, DEFAULT_LEVEL)
        with self._lock:
            changed = stable != self._state["stable"]
            self._state = dict(label=label, conf=conf, stable=stable, level=level, duty=DUTY[level])
        if changed:
            print(f">>> FLOOR: {stable} -> suction {level} ({DUTY[level]} %)")

    def _loop(self):
        while self._run:
            t0 = time.time()
            try:
                self.step()
            except Exception as e:                          # a bad frame must never stop the robot script
                print("Floor classifier error:", e)
                time.sleep(0.5)
            time.sleep(max(0.0, 1.0 / HZ - (time.time() - t0)))

    def start(self):
        if self._predict is None:
            self._open()
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._run = False
        if self._thread:
            self._thread.join(timeout=1)
        if self._cam is not None:
            try:
                self._cam.stop()
                self._cam.close()
            except Exception:
                pass

    # ---- what the route script asks -------------------------------------------------------------
    def state(self):
        with self._lock:
            return dict(self._state)

    def duty(self):
        with self._lock:
            return self._state["duty"]


if __name__ == "__main__":
    fs = FloorSuction().start()
    print("Show the camera a floor; Ctrl+C to quit.")
    last = None
    try:
        while True:
            s = fs.state()
            line = f"now {s['label']:<9} {s['conf']:.2f} | stable {s['stable']:<9} | suction {s['level']} {s['duty']} %"
            if line != last:
                print(time.strftime("%H:%M:%S"), line)
                last = line
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        fs.stop()