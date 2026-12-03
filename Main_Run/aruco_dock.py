#!/usr/bin/env python3
"""ArUco-marker auto-docking for the vacuum robot (Pi 5 + Pi Camera Module 2 + Uno).

Strategy (simple "stop - look - move" visual servoing, no camera calibration):
  1. SEARCH : spin in 15 degree steps until the marker is seen.
  2. ALIGN  : turn so the marker is centred (bearing from pixel offset).
  3. APPROACH: drive forward in steps (long when far, short when near),
               re-checking the marker after every step, until the camera is
               DOCK_STOP_MM away.
  4. If the marker drops out of view when very close, do the remaining
     distance blind (the dock funnel/rails take up the last few mm of error).

A live camera window is shown the whole time (also while the robot moves), with
the detected marker, distance, bearing and what the robot is doing.

Uno commands used (your calibrated closed-loop steps):
    R                 reset encoder counts
    F,<ticks>,<pwm>   drive forward an exact number of ticks
    T,<ticks>,<pwm>   turn in place (positive = LEFT, negative = RIGHT, see TURN_RIGHT_NEGATIVE)

Usage:
    python3 aruco_dock.py                 # dock for real
    python3 aruco_dock.py --dry           # camera only, print the commands, no motion
    python3 aruco_dock.py --no-window     # no preview (SSH)
    python3 aruco_dock.py --image a.png   # test detection on a saved image
    python3 aruco_dock.py --save-frames frames   # save annotated frames for the report
"""
import argparse
import math
import os
import time

import cv2
import numpy as np

# ----------------------------- settings you tune -----------------------------
MARKER_ID = 0
ARUCO_DICT = cv2.aruco.DICT_4X4_50
MARKER_SIZE_MM = 100.0       # measure the printed BLACK square with a ruler

# 1280x960 so the marker is still big enough to detect from 1.5 m+ (640x480 only reached ~1 m)
IMG_W, IMG_H = 1280, 960
HFOV_DEG = 62.2              # Pi Camera Module 2 horizontal field of view (full-sensor mode)
CAMERA_X_OFFSET_PX = 0       # if the camera is not centred on the robot, shift the target column
PREVIEW_W = 640              # preview window width (the frame is shrunk to this for display)

DOCK_STOP_MM = 120.0         # camera-to-marker distance when the robot counts as docked (tune!)
DOCK_TOL_MM = 15.0
ALIGN_TOL_DEG = 4.0          # do not bother turning for less than this
MAX_STEP_MM = 150.0          # longest forward step when closer than FAR_MM
MAX_STEP_FAR_MM = 300.0      # longest forward step when far away
FAR_MM = 500.0               # "far" means more than this still to go
MIN_STEP_MM = 30.0
BLIND_BELOW_MM = 300.0       # if the marker is lost closer than this, finish blind
MAX_SEARCH_STEPS = 26        # 26 x 15 deg = 390 deg
MAX_LOOPS = 40

# Odometry constants from your 23-24 Nov calibration
MM_PER_TICK = 0.230
ROLL_FWD_TICKS = 50          # brake roll, forward
TICKS_PER_DEG = 2095 / 360.0 # q target 2095 = one full 360 degree spin
ROLL_TURN_TICKS = 29
FWD_PWM = 110
TURN_PWM = 100
TURN_RIGHT_NEGATIVE = True   # True: T,-ticks turns right. CHECK ON THE FLOOR

SERIAL_PORT = "/dev/ttyACM0" # or /dev/serial/by-id/usb-... (more stable)
BAUD = 115200                # use whatever your Uno sketch uses (Serial.begin value)
# -----------------------------------------------------------------------------


def make_detector():
    d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    if hasattr(cv2.aruco, "ArucoDetector"):
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return lambda g: det.detectMarkers(g)
    p = cv2.aruco.DetectorParameters_create()
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)


DETECT = make_detector()


def find_marker(frame_bgr):
    """Return dict(bearing_deg, dist_mm, width_px, corners, size) or None.
    bearing > 0 means the marker is to the RIGHT of the robot's heading."""
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = DETECT(gray)
    if ids is None:
        return None
    h, w = gray.shape
    fx = (w / 2) / math.tan(math.radians(HFOV_DEG / 2))
    for c, i in zip(corners, ids.flatten()):
        if int(i) != MARKER_ID:
            continue
        pts = c.reshape(4, 2)
        sides = [np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]
        width_px = float(np.mean(sides))
        cx = float(pts[:, 0].mean())
        dx = cx - (w / 2 + CAMERA_X_OFFSET_PX)
        bearing = math.degrees(math.atan2(dx, fx))
        dist = fx * MARKER_SIZE_MM / width_px
        return dict(bearing_deg=bearing, dist_mm=dist, width_px=width_px, corners=pts, size=(w, h))
    return None


def annotate(frame, m, status=""):
    """Shrink the frame to PREVIEW_W and draw the detection + status on it."""
    h, w = frame.shape[:2]
    s = PREVIEW_W / float(w)
    out = cv2.resize(frame, (PREVIEW_W, int(h * s)))
    oh, ow = out.shape[:2]
    cv2.line(out, (ow // 2, 0), (ow // 2, oh), (255, 0, 0), 1)
    if m:
        cv2.polylines(out, [(m["corners"] * s).astype(np.int32)], True, (0, 255, 0), 2)
        txt = "d=%.0f mm  b=%+.1f deg" % (m["dist_mm"], m["bearing_deg"])
        cv2.putText(out, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    else:
        cv2.putText(out, "no marker", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    if status:
        cv2.putText(out, status, (10, oh - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    return out


# ------------------------------- hardware layer ------------------------------
class Camera:
    def __init__(self, show=True):
        from picamera2 import Picamera2
        self.show = show and bool(os.environ.get("DISPLAY"))
        self.status = ""
        self.cam = Picamera2()
        cfg = self.cam.create_video_configuration(main={"size": (IMG_W, IMG_H), "format": "RGB888"})
        self.cam.configure(cfg)
        self.cam.start()
        time.sleep(1.0)

    def grab(self):
        # Picamera2 "RGB888" is already BGR-ordered for OpenCV
        return self.cam.capture_array()

    def pump(self):
        """Grab a frame, detect, update the preview window. Returns (frame, marker)."""
        f = self.grab()
        m = find_marker(f)
        if self.show:
            cv2.imshow("docking (Ctrl+C in terminal to stop)", annotate(f, m, self.status))
            cv2.waitKey(1)
        return f, m

    def look(self, tries=6, save=None, tag=""):
        """Take a few frames (robot is standing still) and return the first detection."""
        for _ in range(2):          # flush stale frames
            self.pump()
        for k in range(tries):
            f, m = self.pump()
            if save and (m or k == tries - 1):
                os.makedirs(save, exist_ok=True)
                cv2.imwrite(os.path.join(save, "%s_%d.jpg" % (tag, int(time.time() * 1000) % 10**7)),
                            annotate(f, m, self.status))
            if m:
                return m
        return None

    def close(self):
        self.cam.stop()
        if self.show:
            cv2.destroyAllWindows()


class Robot:
    def __init__(self, dry=False, hook=None):
        self.dry = dry
        self.hook = hook            # called while waiting, keeps the camera window alive
        self.ser = None
        if not dry:
            import serial
            self.ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.05)
            time.sleep(2.0)                      # Uno resets when the port opens
            self.ser.reset_input_buffer()

    def _pump(self):
        if self.hook:
            self.hook()

    def _sleep(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            self._pump()
            time.sleep(0.02)

    def _send(self, line):
        print("   ->", line)
        if self.dry:
            return
        self.ser.write((line + "\n").encode())

    def _wait_idle(self, max_s=8.0):
        """Wait until the Uno's E,millis,left,right lines stop changing."""
        if self.dry:
            return
        t0 = time.time()
        last = None
        last_change = time.time()
        saw_e = False
        while time.time() - t0 < max_s:
            self._pump()
            raw = self.ser.readline().decode(errors="ignore").strip()
            if raw.startswith("E,"):
                saw_e = True
                parts = raw.split(",")
                cur = tuple(parts[2:4])
                if cur != last:
                    last = cur
                    last_change = time.time()
            if saw_e and time.time() - last_change > 0.5:
                return
        if not saw_e:                            # Uno is not streaming: fall back to a fixed wait
            self._sleep(1.5)

    def forward_mm(self, mm):
        ticks = int(round(mm / MM_PER_TICK - ROLL_FWD_TICKS))
        if ticks < 20:
            print("   (step too small, skipped)")
            return
        self._send("R")
        self._send("F,%d,%d" % (ticks, FWD_PWM))
        self._wait_idle()
        self._sleep(0.4)

    def turn_left_deg(self, deg):
        """deg > 0 turn left, deg < 0 turn right."""
        ticks = int(round(abs(deg) * TICKS_PER_DEG - ROLL_TURN_TICKS))
        if ticks < 15:
            print("   (turn too small, skipped)")
            return
        right = deg < 0
        signed = -ticks if (right and TURN_RIGHT_NEGATIVE) else ticks
        self._send("R")
        self._send("T,%d,%d" % (signed, TURN_PWM))
        self._wait_idle()
        self._sleep(0.4)

    def close(self):
        if self.ser:
            self.ser.close()


# --------------------------------- docking logic -----------------------------
def dock(cam, robot, save=None):
    # 1. SEARCH
    cam.status = "SEARCH"
    m = cam.look(save=save, tag="search")
    steps = 0
    while m is None and steps < MAX_SEARCH_STEPS:
        print("[search] no marker, turning left 15 deg")
        cam.status = "SEARCH: turning left 15 deg (%d)" % (steps + 1)
        robot.turn_left_deg(15)
        steps += 1
        m = cam.look(save=save, tag="search")
    if m is None:
        print("[FAIL] marker not found after a full spin")
        cam.status = "FAILED: marker not found"
        return False

    last = m
    for loop in range(MAX_LOOPS):
        if m is None:
            if last["dist_mm"] < BLIND_BELOW_MM:
                rest = max(0.0, last["dist_mm"] - DOCK_STOP_MM)
                print("[blind] marker lost at %.0f mm, finishing %.0f mm blind" % (last["dist_mm"], rest))
                cam.status = "BLIND finish %.0f mm" % rest
                robot.forward_mm(rest)
                print("[DOCKED] (blind finish)")
                cam.status = "DOCKED (blind finish)"
                return True
            print("[lost] marker lost far away, searching again")
            cam.status = "LOST: searching"
            robot.turn_left_deg(15)
            m = cam.look(save=save, tag="relook")
            if m:
                last = m
            continue

        last = m
        d, b = m["dist_mm"], m["bearing_deg"]
        err = d - DOCK_STOP_MM
        print("[look %d] dist %.0f mm, bearing %+.1f deg, to go %.0f mm" % (loop, d, b, err))
        cam.status = "LOOK: %.0f mm to go" % err

        if err <= DOCK_TOL_MM:
            print("[DOCKED] at distance (bearing %+.1f deg)" % b)
            cam.status = "DOCKED"
            return True

        if abs(b) > ALIGN_TOL_DEG:
            print("[align] turning %s %.1f deg" % ("right" if b > 0 else "left", abs(b)))
            cam.status = "ALIGN: turning %s %.0f deg" % ("right" if b > 0 else "left", abs(b))
            robot.turn_left_deg(-b)              # marker on the right (b>0) -> turn right
            m = cam.look(save=save, tag="align")
            if m is None:
                continue
            last = m
            d, b = m["dist_mm"], m["bearing_deg"]
            err = d - DOCK_STOP_MM

        max_step = MAX_STEP_FAR_MM if err > FAR_MM else MAX_STEP_MM
        step = max_step if err > max_step else max(MIN_STEP_MM, err)
        print("[drive] forward %.0f mm" % step)
        cam.status = "DRIVE: forward %.0f mm" % step
        robot.forward_mm(step)
        m = cam.look(save=save, tag="drive")

    print("[FAIL] ran out of loops")
    cam.status = "FAILED: ran out of loops"
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="camera only, print commands, no serial/motion")
    ap.add_argument("--no-window", action="store_true", help="do not show the camera window")
    ap.add_argument("--image", help="test detection on a still image and exit")
    ap.add_argument("--save-frames", metavar="DIR", help="save annotated frames (good for the report)")
    a = ap.parse_args()

    if a.image:
        f = cv2.imread(a.image)
        m = find_marker(f)
        print("no marker" if m is None else
              "dist %.0f mm, bearing %+.1f deg, width %.0f px" % (m["dist_mm"], m["bearing_deg"], m["width_px"]))
        return

    cam = Camera(show=not a.no_window)
    robot = Robot(dry=a.dry, hook=cam.pump)
    try:
        ok = dock(cam, robot, a.save_frames)
        print("RESULT:", "DOCKED" if ok else "FAILED")
        if cam.show:                              # keep the last picture up for a moment
            t0 = time.time()
            while time.time() - t0 < 4:
                cam.pump()
    except KeyboardInterrupt:
        print("stopped by user")
    finally:
        robot.close()
        cam.close()


if __name__ == "__main__":
    main()