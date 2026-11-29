#!/usr/bin/env python3
"""Look-only marker test. No serial, no motors, nothing moves.

Run:   python3 test_marker.py
Stop:  Ctrl+C   (or press q in the preview window)
Photo: press s in the preview window, or it auto-saves a photo every time you
       run with --save (saved in ./marker_tests/)

Put the printed marker 30 cm in front of the camera: distance should read ~300 mm.
Move it left/right: bearing is negative on the LEFT, positive on the RIGHT.
"""
import argparse
import math
import os
import time

import cv2
import numpy as np
from picamera2 import Picamera2

MARKER_ID = 0
ARUCO_DICT = cv2.aruco.DICT_4X4_50
MARKER_SIZE_MM = 100.0       # same number as in aruco_dock.py (measure your print!)
W, H = 640, 480
HFOV_DEG = 62.2              # Pi Camera Module 2
FX = (W / 2) / math.tan(math.radians(HFOV_DEG / 2))

d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
    detect = lambda g: _det.detectMarkers(g)
else:
    _p = cv2.aruco.DetectorParameters_create()
    detect = lambda g: cv2.aruco.detectMarkers(g, d, parameters=_p)

ap = argparse.ArgumentParser()
ap.add_argument("--no-window", action="store_true", help="terminal only (use over SSH)")
ap.add_argument("--save", action="store_true", help="save a photo whenever the marker is seen (max 1/s)")
a = ap.parse_args()

cam = Picamera2()
cam.configure(cam.create_video_configuration(main={"size": (W, H), "format": "RGB888"}))
cam.start()
time.sleep(1.0)
os.makedirs("marker_tests", exist_ok=True)
last_print = last_save = 0.0

print("Looking for ArUco ID %d (DICT_4X4_50), marker size %.0f mm. Ctrl+C to stop." % (MARKER_ID, MARKER_SIZE_MM))
try:
    while True:
        frame = cam.capture_array()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect(gray)

        found = None
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                if int(i) == MARKER_ID:
                    pts = c.reshape(4, 2)
                    width = float(np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)]))
                    cx = float(pts[:, 0].mean())
                    bearing = math.degrees(math.atan2(cx - W / 2, FX))
                    dist = FX * MARKER_SIZE_MM / width
                    found = (pts, width, bearing, dist)

        now = time.time()
        if found and now - last_print > 0.5:
            _, width, bearing, dist = found
            side = "RIGHT" if bearing > 1 else "LEFT" if bearing < -1 else "CENTRE"
            print("SEEN  dist %5.0f mm   bearing %+5.1f deg (%s)   width %3.0f px" % (dist, bearing, side, width))
            last_print = now
        elif not found and now - last_print > 1.0:
            print("no marker")
            last_print = now

        vis = frame.copy()
        cv2.line(vis, (W // 2, 0), (W // 2, H), (255, 0, 0), 1)       # image centre line
        if found:
            pts, width, bearing, dist = found
            cv2.polylines(vis, [pts.astype(np.int32)], True, (0, 255, 0), 2)
            cv2.putText(vis, "d=%.0f mm  b=%+.1f deg" % (dist, bearing), (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            if a.save and now - last_save > 1.0:
                fn = "marker_tests/seen_%d_mm_%+d_deg_%d.jpg" % (dist, bearing, now)
                cv2.imwrite(fn, vis)
                last_save = now
        else:
            cv2.putText(vis, "no marker", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        if not a.no_window:
            cv2.imshow("marker test (q quit, s save)", vis)
            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            if k == ord("s"):
                fn = "marker_tests/manual_%d.jpg" % now
                cv2.imwrite(fn, vis)
                print("saved", fn)
        else:
            time.sleep(0.05)
except KeyboardInterrupt:
    pass
finally:
    cam.stop()
    cv2.destroyAllWindows()