"""
Live data publisher for the Flask dashboard.

The SLAM script imports this. It writes the robot's status, the two maps and a run log into the
dash_data/ folder next to this file, and dashboard.py reads them. Flask is NOT needed here, and a
failure in this file never stops the robot script (every call is wrapped).

Other scripts can add their own readings to the dashboard:
    from dash_publish import set_extra
    set_extra(floor="marble", floor_conf=0.94, suction_pct=30)
    set_extra(ir={"FRONT_L": False, "FRONT_R": False, "LEFT": True, "RIGHT": False})
    set_extra(battery_pct=78)
Anything that is not set is shown on the dashboard as "not connected", never as a made-up value.
"""
import csv
import json
import math
import os
import time
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parent / "dash_data"
SESSIONS = DATA / "sessions.csv"
TRAIL_MAX = 600                      # points kept for the path plot (one every 0.5 s)


def _write_bytes(path, data):
    tmp = Path(str(path) + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)            # atomic, so the dashboard never reads a half-written file


def _write_png(arr, path):
    tmp = str(path) + ".tmp.png"
    try:
        from PIL import Image
        Image.fromarray(arr).save(tmp)
    except ImportError:
        import matplotlib.image as mpimg
        mpimg.imsave(tmp, arr, cmap="gray", vmin=0, vmax=255)
    os.replace(tmp, path)


def set_extra(**values):
    """Merge readings from other scripts (floor classifier, IR guard, battery) into extra.json."""
    DATA.mkdir(exist_ok=True)
    path = DATA / "extra.json"
    try:
        cur = json.loads(path.read_text())
    except (OSError, ValueError):
        cur = {}
    cur.update(values)
    cur["ts"] = time.time()
    _write_bytes(path, json.dumps(cur).encode())


def read_command():
    """A command from the dashboard: x stop, g start route, e fresh map, w/a/s/d one manual step,
    z mark zero, b blower test on/off, v brush test on/off, h go home (ArUco dock). None if none."""
    path = DATA / "command.txt"
    if not path.exists():
        return None
    try:
        cmd = path.read_text().strip()[:1]
        path.unlink()
    except OSError:
        return None
    return cmd if cmd in ("g", "x", "e", "w", "a", "s", "d", "z", "b", "v", "h") else None


class Publisher:
    def __init__(self, map_m, every_s=1.0):
        DATA.mkdir(exist_ok=True)
        self.map_m = map_m
        self.every = every_s
        self.t_start = time.time()
        self._last = 0.0
        self._trail_t = 0.0
        self.origin_raw = (0.0, 0.0, 0.0)      # x mm, y mm, theta rad where z or g was pressed
        self.origin_slam = (0.0, 0.0, 0.0)
        self.trail_raw, self.trail_slam = [], []
        self.last_raw_d = self.last_slam_d = 0.0
        self._warned = False

    # BreezySLAM positions are measured from the map corner; shift to the map centre, theta to rad
    def _slam(self, slam):
        half = self.map_m * 500.0
        return slam[0] - half, slam[1] - half, math.radians(slam[2])

    @staticmethod
    def _frame(origin, x, y):
        """World point -> (forward mm, left mm) in the frame of the start pose."""
        dx, dy = x - origin[0], y - origin[1]
        c, s = math.cos(-origin[2]), math.sin(-origin[2])
        return [round(dx * c - dy * s), round(dx * s + dy * c)]

    def set_origin(self, raw, slam):
        """Call when zero is marked or a route starts: distances and the path plot restart here."""
        try:
            self.origin_raw = (raw[0], raw[1], raw[2])
            self.origin_slam = self._slam(slam)
            self.trail_raw, self.trail_slam = [], []
        except Exception as e:
            self._warn(e)

    def tick(self, *, state, area, speed, mb_odo, mb_lid, map_px, raw, slam,
             route, wp_done, wp_total):
        """Call every scan. Writes at most once per `every` seconds."""
        try:
            now = time.time()
            sx, sy, sth = self._slam(slam)
            if now - self._trail_t >= 0.5:
                self._trail_t = now
                self.trail_raw.append(self._frame(self.origin_raw, raw[0], raw[1]))
                self.trail_slam.append(self._frame(self.origin_slam, sx, sy))
                for trail in (self.trail_raw, self.trail_slam):
                    if len(trail) > TRAIL_MAX:
                        del trail[0]
            if now - self._last < self.every:
                return
            self._last = now

            _write_png(np.frombuffer(mb_odo, dtype=np.uint8).reshape(map_px, map_px), DATA / "map_odo.png")
            _write_png(np.frombuffer(mb_lid, dtype=np.uint8).reshape(map_px, map_px), DATA / "map_lidar.png")

            self.last_raw_d = math.hypot(raw[0] - self.origin_raw[0], raw[1] - self.origin_raw[1])
            self.last_slam_d = math.hypot(sx - self.origin_slam[0], sy - self.origin_slam[1])
            span = self.map_m * 1000.0
            status = {
                "ts": now,
                "map_ts": now,
                "state": state,
                "area": area,
                "speed": speed,
                "map_m": self.map_m,
                "uptime": round(now - self.t_start),
                "dot": {"x": round(max(0, min(100, slam[0] / span * 100)), 2),
                        "y": round(max(0, min(100, slam[1] / span * 100)), 2)},
                "pose": {
                    "raw": {"dist": round(self.last_raw_d, 1),
                            "th": round(math.degrees(raw[2] - self.origin_raw[2]), 1)},
                    "slam": {"dist": round(self.last_slam_d, 1),
                             "th": round(math.degrees(sth - self.origin_slam[2]), 1)},
                },
                "route": {"done": wp_done, "total": wp_total,
                          "points": [[round(p[0]), round(p[1])] for p in route]},
                "trail": {"raw": self.trail_raw, "slam": self.trail_slam},
            }
            _write_bytes(DATA / "status.json", json.dumps(status).encode())
        except Exception as e:
            self._warn(e)

    def log_session(self, area, speed, wp_done, wp_total, stamp):
        """One row per run of the SLAM script (called when it exits)."""
        try:
            new = not SESSIONS.exists()
            fmt = "%Y-%m-%d %H:%M:%S"
            with open(SESSIONS, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["started", "ended", "area", "speed", "waypoints_reached",
                                "waypoints_total", "final_dist_raw_mm", "final_dist_slam_mm", "map_stamp"])
                w.writerow([time.strftime(fmt, time.localtime(self.t_start)), time.strftime(fmt),
                            area, speed, wp_done, wp_total,
                            round(self.last_raw_d), round(self.last_slam_d), stamp])
        except Exception as e:
            self._warn(e)

    def _warn(self, e):
        if not self._warned:             # say it once, never stop the robot script
            print("Dashboard publisher problem (robot script keeps running):", e)
            self._warned = True