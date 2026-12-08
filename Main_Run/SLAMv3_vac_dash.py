## SLAM route follower + dashboard + IR wall guard + floor classifier -> blower + brush roller (everything together)
import glob, time, math, json, serial
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from breezyslam.algorithms import RMHC_SLAM						# SLAM 
from breezyslam.sensors import RPLidarA1 as LaserModel
from rplidar import RPLidar										# lidar libary
from dash_publish import Publisher, read_command, set_extra     # live dashboard
from ir_guard import IRGuard                                    # 4 x FC-51 wall sensors
from floor_suction import FloorSuction, DUTY, DEFAULT_LEVEL, LABELS  # floor camera + blower suction level 
from brush_pwm import Brush                                     # brush roller on GPIO18 (L298N #2)

HERE = Path(__file__).resolve().parent

# ---------- Settings ----------
UNO_PORT = '/dev/ttyACM0'
A0 = 179                      # lidar angle that points at the robot's
LIDAR_OFFSET_MM = 10          # + if the lidar is AHEAD of the wheel axle, - if behind
MM_PER_TICK = 0.230
WHEELBASE_MM = 157.0

# ---------- Area presets: change AREA to switch between places ----------
AREA = "school"               # "home", "school" or "test" (test = one 90 degree turn + 300 mm, to check the turning)
PRESETS = {
    "home":   dict(MAP_METERS=4, MAX_DIST_MM=3000,
                   ROUTE=[(398, 3.1), (0, -82.4), (592, 0), (327.8, -199)]),
    "school": dict(MAP_METERS=6, MAX_DIST_MM=4000,
                   ROUTE=[(1240, -1.1), (1185, 139.7), (0, -181.9), (828.7, -174.1)]),
    "test":   dict(MAP_METERS=4, MAX_DIST_MM=3000,
                   ROUTE=[(0, -300)]),          # turn right 90 degrees, then drive 300 mm
}
MAP_PIXELS = 500
MAP_METERS = PRESETS[AREA]["MAP_METERS"]
SUCTION_ON = True              # send the blower duty to the Uno as S,<percent> (the Uno must understand S, see uno_suction_patch.txt)
HOME_AFTER_ROUTE = False        # True: when the route finishes, go to the ArUco dock by itself (key h does it any time)
BRUSH_ON = True                # run the brush roller while the route runs
BRUSH_PCT = 40                 # brush speed in percent (tune with brush_pwm.py first; start low)
SUCTION_REFRESH_S = 1.0       # the Uno switches the blower off if it hears nothing for 3 s
MIN_SAMPLES = 50              # fewer valid lidar points than this: SLAM is skipped and the pose follows odometry only
REAR_MASK_DEG = 50            # ignore this wide a cone straight behind the robot (you and the cables); 0 = off
SIGMA_XY_MM = 20              # how far SLAM may move the pose away from the wheel odometry per scan (was 40)
SIGMA_THETA_DEG = 3           # same for heading (was 5). Smaller = trust the wheels more
MOVE_WITH_SLAM = True         # True = scan-match while driving (best run so far). False = wheels while driving, tried once and was worse
MAX_POINTS = 360              # BreezySLAM's buffers hold 360 points; more than that corrupts memory and crashes Python
MIN_DIST_MM = 200
MAX_DIST_MM = PRESETS[AREA]["MAX_DIST_MM"]

# ---------- Speed ----------
SPEED = "normal"                # "normal" or "fast"
PROFILES = {
    "normal": dict(DRIVE_PWM=110, TURN_PWM=100, ROLL_FWD_TICKS=50, ROLL_TURN_TICKS=29,
                   MM_PER_TICK=0.230, WHEELBASE_MM=157.0),
    "fast":   dict(DRIVE_PWM=160, TURN_PWM=130, ROLL_FWD_TICKS=64, ROLL_TURN_TICKS=34, #calibrated
                   MM_PER_TICK=0.250, WHEELBASE_MM=171.0),
}
DRIVE_PWM = PROFILES[SPEED]["DRIVE_PWM"]
TURN_PWM = PROFILES[SPEED]["TURN_PWM"]
ROLL_FWD_TICKS = PROFILES[SPEED]["ROLL_FWD_TICKS"]    # step goes too far -> raise, too short -> lower
ROLL_TURN_TICKS = PROFILES[SPEED]["ROLL_TURN_TICKS"]
MM_PER_TICK = PROFILES[SPEED]["MM_PER_TICK"]          # overrides the two values near the top
WHEELBASE_MM = PROFILES[SPEED]["WHEELBASE_MM"]

STEP_MM, STEP_DEG = 100, 15   # manual keys: w/s = 100 mm, a/d = 15 degrees
NAV_STEP_MM = 300             # route follower: longest straight step
NAV_TURN_MAX = 30             # route follower: biggest single turn (small turns let SLAM re-lock between steps)
HEADING_TOL_DEG = 7           # turn only if the heading is off by more than this
GOAL_TOL_MM = 60              # waypoint reached inside this distance
STOP_MARGIN_MM = 150          # stay this far from anything the lidar sees ahead
SETTLE_WAIT_S = 0.6           # pause after each step: SLAM needs ~4 still scans (about 0.5 s) to re-lock
MAX_AVOID = 7                 # IR front wall: back up, turn away and sidestep this many times per waypoint, then stop the route
AVOID_BACK_MM = 130         # how far to reverse (there is no rear sensor, so keep the area behind the robot clear)
AVOID_TURN_DEG = 40          # how far to turn away from the wall
AVOID_FWD_MM = 100            # sidestep distance before aiming at the waypoint again
WARMUP_SCANS = 30             # still scans mapped at the start (and after e) before the robot moves

# ---------- Recorded route (keys n / m / u) ----------
SAVE_FILE = "saved_route.json" if AREA == "home" else f"saved_route_{AREA}.json"
LOAD_SAVED_ROUTE = True      # True = start with the route saved last time instead of the preset
MIN_WP_GAP_MM = 50            # a new waypoint closer than this to the last one is ignored

# ---------- SLAM: one with odometry, one lidar-only ----------
def new_slam(with_sigma):
    kw = dict(map_quality=50, hole_width_mm=150, random_seed=9999)   # hole width for thinner walls
    if with_sigma:
        kw.update(sigma_xy_mm=SIGMA_XY_MM, sigma_theta_degrees=SIGMA_THETA_DEG)             # keep it close to the odometry
    return RMHC_SLAM(LaserModel(), MAP_PIXELS, MAP_METERS, **kw)

slam_odo = new_slam(True)
slam_lid = new_slam(False)
mb_odo = bytearray(MAP_PIXELS * MAP_PIXELS)
mb_lid = bytearray(MAP_PIXELS * MAP_PIXELS)
pub = Publisher(MAP_METERS)

# ---------- IR wall guard (if the sensors cannot be opened the robot still runs on the lidar alone) ----------
try:
    ir = IRGuard().start()
    print("IR guard on: front L/R, left, right")
except Exception as e:
    ir = None
    print("IR guard OFF:", e)

def ir_front():
    return ir is not None and ir.front()

# ---------- Floor classifier -> suction (if the camera or model fails, the blower uses the default level) ----------
try:
    floor = FloorSuction().start()
    print("Floor classifier on")
except Exception as e:
    floor = None
    print("Floor classifier OFF, blower uses the default level:", e)
manual_blower = False            # key b = blower test while the robot is parked
suction_sent, suction_t = -1, 0.0

def suction_duty():
    if not SUCTION_ON or not (navigating or manual_blower):
        return 0
    return floor.duty() if floor is not None else DUTY[DEFAULT_LEVEL]

# ---------- Brush roller (Pi GPIO18 -> L298N #2). If the pin cannot be opened the route still runs without it ----------
try:
    brush = Brush().start()
    print("Brush on GPIO18 ready")
except Exception as e:
    brush = None
    print("Brush OFF:", e)
manual_brush = False             # key v = brush test while the robot is parked
go_home = False                  # key h / dashboard button: stop, release camera and Uno, then run aruco_dock.py

def brush_pct():
    return BRUSH_PCT if (BRUSH_ON and (navigating or manual_brush)) else 0

# ---------- Uno link ----------
ser = serial.Serial(UNO_PORT, 115200, timeout=0.05)
time.sleep(2)                    # the Uno resets when the port opens
ser.reset_input_buffer()
ser.write(b"R\n")
time.sleep(0.3)
ser.reset_input_buffer()

last = None                      # latest (millis, left, right)
prev_odo = None
raw_prev = None
rx = ry = rth = 0.0              # raw dead-reckoned pose: mm, mm, radians
zero = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
busy, busy_since, report_at = False, 0.0, 0.0
fwd_step = False                 # the current Uno step is a forward move (the IR front sensors may stop it)
ir_pub_at = 0.0

def integrate_raw(l, r):
    global raw_prev, rx, ry, rth
    if raw_prev is not None:
        dl = (l - raw_prev[0]) * MM_PER_TICK
        dr = (r - raw_prev[1]) * MM_PER_TICK
        d = (dl + dr) / 2.0
        dth = (dr - dl) / WHEELBASE_MM
        rx += d * math.cos(rth + dth / 2)
        ry += d * math.sin(rth + dth / 2)
        rth += dth
    raw_prev = (l, r)

def drain():
    global last, busy, report_at, last_done
    while ser.in_waiting:
        line = ser.readline().decode(errors='ignore').strip()
        if line in ('D', 'X'):
            busy = False
            last_done = time.time()                  # used by the route follower
            report_at = time.time() + 0.6            # print the poses once it has settled
            continue
        p = line.split(',')
        if len(p) == 4 and p[0] == 'E':
            try:
                t, l, r = int(p[1]), int(p[2]), int(p[3])
            except ValueError:
                continue
            last = (t, l, r)
            integrate_raw(l, r)
    if busy and time.time() - busy_since > 12:
        busy = False

def pose_change():
    """(dxy_mm, dtheta_deg, dt_s) since the last call, or None."""
    global prev_odo
    if last is None:
        return None
    if prev_odo is None:
        prev_odo = last
        return None
    t0, l0, r0 = prev_odo
    t1, l1, r1 = last
    dt = (t1 - t0) / 1000.0
    if dt <= 0:
        return None
    prev_odo = last
    dl = (l1 - l0) * MM_PER_TICK
    dr = (r1 - r0) * MM_PER_TICK
    return ((dl + dr) / 2.0, math.degrees((dr - dl) / WHEELBASE_MM), dt)

def slam_pose():
    sx, sy, sth = slam_odo.getpos()
    half = MAP_METERS * 500.0
    return sx - half, sy - half, sth

def mark_zero():
    global zero
    sx, sy, sth = slam_pose()
    zero = (rx, ry, rth, sx, sy, sth)
    pub.set_origin((rx, ry, rth), slam_odo.getpos())
    print("Zero marked. Press w / a / d, then compare with the tape.")

def report():
    sx, sy, sth = slam_pose()
    zx, zy, zth, zsx, zsy, zsth = zero
    print(f"raw odo: dist={math.hypot(rx - zx, ry - zy):6.1f} mm  th={math.degrees(rth - zth):6.1f} deg"
          f"   |   SLAM: dist={math.hypot(sx - zsx, sy - zsy):6.1f} mm  th={sth - zsth:6.1f} deg")

def reset_map():
    """Fresh blank maps. Use after carrying the robot back to the start mark."""
    global slam_odo, slam_lid, prev_odo, settle, warm
    slam_odo = new_slam(True)
    slam_lid = new_slam(False)
    prev_odo = None
    settle = 0
    warm = WARMUP_SCANS
    mark_zero()
    print("Map reset. Keep the robot and lidar still until SLAM ready.")

# ---------- Driving: exact steps, run on the Uno (click the plot window first) ----------
def move_mm(mm, pwm=DRIVE_PWM):
    global busy, busy_since, fwd_step
    if mm > 0 and ir_front():
        print("IR: wall right in front, forward step refused")
        return
    fwd_step = mm > 0
    ticks = max(0, int(abs(mm) / MM_PER_TICK) - ROLL_FWD_TICKS)
    ser.write(f"F,{ticks if mm >= 0 else -ticks},{pwm}\n".encode())
    busy, busy_since = True, time.time()

def turn_deg(deg, pwm=TURN_PWM):
    global busy, busy_since, fwd_step
    fwd_step = False
    ticks = int(math.radians(abs(deg)) * WHEELBASE_MM / 2 / MM_PER_TICK) - ROLL_TURN_TICKS
    ticks = max(0, ticks)
    ser.write(f"T,{ticks if deg >= 0 else -ticks},{pwm}\n".encode())
    busy, busy_since = True, time.time()

def on_key(event):
    global busy, navigating, manual_blower, manual_brush, go_home
    k = event.key
    if k == 'x':
        ser.write(b"B\n")
        ser.write(b"S,0\n")                 # blower off too
        manual_blower = False
        manual_brush = False
        if brush is not None:
            brush.set(0)                     # brush off too
        busy = False
        navigating = False                   # also cancels a running route
        return
    if k == 'h':                             # go home: search for the ArUco marker and dock (aruco_dock.py)
        ser.write(b"B\n")
        navigating = False
        go_home = True
        print("Going home: stopping here, then aruco_dock.py takes over")
        return
    if k == 'g':
        start_route()                        # run the waypoint route from where the robot stands
        return
    if k == 'z':
        mark_zero()
        return
    if k == 'b' and not navigating:  # blower test on / off while parked
        manual_blower = not manual_blower
        print("Blower test", "ON" if manual_blower else "OFF")
        return
    if k == 'v' and not navigating:  # brush test on / off while parked
        manual_brush = not manual_brush
        print("Brush test", "ON" if manual_brush else "OFF")
        return
    if busy:
        return                       # wait for the current step to finish
    if k == 'e' and not navigating:  # erase the maps and start fresh (robot placed on the start mark)
        reset_map()
        return
    if k == 'n' and not navigating:  # start recording a new route from here
        route_new()
        return
    if k == 'm' and not navigating:  # save a waypoint at the robot's current position
        route_mark()
        return
    if k == 'u' and not navigating:  # remove the last saved waypoint
        route_undo()
        return
    if   k == 'w': move_mm(STEP_MM)
    elif k == 's': move_mm(-STEP_MM)
    elif k == 'a': turn_deg(STEP_DEG)        # left
    elif k == 'd': turn_deg(-STEP_DEG)       # right

# ---------- Waypoint route: key g starts it from where the robot stands, x stops ----------
ROUTE = PRESETS[AREA]["ROUTE"]
navigating, wp_i, targets, last_done = False, 0, [], 0.0
avoid_n, pending_turn, detour = 0, None, False     # IR wall avoidance state

# ---------- Record a route by driving it: n = new, m = save waypoint, u = undo ----------
rec_origin = None                # raw pose (x, y, theta) where n was pressed
rec_points = []                  # waypoints as [forward mm, left mm] from that pose

def _save_route():
    try:
        with open(SAVE_FILE, "w") as f:
            json.dump(rec_points, f)
    except OSError as e:
        print("Could not save the route file:", e)

def route_new():
    global rec_origin, rec_points
    rec_origin = (rx, ry, rth)
    rec_points = []
    print("New route started here. Drive with w/a/d and press m at each waypoint.")

def route_mark():
    global ROUTE
    if rec_origin is None:
        print("Press n first to start a route")
        return
    ox, oy, oth = rec_origin
    dx, dy = rx - ox, ry - oy
    c, s = math.cos(-oth), math.sin(-oth)
    p = [round(dx * c - dy * s), round(dx * s + dy * c)]    # forward mm, left mm
    if rec_points and math.hypot(p[0] - rec_points[-1][0], p[1] - rec_points[-1][1]) < MIN_WP_GAP_MM:
        print("Too close to the last waypoint, ignored")
        return
    rec_points.append(p)
    ROUTE = [tuple(q) for q in rec_points]
    _save_route()
    print(f"Waypoint {len(rec_points)} saved: forward {p[0]} mm, left {p[1]} mm")

def route_undo():
    global ROUTE
    if not rec_points:
        print("No waypoints to remove")
        return
    gone = rec_points.pop()
    ROUTE = [tuple(q) for q in rec_points] if rec_points else PRESETS[AREA]["ROUTE"]
    _save_route()
    print(f"Removed waypoint {len(rec_points) + 1} {tuple(gone)}; {len(rec_points)} left")

if LOAD_SAVED_ROUTE and AREA != "test":     # the test area always uses its own one-point route
    try:
        with open(SAVE_FILE) as f:
            rec_points = json.load(f)
        if rec_points:
            ROUTE = [tuple(q) for q in rec_points]
            print("Loaded saved route:", ROUTE)
    except (OSError, ValueError):
        print("No saved route to load, using the preset")

def run_state():
    if warm > 0:
        return "warming up"
    if navigating:
        return "following route"
    if busy:
        return "moving"
    if targets and wp_i >= len(targets):
        return "route finished"
    return "ready"

def wrap(a):
    return (a + 180) % 360 - 180

def start_route():
    global navigating, wp_i, targets, avoid_n, pending_turn, detour
    avoid_n, pending_turn, detour = 0, None, False
    c, s = math.cos(rth), math.sin(rth)
    targets = [(rx + wx * c - wy * s, ry + wx * s + wy * c) for wx, wy in ROUTE]
    navigating, wp_i = True, 0
    pub.set_origin((rx, ry, rth), slam_odo.getpos())      # path plot restarts at the route start
    print("Route started")

def away_deg(err):
    """Turn (degrees, + = left) that points the robot away from the wall the IR sensors see."""
    s = ir.state()
    if s["FRONT_L"] and not s["FRONT_R"]:
        return -AVOID_TURN_DEG            # wall on the left, turn right
    if s["FRONT_R"] and not s["FRONT_L"]:
        return AVOID_TURN_DEG
    if s["LEFT"] and not s["RIGHT"]:
        return -AVOID_TURN_DEG
    if s["RIGHT"] and not s["LEFT"]:
        return AVOID_TURN_DEG
    return AVOID_TURN_DEG if err >= 0 else -AVOID_TURN_DEG     # both front sensors: turn toward the waypoint side

def nav_step(dists, angs):
    global navigating, wp_i, avoid_n, pending_turn, detour, go_home
    if wp_i >= len(targets):
        navigating = False
        print("Route finished")
        if HOME_AFTER_ROUTE:
            go_home = True
            print("Going home: aruco_dock.py takes over")
        return
    if pending_turn is not None:                     # step 2 of the IR avoidance: turn away
        d, pending_turn, detour = pending_turn, None, True
        turn_deg(d)
        return
    if detour:                                       # step 3: sidestep along the new heading, then aim at the waypoint again
        detour = False
        if not ir_front():
            move_mm(AVOID_FWD_MM)
            return
    gx, gy = targets[wp_i]
    dx, dy = gx - rx, gy - ry
    dist = math.hypot(dx, dy)
    if dist < GOAL_TOL_MM:
        wp_i += 1
        print(f"Reached waypoint {wp_i} of {len(targets)}")
        avoid_n = 0
        if ir is not None:
            ir.reset_nudges()
        return
    err = wrap(math.degrees(math.atan2(dy, dx) - rth))
    if abs(err) > HEADING_TOL_DEG:
        turn_deg(max(-NAV_TURN_MAX, min(NAV_TURN_MAX, err)))      # one turn, sized to the error
        return
    if ir_front():                                   # something the lidar cannot see (too close or too low)
        if avoid_n >= MAX_AVOID:
            navigating = False
            ser.write(b"B\n")
            print(f"IR: wall still ahead after {MAX_AVOID} tries, route stopped")
            return
        avoid_n += 1
        pending_turn = away_deg(err)
        print(f"IR: wall ahead, backing up {AVOID_BACK_MM} mm then turning {pending_turn} deg ({avoid_n}/{MAX_AVOID})")
        move_mm(-AVOID_BACK_MM)
        return
    if ir is not None:
        d = ir.try_nudge()                           # a side sensor sees a wall a few cm away: turn slightly away
        if d:
            print(f"IR: side wall, nudging {d} deg")
            turn_deg(d)
            return
    # lidar: nearest thing straight ahead (+/- 25 degrees)
    ahead = [d for d, a in zip(dists, angs) if a < 25 or a > 335]
    clear = (min(ahead) if ahead else 9999) - STOP_MARGIN_MM
    if clear < 50:
        navigating = False
        ser.write(b"B\n")
        print("Obstacle ahead: route stopped")
        return
    move_mm(min(NAV_STEP_MM, dist, clear))

# ---------- Plot ----------
plt.rcParams['keymap.save'] = []
plt.rcParams['keymap.quit'] = []
plt.ion()
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10, 5))
blank = np.zeros((MAP_PIXELS, MAP_PIXELS))
img_odo = ax1.imshow(blank, cmap='gray', vmin=0, vmax=255)
img_lid = ax2.imshow(blank, cmap='gray', vmin=0, vmax=255)
ax1.set_title('Lidar + odometry')
ax2.set_title('Lidar only')
dot, = ax1.plot([], [], 'ro', markersize=4)
fig.canvas.mpl_connect('key_press_event', on_key)

def as_image(mb):
    return np.frombuffer(mb, dtype=np.uint8).reshape(MAP_PIXELS, MAP_PIXELS)

def refresh():
    slam_odo.getmap(mb_odo)
    slam_lid.getmap(mb_lid)
    img_odo.set_data(as_image(mb_odo))
    img_lid.set_data(as_image(mb_lid))
    x, y, th = slam_odo.getpos()
    scale = MAP_PIXELS / (MAP_METERS * 1000.0)
    dot.set_data([x * scale], [y * scale])

# ---------- Lidar ----------
def lidar_port():
    while True:
        ports = glob.glob('/dev/serial/by-id/*CP210*')
        if ports:
            return ports[0]
        print("Waiting for the lidar...")
        time.sleep(1)

def open_lidar():
    l = RPLidar(lidar_port(), timeout=3)
    l.stop(); time.sleep(0.5)
    l.reset(); time.sleep(1.5)
    l.clean_input()
    l.start_motor(); time.sleep(2)
    return l

print("Keys: z = mark zero, w/s = 100 mm, a/d = 15 deg, g = run route, x = stop (click the plot window first)")
print("Record: n = new route here, m = save waypoint, u = undo last waypoint (then put the robot back on the start mark and press g)")
print("e = fresh map: carry the robot to the start mark, press e, wait for 'SLAM ready', then z and g (never carry it while a map is building)")
print("Suction by floor:", {k: DUTY[v] for k, v in {"marble": "low", "wood": "medium", "concrete": "medium", "carpet": "high"}.items()}, "% | key b = blower test, key v = brush test")
print("Rear mask:", REAR_MASK_DEG, "deg | sigma", SIGMA_XY_MM, "mm", SIGMA_THETA_DEG, "deg | scan matching while driving:", MOVE_WITH_SLAM)
print("Area:", AREA, "| map", MAP_METERS, "m | range", MAX_DIST_MM, "mm | route", ROUTE)
print("Speed:", SPEED, "| PWM", DRIVE_PWM, TURN_PWM, "| rolls", ROLL_FWD_TICKS, ROLL_TURN_TICKS,
      "| nav step", NAV_STEP_MM, "mm | wait", SETTLE_WAIT_S, "s")
lidar = open_lidar()
count = 0
few = 0
settle = 0
warm = WARMUP_SCANS
try:
    while True:
        try:
            for scan in lidar.iter_scans(max_buf_meas=5000):
                drain()
                cmd = read_command()                              # typed on the dashboard
                if cmd == 'x':
                    ser.write(b"B\n"); busy = False; navigating = False; manual_blower = False; manual_brush = False
                    go_home = False
                elif cmd == 'g' and not navigating and not busy and warm == 0:
                    start_route()
                elif cmd == 'e' and not navigating and not busy:
                    reset_map()
                elif cmd and cmd in 'wasdzbvh':                     # manual drive / zero / blower test from the dashboard
                    if cmd in 'wasd' and navigating:
                        pass                                      # no manual driving while a route runs (press STOP first)
                    else:
                        on_key(type('Key', (), {'key': cmd})())   # same code path as the keyboard
                if busy and fwd_step and ir_front():           # a wall appeared mid-step: brake now
                    ser.write(b"B\n")
                    busy = False
                    report_at = time.time() + 0.6
                    print("IR: wall ahead, braked")
                d = suction_duty()                                # blower level for the floor under the camera
                if d != suction_sent or time.time() - suction_t > SUCTION_REFRESH_S:
                    ser.write(f"S,{d}\n".encode())
                    suction_sent, suction_t = d, time.time()
                if go_home:
                    raise KeyboardInterrupt                   # leave the loop; the code at the end starts aruco_dock.py
                if brush is not None:
                    brush.set(brush_pct())                    # off unless the route runs or key v / dashboard test
                if time.time() - ir_pub_at > 1.0:
                    ir_pub_at = time.time()
                    ex = {}
                    if ir is not None:
                        ex["ir"] = ir.state()
                    if floor is not None:
                        fs = floor.state()
                        ex.update(floor=fs["stable"], floor_conf=round(fs["conf"], 2), suction_level=fs["level"])
                        if floor.probs is not None:
                            ex["floor_probs"] = {n: round(float(v), 2) for n, v in zip(LABELS, floor.probs)}
                    ex["suction_pct"] = suction_sent          # what the Uno was told (0 when parked)
                    ex["brush_pct"] = brush.pct() if brush is not None else None
                    set_extra(**ex)                           # shown on the dashboard
                if report_at and time.time() >= report_at:
                    report_at = 0.0
                    report()

                dists, angs = [], []
                for q, a, d in scan:
                    if q > 0 and MIN_DIST_MM < d < MAX_DIST_MM:
                        phi = math.radians((A0 - a) % 360)        # robot frame, left is positive
                        x = d * math.cos(phi) + LIDAR_OFFSET_MM   # lidar is ahead of the axle
                        y = d * math.sin(phi)
                        dists.append(math.hypot(x, y))
                        angs.append(math.degrees(math.atan2(y, x)) % 360)

                if REAR_MASK_DEG > 0:                             # drop the cone behind the robot (180 deg = straight back)
                    ok = [i for i, a in enumerate(angs) if abs(a - 180) > REAR_MASK_DEG / 2]
                    dists = [dists[i] for i in ok]
                    angs = [angs[i] for i in ok]

                if len(dists) > MAX_POINTS:                       # keep evenly spaced points only
                    keep = np.linspace(0, len(dists) - 1, MAX_POINTS).astype(int)
                    dists = [dists[i] for i in keep]
                    angs = [angs[i] for i in keep]

                if navigating and not busy and len(dists) > 20 and time.time() - last_done > SETTLE_WAIT_S:
                    nav_step(dists, angs)                         # next route step

                if len(dists) > MIN_SAMPLES:
                    pc = pose_change()
                    if pc is None:
                        slam_odo.update(dists, scan_angles_degrees=angs)          # first scan
                    else:
                        dxy, dth, dt = pc
                        moving_now = abs(dxy) > 1.0 or abs(dth) > 0.3
                        if moving_now:
                            settle = 4                                            # still scans mapped after it stops
                        if moving_now and not MOVE_WITH_SLAM:
                            pos = slam_odo.position                               # drive on the wheels, no scan matching
                            th = math.radians(pos.theta_degrees)
                            pos.x_mm += dxy * math.cos(th)
                            pos.y_mm += dxy * math.sin(th)
                            pos.theta_degrees += dth
                        elif moving_now or settle > 0 or warm > 0:
                            slam_odo.update(dists, pose_change=pc,                # small pose change every scan
                                            scan_angles_degrees=angs,
                                            should_update_map=not moving_now)     # map only from still scans
                            if not moving_now:
                                settle = max(0, settle - 1)
                                if warm > 0:
                                    warm -= 1
                                    if warm == 0:
                                        print("SLAM ready: press z, then g")
                    slam_lid.update(dists, scan_angles_degrees=angs)              # lidar-only baseline always runs
                else:
                    pc = pose_change()                                                # keep following the wheels
                    if pc is not None:
                        pos = slam_odo.position
                        th = math.radians(pos.theta_degrees)
                        pos.x_mm += pc[0] * math.cos(th)
                        pos.y_mm += pc[0] * math.sin(th)
                        pos.theta_degrees += pc[1]
                    few += 1
                    if few % 10 == 1:
                        print(f"Few lidar points ({len(dists)}): odometry only, {few} scans so far")

                count += 1
                if count % 3 == 0:
                    refresh()
                    pub.tick(state=run_state(), area=AREA, speed=SPEED, mb_odo=mb_odo, mb_lid=mb_lid,
                             map_px=MAP_PIXELS, raw=(rx, ry, rth), slam=slam_odo.getpos(), route=ROUTE,
                             wp_done=wp_i if targets else 0, wp_total=len(ROUTE))
                plt.pause(0.001)
                if not plt.fignum_exists(fig.number):
                    raise KeyboardInterrupt                                       # window closed
        except Exception as e:
            print("Lidar hiccup:", e)
            try:
                lidar.stop()                 # stops scanning, the motor keeps spinning
                lidar.clean_input()
            except Exception:                # the port itself has gone, so reopen it
                try:
                    lidar.stop_motor(); lidar.disconnect()
                except Exception:
                    pass
                time.sleep(1)
                lidar = open_lidar()
except KeyboardInterrupt:
    pass
finally:
    try:
        ser.write(b"B\n")
        ser.write(b"S,0\n")                  # blower off
    except Exception:
        pass
    if floor is not None:
        floor.stop()
    if brush is not None:
        brush.stop()                         # brush off, pin released (the 10 k pull-down holds ENA low)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    for name, s, mb in (("odo", slam_odo, mb_odo), ("lidar", slam_lid, mb_lid)):
        try:
            s.getmap(mb)
            plt.imsave(str(HERE / f"map_{name}_{stamp}.png"), as_image(mb), cmap='gray')
        except Exception:
            pass
    try:
        lidar.stop(); lidar.stop_motor(); lidar.disconnect()
    except Exception:
        pass
    ser.close()
    if ir is not None:
        print("IR detections per sensor:", ir.hits)
        ir.stop()
    pub.log_session(AREA, SPEED, wp_i if targets else 0, len(ROUTE), stamp)
    print("Saved maps:", stamp)

# ---------- Homing: hand over to the tested aruco_dock.py (separate process, so camera and Uno port are free) ----------
if go_home:
    import subprocess, sys
    print("Homing: starting aruco_dock.py (Ctrl+C stops). The dashboard shows offline until it ends.")
    time.sleep(1.5)                                          # let the camera and the Uno port settle
    try:
        subprocess.run([sys.executable, str(HERE / "aruco_dock.py")], cwd=str(HERE))
    except KeyboardInterrupt:
        print("Homing stopped by user")