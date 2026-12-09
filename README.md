# AI-Powered Autonomous Vacuum Cleaner with Adaptive Floor Robot
UH IMP project (12-week implementation phase) — an autonomous vacuum robot
using LiDAR SLAM, wheel odometry, and CNN-based floor classification <br>
**Progress on Project:** Build and testing complete for viva (2 Dec 2026) — odometry calibrated on the new chassis, SLAM + odometry mapping working, autonomous waypoint following with IR wall sensors working, floor classifier running live and linked to suction control, ArUco dock detection working, Flask dashboard built <br>
**Components:** all bought but yet to asembled the battery bms and other small sesnors <br>
**Key dates:** final report and viva slides submitted, project defence 2 Dec 2026 <br>


## Photos

| Top view | Side view |
|---|---|
| ![Robot overview](Hardware/Assembled%20Hardware/WhatsApp%20Image%202026-12-10%20at%203.09.21%20AM.jpeg) | ![Side view](https://github.com/jovian2026/IMP-AI-VacuumBot/blob/main/Hardware/Assembled%20Hardware/WhatsApp%20Image%202026-12-07%20at%203.13.26%20PM%20(3).jpeg) |
| *Finished robot (top view, IR wall sensors)* | *side: brush roller, dustbin* | 
| ![Blower and open dustbin](Hardware/Assembled%20Hardware/WhatsApp%20Image%202026-12-10%20at%203.22.15%20AM.jpeg) | ![Dashboard](Dashboard.png) |
| *Left Side: blower, open dustbin* | *Flask dashboard with live map, pose and route progress*
| ![SLAM map](Lidar/map_result2.png)|
| *Odometry + LiDAR map from a test run* |

## Hardware
- Raspberry Pi 5 (8GB) — main compute, SLAM, CNN inference, IR sensors, brush motor PWM, Flask dashboard
- Arduino Uno R3 — motor control, encoder reading, closed-loop F/T steps, blower PWM
- Slamtec RPLIDAR A1M8 — SLAM mapping
- Pi Camera Module 2 — floor CNN input and ArUco dock detection
- ArUco marker — printed marker on the docking station, detected by the Pi camera (OpenCV) to get the distance and bearing to the dock
- JGA25-370 DC gear motors x2 (measured 859 ticks/rev), custom treaded wheels with metal couplers, 1 ball caster
- 2x L298N — drive motors (Uno) and brush motor (PWM from the Pi, GPIO18)
- TT motor — brush roller, sweeps debris into the printed dustbin
- Nidec 20N704R310 blower (salvaged) — PWM controlled, no motor driver, printed duct and dustbin with lid and mesh screen
- 4x FC-51 IR sensors — wall detection (GPIO 17/27/22/23)
- ONBO 3S 11.1V 2800mAh LiPo + 3S BMS (XT60), main power kill switch (battery run is future work)
- HW-688 5V 5A step-down (Pi 5) + 3.3V regulator (installed for the battery build, not used in the demo)
- Chassis: round, one-piece 3D print (about 237.5 mm), printed on a Bambu X1C in PLA

**Demo power:** the Pi 5 runs from its own official USB-C supply, and a 12V adapter powers the L298Ns and blower, with the grounds joined by one wire.

## Software Architecture
- `hardware/` — sensor and actuator drivers (lidar, motors, camera, IR sensors)
- `navigation/` — SLAM (BreezySLAM + odometry), waypoint following, IR wall nudging
- `ai/` — CNN floor classifier (Edge Impulse, MobileNetV2), suction control by floor type
- `docking/` — ArUco marker detection (OpenCV) and dock approach
- `app/` — Flask dashboard running on the Pi (live map, pose, route progress)

## How It Works
1. **Odometry:** the Arduino Uno counts both wheel encoders (859 ticks per revolution) and prints `E,millis,left,right` over USB serial. The Pi turns the tick counts into a pose (x, y, heading) using the calibration constants below. Exact distance and angle steps (`F` and `T` commands) run on the Uno.
2. **SLAM:** the RPLIDAR A1M8 scans the room. Each scan is converted to the robot frame (`(180 - angle) % 360`) and fed to BreezySLAM together with the odometry, so the odometry gives the motion guess and the LiDAR corrects the map. The map is only updated from still scans to avoid smearing.
3. **Navigation:** the waypoint follower drives the robot step by step along a route (for example a 4-waypoint loop) using odometry. The LiDAR stops the robot for obstacles ahead, and the 4 FC-51 IR sensors brake it and nudge it away from side walls.
4. **Floor classification:** the Pi Camera Module 2 looks at the floor and the Edge Impulse CNN (MobileNetV2, TFLite on the Pi) classifies it as marble, carpet, wood or concrete. The result is shown as a stable class and a CARPET/HARD mode.
5. **Suction control:** the floor class sets the blower PWM duty: carpet highest, wood and concrete medium, marble lowest (never 100%). The brush roller runs from the second L298N with PWM from the Pi (GPIO18, at least 40% duty) and sweeps debris into the printed bin.
6. **Docking:** the Pi camera detects the ArUco marker on the dock with OpenCV and gives the distance and bearing to it for the approach.
7. **Dashboard:** a Flask server on the Pi serves the web dashboard, which shows the live map, robot pose and route progress. It also has a sensors panel (see below). Open it from a phone or laptop on the same network.

### Sensors panel
The sensors panel is the part of the dashboard that shows the live readings from the robot:
- State of the 4 IR wall sensors (front, back, left, right)
- Floor class from the classifier (carpet or hard)
- Blower and brush duty
- Encoder counts and LiDAR status

The Flask server reads these values from the same shared state the robot code updates, and the page refreshes them every moment so you can see what the robot senses while it drives.

## Calibration Constants (new chassis)
- Ticks per wheel revolution: 859
- Normal profile: 0.230 mm per tick, wheelbase 157 mm, ROLL_FWD_TICKS 50, ROLL_TURN_TICKS 29
- Fast profile (PWM 160 / 130): 0.250 mm per tick, wheelbase 171 mm, ROLL_FWD_TICKS 64, ROLL_TURN_TICKS 34
- Wheel diameter: 65 mm
- LiDAR front angle A0: 179 degrees, angles run clockwise (use `(180 - angle) % 360`)
- LiDAR offset applied in the script (BreezySLAM has no `offset_mm`); currently about 0-30 mm, still to confirm
- Brush motor needs at least 40% PWM duty to turn (does not move at 30%)

## Results So Far
- Floor classifier (marble, carpet, wood, concrete): 96.1% validation (int8), 98.61% test (float32), runs live on the Pi 5 with a stable class and CARPET/HARD mode
- Suction linked to the floor classifier: carpet highest, wood and concrete medium, marble lowest (blower never at 100% duty)
- Odometry verified: 5 forward steps read about 500 mm against a 513 mm tape, 90 degree turns within about 3%
- SLAM tracks odometry within about 1-5% on the lab test loops; the odometry-fed map is cleaner than the lidar-only map
- Waypoint follower reached all 4 waypoints on the home and school routes, and a new autonomous route with the IR wall sensors has been run at home
- ArUco docking marker detected on the Pi camera: stable distance of about 403 mm and bearing of about -2 degrees in testing
- Brush roller sweeps debris into the printed bin

## Known Issues
- Loop closure (g2o/GTSAM) not implemented — SLAM is odometry + LiDAR scan only, tuned for a 2-2.5 m arena (use MAP_METERS 6 and MAX_DIST_MM 4000 for larger areas)
- SLAM can lag odometry by up to about 300 mm after the first step if the robot is touched before the run (needs a still-scan warm-up and a `z` reset before `g`)
- Short turn steps vary by up to about 20%
- Maps show thick or doubled walls from vibration and pose lag
- Encoder wires have come loose before (check both counts)
- LiDAR "Check bit" / "New scan flags mismatch" errors happen on a Raspberry Pi 4 only; the Pi 5 is used for the demo
- Blower at 100% duty is too strong, so the carpet setting stays below full power
- Dashboard sensors panel (IR sensors, floor class, blower/brush duty, encoder and LiDAR status) is not connected to live data yet
- Everything has been tested on the 12V bench supply and adapter, not on battery

## Removed / Changed Scope
- ~~Flutter mobile app~~ — replaced by a Flask dashboard running on the Pi
- ~~Charging station~~ — docking station only (ArUco/QR marker docking with the Pi Camera, no charging circuit)
- ~~IR beacon homing (555 timer)~~ — optional only, not built
- ~~ROS2 / TurtleBot~~ — dropped, SLAM is done in Python with BreezySLAM instead
- ~~Arduino Mega~~ — Arduino Uno is enough for motors and encoders
- ~~Raspberry Pi 4~~ — back on a new Raspberry Pi 5 after the first Pi 5 failed (3.3V short on the board) and the Pi 4 was too slow
- ~~Teachable Machine~~ — floor classifier trained on Edge Impulse
- ~~Pi AI camera / Camera Module 3~~ — not needed, Camera Module 2 is used
- ~~65mm printed-coupler wheels~~ — custom treaded wheels with metal couplers
- ~~Camera dirt classifier~~ — moved to future work
- ~~Sharp GP2Y1010AU0F dust sensor~~ — dropped for lack of time, the brush roller sweeps into the bin instead of dirt-triggered cleaning
- ~~Custom 3D-printed impeller~~ — salvaged 20N704R310 blower with a printed duct

## What's Left (future work)
- [ ] Drive onto the dock using the ArUco marker (detection done, docking move not finished)
- [ ] Dirt detection (dust sensor or camera) and dirt re-clean
- [ ] Map-based coverage planner (lawn-mower route)
- [ ] Battery-powered autonomous run with the BMS and buck converter
- [ ] Loop closure
