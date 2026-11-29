# AI-Powered Autonomous Vacuum Cleaner with Adaptive Floor Robot
6-month UH IMP project — an autonomous vacuum robot
using LiDAR SLAM, wheel odometry, and CNN-based floor classification <br>
**Progress on Project:** Build and testing phase (30 Nov 2026) — odometry calibrated on the new chassis, SLAM + odometry mapping working, autonomous waypoint following working, floor classifier running live, ArUco dock detection working, Flask dashboard built <br>
**Components:** all bought and assembled <br>
**Key dates:** final report submitted, viva slides 30 Nov, project defence 2 Dec 2026 <br>

## Hardware
- Raspberry Pi 5 (8GB) — main compute, SLAM, CNN inference, IR sensors, Flask dashboard
- Arduino Uno R3 — motor control, encoder reading, closed-loop F/T steps, blower PWM
- Slamtec RPLIDAR A1M8 — SLAM mapping
- Pi Camera Module 2 — floor CNN input and ArUco dock detection
- JGA25-370 DC gear motors x2 (measured 859 ticks/rev), custom treaded wheels with metal couplers, 1 ball caster
- 2x L298N — drive motors (Uno) and brush motor (PWM from the Pi)
- TT motor — brush roller
- Nidec 20N704R310 blower (salvaged) — PWM controlled, no motor driver, printed duct and dustbin
- ONBO 3S 11.1V 2800mAh LiPo + 3S BMS (XT60), main power kill switch
- HW-688 5V 5A step-down (Pi 5) + 3.3V regulator
- 4x FC-51 IR sensors — wall detection (GPIO 17/27/22/23)
- Sharp GP2Y1010AU0F — dust sensor
- Chassis: round, one-piece 3D print (about 237.5 mm), printed on a Bambu X1C in PLA

## Software Architecture
- `hardware/` — sensor and actuator drivers (lidar, motors, camera, sensors)
- `navigation/` — SLAM (BreezySLAM + odometry), waypoint following, PID control
- `ai/` — CNN floor classifier (Edge Impulse, MobileNetV2), suction control by floor type
- `app/` — Flask dashboard running on the Pi (live map, pose, route progress)

## Calibration Constants (new chassis)
- Ticks per wheel revolution: 859
- Normal profile: 0.230 mm per tick, wheelbase 157 mm, ROLL_FWD_TICKS 50, ROLL_TURN_TICKS 29
- Fast profile (PWM 160 / 130): 0.250 mm per tick, wheelbase 171 mm, ROLL_FWD_TICKS 64, ROLL_TURN_TICKS 34
- Wheel diameter: 65 mm
- LiDAR front angle A0: 179 degrees, angles run clockwise (use `(180 - angle) % 360`)
- LiDAR offset applied in the script (BreezySLAM has no `offset_mm`); currently about 0-30 mm, still to confirm

## Results So Far
- Floor classifier (marble, carpet, wood, concrete): 96.1% validation (int8), 98.61% test (float32), runs live on the Pi 5
- Odometry verified: 5 forward steps read about 500 mm against a 513 mm tape, 90 degree turns within about 3%
- SLAM tracks odometry within about 1-5% on the lab test loops; the odometry-fed map is cleaner than the lidar-only map
- Waypoint follower reached all 4 waypoints on the home route and the school route
- ArUco docking marker detected on the Pi camera (distance and bearing)
- Blower suction logic works on the Arduino with different PWM duty settings per floor type

## Known Issues
- Loop closure (g2o/GTSAM) not implemented — SLAM is odometry + LiDAR scan only, tuned for a 2-2.5 m arena (use MAP_METERS 6 and MAX_DIST_MM 4000 for larger areas)
- SLAM can lag odometry by up to about 300 mm after the first step if the robot is touched before the run (needs a still-scan warm-up and a `z` reset before `g`)
- Timed key presses can't hit an exact distance; short turn steps vary by up to about 20%
- Maps show thick or doubled walls from vibration and pose lag
- Left-turn steps sometimes look erratic; encoder wires have come loose before (check both counts)
- LiDAR "Check bit" / "New scan flags mismatch" errors happen on a Raspberry Pi 4 only; the Pi 5 is used for the demo
- Blower at 100% duty is too strong, so carpet setting stays below full power
- Dashboard sensors panel is not connected yet
- Everything has been tested on the 12V bench supply, not on battery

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
- ~~Camera dirt classifier~~ — moved to future work, Sharp dust sensor used for dirt detection instead
- ~~Custom 3D-printed impeller~~ — salvaged 20N704R310 blower with a printed duct

## What's Left
- [ ] Drive onto the dock using the ArUco marker (detection done, docking move still to do)
- [ ] Link the floor classifier on the Pi to the blower control on the Arduino
- [ ] Connect the sensors panel on the dashboard
- [ ] IR wall sensor thread (brake on walls, nudge away from side walls)
- [ ] Map-based coverage planner (lawn-mower route) and dirt re-clean
- [ ] Battery-powered autonomous run (future work, only if time permits at the presentation)
- [ ] Loop closure (future work)
- [ ] Viva slides (30 Nov), project defence (2 Dec)
