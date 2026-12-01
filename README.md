# AI-Powered Autonomous Vacuum Cleaner with Adaptive Floor Robot
6-month UH IMP project — an autonomous vacuum robot
using LiDAR SLAM, wheel odometry, and CNN-based floor classification <br>
**Progress on Project:** Build and testing complete for the defence (2 Dec 2026) — odometry calibrated on the new chassis, SLAM + odometry mapping working, autonomous waypoint following with IR wall sensors working, floor classifier running live and linked to suction control, ArUco dock detection working, Flask dashboard built <br>
**Components:** all bought and assembled <br>
**Key dates:** final report and viva slides submitted, project defence 2 Dec 2026 <br>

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

## Calibration Constants (new chassis)
- Ticks per wheel revolution: 859
- Normal profile: 0.230 mm per tick, wheelbase 157 mm, ROLL_FWD_TICKS 50, ROLL_TURN_TICKS 29
- Fast profile (PWM 160 / 130): 0.250 mm per tick, wheelbase 171 mm, ROLL_FWD_TICKS 64, ROLL_TURN_TICKS 34
- Wheel diameter: 65 mm
- LiDAR front angle A0: 179 degrees, angles run clockwise (use `(180 - angle) % 360`)
- LiDAR offset applied in the script (BreezySLAM has no `offset_mm`); currently about 0-30 mm, still to confirm
- Brush motor needs at least 40% PWM duty to turn (does not
