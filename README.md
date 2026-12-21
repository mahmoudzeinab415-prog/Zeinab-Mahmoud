# 4-DOF SCARA Robot (RPRR) | Team Project, GIU Robotics

Design based on the HowToMechatronics open-source SCARA robot. CAD files and the original wiring diagram are not included.

**My contribution:** design modifications, hardware assembly and running, troubleshooting, and Simscape/Simulink simulation.

## Overview
| Joint | Type | Actuator | Transmission |
|---|---|---|---|
| q1 base | Revolute | NEMA 17 | GT2 belts, 20:1 |
| q2 vertical | Prismatic | NEMA 17 | Lead screw, 8 mm/rev |
| q3 elbow | Revolute | NEMA 17 | GT2 belts, 16:1 |
| q4 wrist | Revolute | NEMA 17 | GT2 belt, 4.5:1 |
| Gripper | n/a | MG996R servo | Linkage |

Control: Arduino UNO, CNC Shield V3, 4x A4988 drivers (quarter-step), 12 V supply, 4 limit switches for homing.

## Kinematics
DH parameters (L1 = 430, L2 = 217, L3 = 144, L4 = 77.5 mm):

| Joint | theta | d | a | alpha |
|---|---|---|---|---|
| 1 | q1 | L1 | 0 | 0 |
| 2 | 180 deg | q2 | L2 | 0 |
| 3 | q3 | 0 | L3 | 0 |
| 4 | q4 | -L4 | 0 | 0 |

Forward kinematics:
```
x = -L2 cos(q1) - L3 cos(q1+q3)
y = -L2 sin(q1) - L3 sin(q1+q3)
z = L1 + q2 - L4
phi = q1 + q3 + q4 + 180
```
Inverse kinematics:
```
q2 = z - L1 + L4
cos(q3) = (x^2 + y^2 - L2^2 - L3^2) / (2 L2 L3)
q1 = atan2(-y, -x) - atan2(L3 sin(q3), L2 + L3 cos(q3))
q4 = phi - 180 - q1 - q3
```
Verification: for q = (30 deg, 50 mm, 60 deg, -20 deg), the inverse solution recovered all four joint values exactly.

## Trajectory planning
Two trajectories with quintic time scaling (zero velocity and acceleration at both ends):
- **Task space:** straight line A to B at constant height and orientation, then straight down 100 mm.
- **Joint space:** all four joints move together from q0 to qf in 6 s.

Results: inverse kinematics error about 1e-13 mm, all joints within limits. Peak joint speeds: 30.2 deg/s (q1), 31.3 mm/s (q2), 23.1 deg/s (q3), 32.9 deg/s (q4).

## Simulation
- MATLAB script computes both trajectories and plots them.
- Simscape Multibody 3D model plays the planned motions.

## Firmware
Arduino sketch (AccelStepper, Servo): homing, forward/inverse kinematics, joint-space and task-space moves, serial commands (`HOME`, `J`, `P`, `TRAJ1`, `TRAJ2`, `WHERE`).

## Status
Firmware compiles for the Arduino UNO. Calibration and full trajectory tests on the robot are in progress.

## Files
- `SCARA_MS3.ino`: control firmware
- `scara_ms3_trajectories.m`: trajectory generation and plots
- `images/`: robot photos and plots

## Videos
Robot tests: https://drive.google.com/drive/folders/18pc0L9AVsQpU3J0AGS5_A8SgH-LCYQKo?usp=sharing
