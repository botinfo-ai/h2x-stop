# Unitree's H2X deploy states on its H2X training model (simulation only)
model: nq 36 nu 29; mass 67.604 kg; mujoco 3.3.7 numpy 2.0.2
xml joint order equals config slot order 0-28: True

## each stand pose at rest, 2 mm start: centre of mass height above the ankle pitch axes
e37cf278: centre of mass 0.922 m up, 0.859 m above the ankle pitch axes; m*g*h = 570 N*m/rad; FixStand ankle pitch kp 2 x 78.5 = 157
96a9c08: centre of mass 0.926 m up, 0.860 m above the ankle pitch axes; m*g*h = 571 N*m/rad; FixStand ankle pitch kp 2 x 800 = 1600

## each state from rest; 6 s watched (stand_then_stop: FixStand 3 s, then Passive, 6 s watched after the press; its times are from the press)
feet mm | config | row | upright at the end | first non-foot touch s, shape | head under 0.5 m s | lowest head point m | steps with a motor's PD past its limit | pelvis z end m | non-foot touch before the press
0.5 | e37cf278 | fixstand | False | 1.725, left_wrist_yaw_collision | 1.685 | 0.086 | 0 | 0.114 | None
0.5 | e37cf278 | passive | False | 0.7, left_wrist_yaw_collision | 0.685 | 0.048 | 0 | 0.118 | None
0.5 | 96a9c08 | fixstand | True | None, None | None | 1.604 | 0 | 1.002 | None
0.5 | 96a9c08 | passive | False | 0.87, torso2_collision | 0.755 | 0.047 | 0 | 0.093 | None
0.5 | 96a9c08 | stand_then_stop | False | 0.715, right_wrist_yaw_collision | 1.145 | 0.057 | 10 | 0.104 | None
2 | e37cf278 | fixstand | False | 1.75, left_wrist_yaw_collision | 1.705 | 0.079 | 0 | 0.114 | None
2 | e37cf278 | passive | False | 0.71, left_wrist_yaw_collision | 0.685 | 0.052 | 0 | 0.115 | None
2 | 96a9c08 | fixstand | True | None, None | None | 1.604 | 0 | 1.004 | None
2 | 96a9c08 | passive | False | 0.875, torso2_collision | 0.755 | 0.038 | 0 | 0.092 | None
2 | 96a9c08 | stand_then_stop | False | 0.735, right_wrist_yaw_collision | 0.88 | 0.065 | 4 | 0.123 | None
5 | e37cf278 | fixstand | False | 1.75, left_wrist_yaw_collision | 1.71 | 0.082 | 0 | 0.114 | None
5 | e37cf278 | passive | False | 0.71, right_wrist_yaw_collision | 0.685 | 0.041 | 0 | 0.119 | None
5 | 96a9c08 | fixstand | True | None, None | None | 1.604 | 0 | 1.002 | None
5 | 96a9c08 | passive | False | 0.805, left_wrist_yaw_collision | 0.755 | 0.052 | 0 | 0.091 | None
5 | 96a9c08 | stand_then_stop | False | 0.715, right_wrist_yaw_collision | 0.85 | 0.056 | 6 | 0.111 | None

## cross-check: the same rows, 2 mm start, PD computed explicitly every 0.001 s (1 kHz) instead of implicitly at 0.005 s
config | row | upright at the end | head under 0.5 m s | steps with a motor's PD past its limit
e37cf278 | fixstand | False | 1.683 | 0
e37cf278 | passive | False | 0.68 | 0
96a9c08 | fixstand | True | None | 0
96a9c08 | passive | False | 0.747 | 0
96a9c08 | stand_then_stop | False | 0.714 | 0

## e37cf278 FixStand at its own pose, ankle pitch and roll kp raised (all else as e37cf278), 2 mm start
ankle kp | upright at 6 s | head under 0.5 m s | steps with a motor's PD past its limit
78.5 | False | 1.705 | 0
120 | False | 1.895 | 0
160 | False | 2.09 | 0
200 | False | 2.215 | 0
250 | False | 2.695 | 0
300 | False | 3.005 | 0
350 | False | 3.81 | 0
400 | False | 3.2 | 0
500 | False | 3.01 | 0
800 | False | 2.665 | 0
lowest ankle kp in the sweep that stays upright 6 s: none

Simulation only: Unitree's training model (no head joints, 67.6 kg), Unitree's deploy gains with the training torque limits, standing free on a floor from rest. No real robot.
