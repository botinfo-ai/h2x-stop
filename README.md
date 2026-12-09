# h2x-stop: the stops on Unitree's H2X model, standing at rest (simulation)

On 2026-11-25 Unitree added an H2X robot to its public training repo,
[unitreerobotics/unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/f954f6e28d214153a340e43e475853cbcc16df88)
(commits `e59c6f9` and `f954f6e`, both titled "add h2 and h2x robot"; `f954f6e` was still the tip of main on 2026-11-30).
It added a MuJoCo model, `src/assets/robots/unitree_h2x/xmls/h2x.xml` (a free-floating base and 29 hinge joints: 12 leg,
3 waist, 14 arm; the head is fixed), its training actuators in `h2x_constants.py` (L29: "Effort limits follow the
official H2X URDF") and training configs in `src/tasks/velocity/config/h2x/`. On 2026-12-08 the H2X model folder
(`src/assets/robots/unitree_h2x/`) was the same at `f954f6e`, at main's tip `2d393b4` (whose only change since
`f954f6e` is to `README.md` and `README_zh.md`) and at the tip of branch `supermimic`, `96a9c08`.

The model is not the product page. Unitree's own [H2-X page](https://www.unitree.com/H2-X) (read 2026-11-30) lists
approx. 170 cm, 65+ kg, 31 degrees of freedom (leg 6, single arm 7, waist 3, head 2), maximum leg joint torque 300 N.m
and maximum arm joint torque 150 N.m. The repo's model has 29 hinge joints (no head joints), a mass of 67.6 kg, and
training effort limits of at most 248 N*m on a leg joint (`h2x_constants.py` L45) and 111 N*m on an arm joint (L79).
The results below are about this model, not the robot Unitree sells.

The maker's own URDF has since moved away from it. In Unitree's
[unitree_ros](https://github.com/unitreerobotics/unitree_ros/commit/ed3803887b2690d445b534084df0c50d7507d76a), commit
`ed38038` ("update h2x inertial", 2026-11-27) changed 33 lines of `robots/h2x_description/h2x.urdf`: its 50 link masses
summed 67.604 kg before and 70.287 kg after (read 2026-12-05). The training model used here still sums to 67.604 kg.

**Controllers.** At `f954f6e` the repo held no trained H2X controller: that commit has no `.onnx`, `.pt` or `.pth`
file for any robot, and `deploy/robots/` has folders for a2, g1, g1_23dof, go2, h1_2, h2 and r1, none for the H2X.
H2X controllers came later, on branch `supermimic` of the same repo:

- [`e37cf278`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/e37cf27829b0813d55f78e1629c12135e4c0e80a)
  ("add h2x supermimic deploy", dated 2026-12-05 17:07 UTC, which is 2026-12-06 01:07 in its +0800 time stamp) added
  `deploy/robots/h2x/`: a C++ deploy program with three states (Passive, FixStand and Mimic) and a trained
  motion-tracking policy, `deploy/robots/h2x/config/policy/mimic/walk1_subject2/exported/policy.onnx` (48,242,706
  bytes). Unitree has since rewritten the branch: on 2026-12-08 `e37cf278` was on no branch of the repo, so GitHub may
  stop serving it.
- [`96a9c08`](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/96a9c08fc7d030ea72e39d20ea59602de550403e), the
  branch tip on 2026-12-08 (the branch's history since `f954f6e` now runs from `a9999ca`, dated 2026-12-06 +0800, to
  `96a9c08`, dated 2026-12-08 +0800): Passive, FixStand and ten SuperMimic motions that share one policy
  (`deploy/robots/h2x/config/policy/supermimic/100style/exported/policy_motion.onnx`), with new FixStand gains and pose.

Nothing here runs a policy, so nothing here walks. We put the model on the floor at rest and switched it to the motor
states a stop can leave a humanoid in, then watched: first (2026-11-29) three states from the training files, then
(2026-12-08) the stand and stop states of both versions of Unitree's H2X deploy config, with the gains each gives them.

This is the public simulation model only. It says nothing about how a real H2X behaves when stopped (see "Limits").

## Run it (one command, about 15 seconds)

~~~
pip install numpy==2.0.2 mujoco==3.3.7
./run.sh
~~~

`run.sh` fetches the H2X model folder from unitree_rl_mjlab at `f954f6e` (a sparse git clone into `in-h2x/` next to it;
git reports a detached HEAD there, which is expected) and copies `deploy/robots/h2x/config/config.yaml` out of
`96a9c08` and, while GitHub still serves it, out of `e37cf278`. `h2x_deploy_stop.py` carries both configs' gain and pose
lists and stops if a fetched `config.yaml` differs from them (`out/config_check.md` says what was checked); if GitHub no
longer serves `e37cf278`, the run uses the copied e37cf278 lists unchecked and says so. It runs
[`h2x_stop.py`](h2x_stop.py) and [`h2x_deploy_stop.py`](h2x_deploy_stop.py), writes your printouts to `out/`, and
prints one line such as:

~~~
BOTINFO-RESULT h2x-stop | first non-foot touch over 3 starts: fixstand_hold left_wrist_yaw at 1.6-1.62 s; passive_kd3 torso2 at 0.8-0.815 s; power_cut right_wrist_yaw/torso2 at 1.145-1.295 s | rows d1099445 | published d1099445 MATCH | Unitree H2X deploy states: e37cf278 fixstand: upright 0 of 3, head under 0.5 m at 1.685-1.71 s; e37cf278 passive: upright 0 of 3, head under 0.5 m at 0.685 s; 96a9c08 fixstand: upright 3 of 3; 96a9c08 passive: upright 0 of 3, head under 0.5 m at 0.755 s; 96a9c08 stand_then_stop: upright 0 of 3, head under 0.5 m at 0.85-1.145 s after the press | rows 362baab5 | published 362baab5 MATCH | mujoco 3.3.7 numpy 2.0.2 | Darwin arm64 py3.9.6
~~~

`MATCH` means your machine printed every line of the published printout,
[`results/2026-12-05-h2x_stop.md`](results/2026-12-05-h2x_stop.md) and
[`results/2026-12-08-h2x_deploy_stop.md`](results/2026-12-08-h2x_deploy_stop.md).
On 2026-12-08 we got `MATCH` on both with MuJoCo 3.3.7 and numpy 2.0.2 on an Apple silicon Mac (Python 3.9.6), from a
fresh clone of Unitree's repo, both with `e37cf278` fetched and with it left out.
Another OS, CPU or library build can change the last digits; the line then says `DIFFERENT` and carries your numbers.
Nothing is sent anywhere. If you want to tell us what you got, paste the line in an issue.

## The three states (2026-11-29)

| Row | Motors | Where it comes from |
|---|---|---|
| `fixstand_hold` | every joint held at the home pose with the training's gains (legs kp 200 / kd 4, ankles 40 / 2, waist 150 / 3, arms 40 / 2, wrist pitch and yaw 20 / 1) and torque limits | `h2x_constants.py`. Unitree's **H2** deploy ends its FixStand state in this same pose with these same gains (`deploy/robots/h2/config/config.yaml` L30-61; FixStand ramps there over 3 s, `ts: [0, 3]` L50; we start in the pose)[^h2] |
| `passive_kd3` | kp 0 and kd 3 on all 29 motors | the Passive state of Unitree's **H2** deploy (`config.yaml` L11-29; `deploy/include/FSM/State_Passive.h` L35-36 sets kp 0 and kd from the config). Its FixStand and Velocity states go to Passive on LT + B (`config.yaml` L32, L62-64). The H2X had no deploy folder at `f954f6e`, so we applied the H2's gains; both versions of Unitree's later H2X deploy config set the same kp 0 and kd 3 on these 29 motors (below) |
| `power_cut` | no motor torque at all (kp 0, kd 0) | a loss of motor power with no brake modelled |

[^h2]: The same pose joint by joint, not slot by slot: the H2's slots (and its model, `unitree_h2/xmls/h2.xml`) list
ankle roll before ankle pitch, so its pose row reads `-0.25, 0, 0, 0.5, 0, -0.25` per leg, while the H2X model lists
ankle pitch before ankle roll. Both put -0.25 rad on ankle pitch and 0 on ankle roll, as `HOME_KEYFRAME` does.

The H2 deploy's `config.yaml` has 31 motor slots (L10: "Motor slots 0-28 are the body joints; 29 and 30 are head pitch
and yaw"); the H2X model has no head joints, so only slots 0-28 apply.

## The start

The training's home keyframe (`h2x_constants.py` L110-122: base at 1.01 m; hip pitch -0.25, knee 0.5, ankle pitch
-0.25, shoulder pitch 0.35, shoulder roll +/-0.18, elbow 0.87 rad), at rest. At 1.01 m the lowest foot point is 12.6 mm
above the floor, so the script lowers the robot until its feet are 0.5, 2 or 5 mm above it (three starts) and lets go.
The centre of mass is at x 0.015 m, between the foot shapes (x -0.105 to 0.144 m). Model mass 67.604 kg.

## What happened (2026-11-29 test)

All 9 runs (3 states x 3 starts) ended on the floor: none was upright at 6 s (pelvis above 0.6 m and tilted under 30
degrees). "Head" is the collision mesh `torso2_collision`, which is the `head_yaw_link` mesh fixed on `torso_link`
(`h2x.xml` L154); the head point is that geom's position, 1.607 m above the floor at the start, and its speed is taken
at that point.

| State | First shape other than a foot on the floor (3 starts) | Head under 0.5 m | Head speed at that first touch | Highest head speed | Pelvis height at 6 s |
|---|---|---|---|---|---|
| `fixstand_hold` | left wrist (`left_wrist_yaw_collision`) at 1.600-1.620 s, 3 of 3 | 1.545-1.565 s | 6.60-6.64 m/s | 6.99-7.04 m/s | 0.118 m |
| `passive_kd3` | the head (`torso2_collision`) at 0.800-0.815 s, 3 of 3 | 0.635-0.640 s | 3.90-3.96 m/s | 5.85-5.87 m/s | 0.095-0.097 m |
| `power_cut` | right wrist at 1.145 s and 1.210 s (5 and 2 mm starts), the head at 1.295 s (0.5 mm start) | 1.130-1.255 s | 2.49-4.47 m/s | 4.39-4.47 m/s | 0.283-0.290 m |

Per run, in [`results/2026-12-05-h2x_stop.md`](results/2026-12-05-h2x_stop.md) and
[`results/2026-11-29-results.json`](results/2026-11-29-results.json).

What we read from it (our reading, simulation only):

- **Holding the pose with the training's gains did not hold the robot up.** The model tipped over and its head point
  passed 0.5 m at about 1.55 s in all three starts. Unitree's 2026-12-08 FixStand does keep this model standing, with
  leg gains 2.2 to 2.85 times and ankle gains 20 times the training's (next section).
- **Under the H2 deploy's Passive gains, the head was the first thing to touch the floor**, at 0.80-0.815 s in 3 of 3
  starts, at about 3.9 m/s.
- **The damping in Passive did not slow the fall here.** The head went under 0.5 m 0.49-0.62 s sooner under Passive
  (kd 3) than with no torque at all, and the two ended in different poses (pelvis 0.10 m vs 0.29 m). Which shape lands
  first after a power cut changed with a 1.5 mm change of start height, so only the Passive and hold rows are stable
  across our starts.

## Unitree's H2X deploy states, two versions (2026-12-08 test)

Both versions' `deploy/robots/h2x/config/config.yaml` give Passive kp 0 and kd 3 on the 29 body motors and kd 1 on the
two head motors (e37cf278 L12-30; 96a9c08 L52-70); `deploy/include/FSM/State_Passive.h` (L29-40, the same file in both)
sets kp 0 and the config's kd. FixStand ramps every joint from where it is to its stand pose over 3 s (`ts: [0, 3]`;
`deploy/include/FSM/State_FixStand.h` L24-59, the same in both). What differs:

| | `e37cf278` (2026-12-05 UTC, now on no branch) | `96a9c08` (branch tip, 2026-12-08) |
|---|---|---|
| FixStand kp: hip pitch / hip roll, hip yaw, knee / ankle pitch, ankle roll | 220 / 284.88 / 78.5 (L35-42) | 440 / 569.77 / 800 (L90-97) |
| FixStand kd, same joints | 15 / 18.14 / 5 (L43-50) | 30 / 36.272 / 51.2 (L98-105) |
| FixStand pose, per leg | hip pitch -0.2, knee 0.4, ankle pitch -0.2 rad (L54-61) | hip pitch about -0.20, knee about 0.34, ankle pitch -0.16 to -0.17, with hip roll and ankle roll near +/-0.07 rad (L107-117) |
| Into Passive by button | LT + B from FixStand (L33) and from Mimic (L65) | LT + B from FixStand (L79) and from each SuperMimic state (e.g. L178); its README's key table gives L2 + B as "Any state → Passive (damping)" (`README.md` L302) |
| Out of a motion by itself | Mimic to Passive past 1.0 rad of tilt (`deploy/robots/h2x/src/State_Track.cpp` L171-173, `deploy/include/isaaclab/envs/mdp/terminations.h` L13-19); to FixStand at the motion's end (`State_Track.cpp` L160-170) or on RT + B (L66) | SuperMimic to Passive past `tilt_grav_z: -0.5` (L124) or when the pelvis is more than 60° from the reference for 5 frames (`README.md` L380-381); to FixStand when the motion ends (L122) |
| Lost state messages | every state to Passive (`deploy/include/FSM/FSMState.h` L47-52) | to Passive when there is no `rt/lowstate` for 1 s (`README.md` L379) |
| Hanging the robot | `deploy/robots/h2x/README.md` says nothing about it; the repo's main README (L165 at `f954f6e`) says "Start the robot in suspended state" | `README.md` L355-368: power on hanging on the gantry, stand while it hangs, then lower it and "keep the rope slack but attached"; L309: "keep it on a gantry or safety rope, and be ready to press **L2 + B**" |

96a9c08's config explains its FixStand (L72-76): "Position-controlled stand that holds H2X up by itself (no policy) ...
the legs are stiff enough for 67.6 kg (ankle stiffness of both feet > m*g*h ~ 600 Nm/rad) ... In simulation it stands
indefinitely and rejects 80 N torso pushes". Our own numbers on the training model give a similar m*g*h: at either
stand pose the centre of mass sits 0.859-0.860 m above the ankle pitch axes, so m*g*h is about 570 N*m/rad; e37cf278's
two ankle pitch gains add up to 157, 96a9c08's to 1,600.

`h2x_deploy_stop.py` runs each version's states on the training model, standing free on the floor at rest, feet 0.5, 2
or 5 mm up (three starts):

- `fixstand`: starts in that version's FixStand pose and holds it with its FixStand gains, 6 s.
- `passive`: starts in that version's FixStand pose, then kp 0 and kd 3, 6 s.
- `stand_then_stop` (96a9c08 only, since its FixStand stands): FixStand for 3 s, then Passive (what L2 + B does), 6 s
  watched after the press; times are from the press.

| Config | Row | Upright at the end | First shape other than a foot on the floor | Head under 0.5 m | Cross-check at 1 kHz (2 mm start): head under 0.5 m |
|---|---|---|---|---|---|
| e37cf278 | `fixstand` | 0 of 3 | left wrist, 1.725-1.75 s | 1.685-1.71 s | 1.683 s |
| e37cf278 | `passive` | 0 of 3 | a wrist, 0.70-0.71 s | 0.685 s | 0.68 s |
| 96a9c08 | `fixstand` | 3 of 3 (lowest head point 1.604 m, pelvis 1.002-1.004 m at 6 s) | none | never | stayed upright |
| 96a9c08 | `passive` | 0 of 3 | the head at 0.87-0.875 s (0.5 and 2 mm), the left wrist at 0.805 s (5 mm) | 0.755 s | 0.747 s |
| 96a9c08 | `stand_then_stop` | 0 of 3 (no touch but the feet before the press) | right wrist, 0.715-0.735 s after the press | 0.85-1.145 s after the press | 0.714 s after the press |

In every `fixstand` row no motor's PD asked past its torque limit; in `stand_then_stop` 4 to 10 steps did, all after
the press. We also raised only e37cf278's ankle pitch and roll kp (78.5, 120, 160, 200, 250, 300, 350, 400, 500, 800;
all else as e37cf278, 2 mm start): none stayed up (head under 0.5 m between 1.705 and 3.81 s), so on this model
e37cf278's other leg gains were not enough either. Per run, in
[`results/2026-12-08-h2x_deploy_stop.md`](results/2026-12-08-h2x_deploy_stop.md) and
[`results/2026-12-08-deploy_results.json`](results/2026-12-08-deploy_results.json).

What we read from it (our reading, simulation only):

- **Unitree's 2026-12-08 FixStand stands; its 2026-12-05 one did not.** On the training model, standing free from rest,
  96a9c08's FixStand stayed up 6 s in 3 of 3 starts; e37cf278's had the head point under 0.5 m about 1.7 s in.
- **Unitree's stop button folds the standing robot.** L2 + B (Passive) pressed after 3 s of 96a9c08's FixStand: the
  right wrist was the first thing to touch the floor 0.715-0.735 s after the press, and the head point was under 0.5 m
  0.85-1.145 s after it (0.714 s in the 1 kHz cross-check). Unitree's 96a9c08 README has the robot stand on the floor
  with its rope "slack but attached" (L367-368); we test the model with no rope.

## Physics

Set as the training config sets them where the repo does: timestep 0.005 s and solver iterations 10 / line-search 20
(`src/tasks/velocity/velocity_env_cfg.py` L479-481), the implicitfast integrator (mjlab's default:
`src/mjlab/sim/sim.py` L103 at tag v1.6.0, the version this commit pins in `requirements/runtime.in` L2), armature 0.01
on every joint and the actuator gains and torque limits of `h2x_constants.py`. Collisions as its `FULL_COLLISION`
config (`h2x_constants.py` L132): all `*_collision` geoms collide, self-collisions included; the ten foot shapes
(spheres and boxes) use condim 3, friction 0.6 and priority 1, every other shape condim 1. We added a flat floor plane
(condim 3). Both scripts check the model has 29 hinge joints and a mass of 67.6 kg before they run.

Each motor's PD law, kp * (target - q) - kd * dq clipped to the training torque limit, is a MuJoCo position actuator
integrated implicitly, in both scripts (the training's actuators are position actuators too: `h2x_constants.py` L30,
`BuiltinPositionActuatorCfg`). As a check, `h2x_deploy_stop.py` runs every deploy row again (2 mm start) with the PD
computed explicitly every 0.001 s (1 kHz) instead: every row is upright or fallen as in the main run.

## Limits

- One public simulation model, standing at rest from a set pose. No real robot.
- No policy is run: neither e37cf278's Mimic policy nor 96a9c08's SuperMimic policy. So this does not test a stop
  pressed mid-motion; the same states can be applied mid-motion once a policy runs in this setup.
- This is Unitree's training model. 96a9c08 also adds its own simulation model for the deploy,
  `deploy/robots/h2x/sim/h2x.xml` (with the two head joints) and `deploy/robots/h2x/sim/actuators.json` (its own
  armature and torque limits, e.g. 262 N*m for waist roll and pitch where the training file has 180). We did not run
  it, and we did not test Unitree's 80 N push claim.
- The deploy rows use the deploy gains with the training model's torque limits (the deploy config sets none).
- Unitree's training pins mujoco 3.11.0 (`requirements/runtime.in` L3 at `f954f6e`); we ran MuJoCo 3.3.7.
- The 2026-11-29 Passive row used the H2's gains; both H2X deploy configs set the same kp 0 and kd 3 on these 29
  motors, plus kd 1 on the two head motors this model does not have.
- The model's joint friction, damping and contact parameters are Unitree's simulation values, not measured on a robot
  by us. A real robot may brake or lock joints when power is cut; this model has no brakes.
- First-touch times are measured at the 0.005 s step.

## Files

- `h2x_stop.py`: the 2026-11-29 test (numpy and mujoco only; reads the model folder you give it, writes `h2x_stop.md`
  and `results.json` to the output folder).
- `h2x_deploy_stop.py`: the 2026-12-08 test of both versions of Unitree's H2X deploy states (writes
  `h2x_deploy_stop.md`, `deploy_results.json` and `config_check.md`).
- `run.sh`: fetch the model and the deploy configs at their pinned commits, run both, print the result line.
- `result_line.py`: reads your printouts, compares them with the published ones, prints the `BOTINFO-RESULT` line.
- `results/`: our printouts and numbers (MuJoCo 3.3.7, numpy 2.0.2). `2026-12-05-h2x_stop.md` is the 2026-11-29 run's
  printout line for line except its last line, which says no controller was published "at f954f6e";
  `2026-11-29-results.json` is unchanged. `2026-12-08-h2x_deploy_stop.md` and `2026-12-08-deploy_results.json` are the
  deploy test.

Unitree's files are not included; `run.sh` fetches them from Unitree's repo (Apache-2.0). This repo: Apache-2.0.
