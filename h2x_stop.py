"""What a stop does to Unitree's H2X model standing (simulation only).

Unitree added the H2X to github.com/unitreerobotics/unitree_rl_mjlab on 2026-11-25 (commits e59c6f9, f954f6e): an MJCF
(src/assets/robots/unitree_h2x/xmls/h2x.xml) and its training actuators (h2x_constants.py). At f954f6e no trained H2X
controller was published, so nothing here walks or balances: the model is put on the floor in the training's home pose
(HOME_KEYFRAME) at rest, feet 0.5, 2 or 5 mm above it, and each row is one motor state from that instant,
6 s simulated.

Rows:
  fixstand_hold the training's joint gains hold the home pose. Unitree's H2 deploy holds the same pose with the same
                leg, waist and arm gains in its FixStand state (deploy/robots/h2/config/config.yaml L30-61; the same pose
                joint by joint: the H2's slots list ankle roll before ankle pitch, the H2X model pitch before roll).
  passive_kd3   kp 0 and kd 3 on all 29 motors: the Passive state Unitree's H2 deploy enters on LT + B
                (config.yaml L11-29, L62-64; deploy/include/FSM/State_Passive.h L35-36). The H2X had no deploy folder at
                f954f6e, so these are the H2's Passive gains applied to the H2X model.
  power_cut     no motor torque at all (kp 0, kd 0)

Physics as in the training config where the repo sets it: timestep 0.005 and solver iterations 10/20
(velocity_env_cfg.py L479-483), collisions as FULL_COLLISION (h2x_constants.py: foot spheres and boxes condim 3,
friction 0.6, priority 1; every other *_collision geom condim 1), armature 0.01 and the actuator gains and torque
limits of h2x_constants.py. The integrator (implicitfast) is mjlab's default (src/mjlab/sim/sim.py L103 at tag
v1.6.0, the version this commit pins in requirements/runtime.in L2). Usage: python3 h2x_stop.py INPUTS OUT
"""
import json
import math
import os
import re
import sys

import mujoco
import numpy as np

IN, OUT = sys.argv[1], sys.argv[2]
XML = os.path.join(IN, "unitreerobotics", "unitree_rl_mjlab", "src", "assets", "robots", "unitree_h2x", "xmls",
                   "h2x.xml")
DT, AFTER_S = 0.005, 6.0
LINES = []


def say(s=""):
    print(s)
    LINES.append(s)


def need(ok, msg):
    if not ok:
        raise SystemExit("check failed: " + msg)


# h2x_constants.py at f954f6e: (joint regex, stiffness, damping, effort limit)
ACT = [(r".*_hip_pitch.*", 200.0, 4.0, 220.0),
       (r".*_hip_roll.*|.*_hip_yaw.*|.*_knee.*", 200.0, 4.0, 248.0),
       (r".*_ankle_pitch.*|.*_ankle_roll.*", 40.0, 2.0, 100.0),
       (r"waist_yaw.*", 150.0, 3.0, 111.0),
       (r"waist_roll.*|waist_pitch.*", 150.0, 3.0, 180.0),
       (r".*_shoulder_pitch.*", 40.0, 2.0, 111.0),
       (r".*_shoulder_roll.*|.*_shoulder_yaw.*|.*_elbow.*|.*_wrist_roll.*", 40.0, 2.0, 53.7),
       (r".*_wrist_pitch.*|.*_wrist_yaw.*", 20.0, 1.0, 24.8)]
HOME = {r".*_hip_pitch_joint": -0.25, r".*_knee_joint": 0.5, r".*_ankle_pitch_joint": -0.25,
        r".*_shoulder_pitch_joint": 0.35, r".*_elbow_joint": 0.87, r"left_shoulder_roll_joint": 0.18,
        r"right_shoulder_roll_joint": -0.18}
FOOT = re.compile(r"^(left|right)_foot[1-5]_collision$")

spec = mujoco.MjSpec.from_file(XML)
spec.option.timestep = DT
spec.option.iterations = 10
spec.option.ls_iterations = 20
spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
floor = spec.worldbody.add_geom()
floor.name, floor.type, floor.size = "floor", mujoco.mjtGeom.mjGEOM_PLANE, [0, 0, 0.05]
floor.condim = 3
ncol = nfoot = 0
for g in spec.geoms:
    if g.name and g.name.endswith("_collision"):
        ncol += 1
        g.contype, g.conaffinity = 1, 1
        if FOOT.match(g.name):
            nfoot += 1
            g.condim, g.priority, g.friction = 3, 1, [0.6, 0.005, 0.0001]
        else:
            g.condim = 1
JOINTS = [j.name for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_HINGE]
need(len(JOINTS) == 29, f"{len(JOINTS)} hinge joints")
GAIN = {}
for jn in JOINTS:
    hit = [a for a in ACT if re.fullmatch(a[0], jn)]
    need(len(hit) == 1, f"actuator match for {jn}: {len(hit)}")
    kp, kd, eff = hit[0][1:]
    GAIN[jn] = (kp, kd, eff)
    spec.joint(jn).armature = 0.01
    a = spec.add_actuator()
    a.name, a.target, a.trntype = jn, jn, mujoco.mjtTrn.mjTRN_JOINT
    a.gaintype, a.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
    a.gainprm[0] = kp
    a.biasprm[0:3] = [0.0, -kp, -kd]
    a.forcelimited, a.forcerange = 1, [-eff, eff]
M = spec.compile()
D = mujoco.MjData(M)
mass = float(M.body_subtreemass[0])
say("# H2X stop test (simulation only)")
say(f"model: nq {M.nq} nv {M.nv} nu {M.nu}; mass {mass:.3f} kg; timestep {M.opt.timestep}; integrator "
    f"{int(M.opt.integrator)} (implicitfast); collision geoms {ncol}, on the feet {nfoot}")
say(f"mujoco {mujoco.__version__} numpy {np.__version__}")
need(abs(mass - 67.6) < 0.1, f"mass {mass}")

QHOME = np.zeros(29)
for i, jn in enumerate(JOINTS):
    for pat, v in HOME.items():
        if re.fullmatch(pat, jn):
            QHOME[i] = v
QADR = np.array([M.jnt_qposadr[M.joint(j).id] for j in JOINTS])
FLOOR = M.geom("floor").id
FOOT_IDS = {M.geom(g).id for g in [M.geom(i).name for i in range(M.ngeom)] if g and FOOT.match(g)}
TORSO = M.body("torso_link").id
PELVIS = M.body("pelvis").id
HEAD_GEOM = M.geom("torso2_collision").id          # the head shell (head_yaw_link mesh on torso_link)
HEAD_LOCAL = np.array([0.00312387, 0.0, 0.57771])  # that geom's pos in h2x.xml


def head_point(d):
    return d.xpos[TORSO] + d.xmat[TORSO].reshape(3, 3) @ HEAD_LOCAL


def head_speed(d):
    v = np.zeros(6)
    mujoco.mj_objectVelocity(M, d, mujoco.mjtObj.mjOBJ_BODY, TORSO, v, 0)
    w, lin = v[:3], v[3:]
    return float(np.linalg.norm(lin + np.cross(w, head_point(d) - d.xpos[TORSO])))


def tilt_deg(d):
    z = d.xmat[PELVIS].reshape(3, 3)[:, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, z[2]))))


def nonfoot_touch(d):
    for k in range(d.ncon):
        c = d.contact[k]
        if FLOOR in (c.geom1, c.geom2):
            other = c.geom2 if c.geom1 == FLOOR else c.geom1
            if other not in FOOT_IDS:
                return M.geom(other).name or f"geom{other}"
    return None


def set_gains(d, mode):
    for i, jn in enumerate(JOINTS):
        kp, kd, _ = GAIN[jn]
        if mode in ("hold", "fixstand_hold"):
            M.actuator_gainprm[i, 0], M.actuator_biasprm[i, 1:3] = kp, [-kp, -kd]
        elif mode == "passive_kd3":
            M.actuator_gainprm[i, 0], M.actuator_biasprm[i, 1:3] = 0.0, [0.0, -3.0]
        elif mode == "power_cut":
            M.actuator_gainprm[i, 0], M.actuator_biasprm[i, 1:3] = 0.0, [0.0, 0.0]
        d.ctrl[i] = QHOME[i]


# ---- start: the home keyframe at rest, feet placed OFF m above the floor (three heights: one result per height)
OFFSETS = [0.0005, 0.002, 0.005]
ROWS = ["fixstand_hold", "passive_kd3", "power_cut"]
mujoco.mj_resetData(M, D)
D.qpos[0:3] = [0, 0, 1.01]
D.qpos[3:7] = [1, 0, 0, 0]
D.qpos[QADR] = QHOME
mujoco.mj_forward(M, D)
low = min(float(D.geom_xpos[i][2] - (M.geom_size[i][0] if M.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
                                       else M.geom_size[i][2])) for i in FOOT_IDS)
com = D.subtree_com[PELVIS]
fx = [float(D.geom_xpos[i][0]) for i in FOOT_IDS]
say("\n## start: the training's home keyframe (h2x_constants.py HOME_KEYFRAME), at rest")
say(f"at the keyframe's 1.01 m the lowest foot point is {low:.4f} m above the floor; the start lowers the robot so the "
    f"feet are 0.5, 2 or 5 mm above it. Centre of mass x {float(com[0]):.3f} m, foot shapes x {min(fx):.3f} to "
    f"{max(fx):.3f} m")
say(f"\n## each state from that start, {AFTER_S:.0f} s simulated")
say("feet above floor mm | row | upright at end (pelvis > 0.6 m, tilt < 30 deg) | first non-foot touch s, shape | "
    "head point z min m | head under 0.5 m s | head speed at first touch m/s | head speed max m/s | pelvis z end m")
res = {}
for off in OFFSETS:
    qstart = D.qpos.copy()
    qstart[2] = 1.01 - low + off
    for row in ROWS:
        d = mujoco.MjData(M)
        d.qpos[:] = qstart
        set_gains(d, row)
        mujoco.mj_forward(M, d)
        hz0 = float(head_point(d)[2])
        first, shape, under, v_touch, vmax, hmin = None, None, None, None, 0.0, 9.0
        for k in range(int(AFTER_S / DT)):
            mujoco.mj_step(M, d)
            t = (k + 1) * DT
            hz = float(head_point(d)[2])
            hv = head_speed(d)
            hmin, vmax = min(hmin, hz), max(vmax, hv)
            if under is None and hz < 0.5:
                under = t
            if first is None:
                sh = nonfoot_touch(d)
                if sh:
                    first, shape, v_touch = t, sh, hv
        need(np.all(np.isfinite(d.qpos)), f"{row} blew up")
        up = bool(d.qpos[2] > 0.6 and tilt_deg(d) < 30)
        r = {"head_z_start_m": round(hz0, 3), "upright_end": up,
             "first_nonfoot_touch_s": None if first is None else round(first, 3), "shape": shape,
             "head_z_min_m": round(hmin, 3), "head_under_0p5_s": None if under is None else round(under, 3),
             "head_speed_at_touch": None if v_touch is None else round(v_touch, 2), "head_speed_max": round(vmax, 2),
             "pelvis_z_end": round(float(d.qpos[2]), 3)}
        res[f"{off * 1000:g}mm/{row}"] = r
        say(f"{off * 1000:g} | {row} | {up} | {r['first_nonfoot_touch_s']}, {shape} | {r['head_z_min_m']} | "
            f"{r['head_under_0p5_s']} | {r['head_speed_at_touch']} | {r['head_speed_max']} | {r['pelvis_z_end']}")
        set_gains(d, "hold")
say(f"head point at the start: {res['2mm/passive_kd3']['head_z_start_m']} m (2 mm start)")
for row in ROWS:
    shapes = sorted({res[f"{o * 1000:g}mm/{row}"]["shape"] for o in OFFSETS})
    ts = [res[f"{o * 1000:g}mm/{row}"]["first_nonfoot_touch_s"] for o in OFFSETS]
    say(f"{row}: first non-foot shape over the three starts {shapes}; first touch {min(ts)}-{max(ts)} s")

say("\nSimulation only: one model, one start pose, no controller (none was published for the H2X at f954f6e), no real robot.")
with open(os.path.join(OUT, "h2x_stop.md"), "w") as f:
    f.write("\n".join(LINES) + "\n")
with open(os.path.join(OUT, "results.json"), "w") as f:
    json.dump({"mass_kg": round(mass, 3), "lowest_foot_at_keyframe_m": round(low, 4), "rows": res}, f, indent=1, sort_keys=True)
