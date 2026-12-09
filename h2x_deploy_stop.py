"""Unitree's own H2X deploy states, run on Unitree's own H2X training model (simulation only).

Unitree's H2X deploy (github.com/unitreerobotics/unitree_rl_mjlab, branch supermimic, deploy/robots/h2x/config/
config.yaml) has had two versions of its stand and stop states:
  e37cf278  dated 2026-12-05 17:07 UTC. FixStand legs kp 220-285, ankles 78.5. Unitree has since rewritten the
            branch: on 2026-12-08 this commit was on no branch. Its lists are copied below.
  96a9c08   the branch tip on 2026-12-08. FixStand legs kp 440-570, ankles 800, a new stand pose; its comment says
            the stand "holds H2X up by itself (no policy)".
Both: Passive = kp 0, kd 3 on the 29 body motors (deploy/include/FSM/State_Passive.h L29-40 sets kp 0 and kd from the
config); FixStand ramps the target from the robot's pose to its stand pose over ts [0, 3] s
(deploy/include/FSM/State_FixStand.h L24-59); L2 + B (LT + B in config.yaml) goes to Passive.

This script puts Unitree's H2X training model (unitree_rl_mjlab @ f954f6e, xmls/h2x.xml: 29 motors, no head joints) on
a floor at rest, feet 0.5, 2 or 5 mm up, and runs each state: FixStand held at its own pose, Passive from that pose,
and (96a9c08, whose FixStand stands) FixStand for 3 s, then Passive pressed. The PD law each motor runs
(kp * (q_target - q) - kd * dq, clipped to the training torque limits of h2x_constants.py; the deploy config sets none)
is a MuJoCo position actuator, integrated implicitly as in h2x_stop.py and in mjlab's training. Physics as in the
training config: timestep 0.005, solver iterations 10/20, implicitfast, the ten foot shapes (spheres and boxes)
condim 3 friction 0.6. A cross-check runs the same rows with the PD computed explicitly every 0.001 s (1 kHz).
Usage: python3 h2x_deploy_stop.py INPUTS OUT  (INPUTS/configs/<commit>/config.yaml, when present, is checked
against the lists below; the result goes to OUT/config_check.md, not into the printout.)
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
DT, AFTER_S, PRESS_S = 0.005, 6.0, 3.0
LINES = []


def say(s=""):
    print(s)
    LINES.append(s)


def need(ok, msg):
    if not ok:
        raise SystemExit("check failed: " + msg)


# h2x_constants.py at f954f6e: effort limits (the deploy config sets none)
EFF = [(r".*_hip_pitch.*", 220.0), (r".*_hip_roll.*|.*_hip_yaw.*|.*_knee.*", 248.0),
       (r".*_ankle_pitch.*|.*_ankle_roll.*", 100.0), (r"waist_yaw.*", 111.0), (r"waist_roll.*|waist_pitch.*", 180.0),
       (r".*_shoulder_pitch.*", 111.0), (r".*_shoulder_roll.*|.*_shoulder_yaw.*|.*_elbow.*|.*_wrist_roll.*", 53.7),
       (r".*_wrist_pitch.*|.*_wrist_yaw.*", 24.8)]
# config.yaml motor slots 0-28 (29, 30 are the head motors the training model lacks)
LEG = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
SLOTS = ([f"left_{j}_joint" for j in LEG] + [f"right_{j}_joint" for j in LEG] +
         ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"] +
         [f"left_{j}_joint" for j in ARM] + [f"right_{j}_joint" for j in ARM])

# e37cf278 config.yaml: FixStand kp L35-42, kd L43-50, pose L54-61; Passive kd L23-30
_L_KP, _L_KD = [220, 284.88470699293515, 284.88470699293515, 284.88470699293515, 78.5, 78.5], \
    [15, 18.136323732203124, 18.136323732203124, 18.136323732203124, 5, 5]
_W_KP, _W_KD = [99.09842777666113, 198.19685555332225, 198.19685555332225], \
    [6.3088018534966395, 12.617603706993279, 12.617603706993279]
_A_KP = [99.09842777666113] + [75.08218985354131] * 4 + [14.25062309787429] * 2
_A_KD = [6.3088018534966395] + [4.779880661478718] * 4 + [0.907222843292423] * 2
E37 = {"kp": _L_KP * 2 + _W_KP + _A_KP * 2, "kd": _L_KD * 2 + _W_KD + _A_KD * 2,
       "q": [-0.2, 0, 0, 0.4, -0.2, 0] * 2 + [0, 0, 0] + [0.14, 0.25, 0, 1, 0, 0, 0] + [0.14, -0.25, 0, 1, 0, 0, 0]}
# 96a9c08 config.yaml: FixStand kp L90-97, kd L98-105, pose L107-117; Passive kd L63-70
_L_KP, _L_KD = [440.0, 569.77, 569.77, 569.77, 800.0, 800.0], [30.0, 36.272, 36.272, 36.272, 51.2, 51.2]
_A_KP = [99.098, 75.082, 75.082, 75.082, 100.0, 100.0, 100.0]
_A_KD = [6.309, 4.78, 4.78, 4.78, 5.0, 5.0, 5.0]
SM = {"kp": _L_KP * 2 + [99.098, 198.197, 198.197] + _A_KP * 2,
      "kd": _L_KD * 2 + [6.309, 12.618, 12.618] + _A_KD * 2,
      "q": [-0.2004, 0.0675, -0.0061, 0.3391, -0.1686, -0.0692, -0.2044, -0.0671, 0.0054, 0.3378, -0.1563, 0.0713,
            0.0001, 0.0004, 0.0204, 0.1624, 0.1676, 0.0253, 1.1973, 0.0, 0.0, 0.0,
            0.1620, -0.1687, -0.0260, 1.2000, 0.0, 0.0, 0.0]}
VERSIONS = {"e37cf278": E37, "96a9c08": SM}
PASSIVE_KD = 3.0
for v in VERSIONS.values():
    need(len(SLOTS) == len(v["kp"]) == len(v["kd"]) == len(v["q"]) == 29, "slot lists")
FOOT = re.compile(r"^(left|right)_foot[1-5]_collision$")
NUM = re.compile(r"-?\d+(?:\.\d+)?(?:[eE]-?\d+)?")


def cfg_list(text, state, key, skip_empty=False):
    """The numbers of `key: [...]` inside `  <state>:` of config.yaml (qs: the second, non-empty list)."""
    body = re.split(r"\n  [A-Za-z_]+:\n", text.split("\n  " + state + ":\n", 1)[1], maxsplit=1)[0]
    seg = body.split(key + ": [", 1)[1]
    if skip_empty:
        seg = seg.split("[],", 1)[1].split("[", 1)[1]
    return [float(x) for x in NUM.findall(seg.split("]", 1)[0])]


def build(dt):
    spec = mujoco.MjSpec.from_file(XML)
    spec.option.timestep = dt
    spec.option.iterations = 10
    spec.option.ls_iterations = 20
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    floor = spec.worldbody.add_geom()
    floor.name, floor.type, floor.size = "floor", mujoco.mjtGeom.mjGEOM_PLANE, [0, 0, 0.05]
    floor.condim = 3
    for g in spec.geoms:
        if g.name and g.name.endswith("_collision"):
            g.contype, g.conaffinity = 1, 1
            if FOOT.match(g.name):
                g.condim, g.priority, g.friction = 3, 1, [0.6, 0.005, 0.0001]
            else:
                g.condim = 1
    joints = [j.name for j in spec.joints if j.type == mujoco.mjtJoint.mjJNT_HINGE]
    need(joints == SLOTS, f"joint order differs from the config's slot order: {joints}")
    for jn in joints:
        hit = [e for p, e in EFF if re.fullmatch(p, jn)]
        need(len(hit) == 1, f"effort match {jn}")
        spec.joint(jn).armature = 0.01
        a = spec.add_actuator()
        a.name, a.target, a.trntype = jn, jn, mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype, a.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
        a.forcelimited, a.forcerange = 1, [-hit[0], hit[0]]
    return spec.compile()


M = build(DT)
M1K = build(0.001)
mass = float(M.body_subtreemass[0])
need(abs(mass - 67.6) < 0.1, f"mass {mass}")
say("# Unitree's H2X deploy states on its H2X training model (simulation only)")
say(f"model: nq {M.nq} nu {M.nu}; mass {mass:.3f} kg; mujoco {mujoco.__version__} numpy {np.__version__}")
say("xml joint order equals config slot order 0-28: True")

check = []
for ver, v in VERSIONS.items():
    path = os.path.join(IN, "configs", ver, "config.yaml")
    if not os.path.exists(path):
        check.append(f"{ver}: config.yaml not found in the inputs; the script's lists were not checked this run")
        continue
    text = open(path, encoding="utf-8").read()
    got = {"FixStand kp": cfg_list(text, "FixStand", "kp"), "FixStand kd": cfg_list(text, "FixStand", "kd"),
           "FixStand pose": cfg_list(text, "FixStand", "qs", skip_empty=True), "Passive kd": cfg_list(text, "Passive", "kd")}
    want = {"FixStand kp": v["kp"], "FixStand kd": v["kd"], "FixStand pose": v["q"], "Passive kd": [PASSIVE_KD] * 29}
    for k in got:
        need(len(got[k]) == 31 and np.allclose(got[k][:29], want[k], rtol=0, atol=1e-9),
             f"{ver} config.yaml {k} differs from the script's list")
    check.append(f"{ver}: config.yaml read; FixStand kp, kd and pose and Passive kd (slots 0-28) equal the script's "
                 f"lists; head slots 29-30: FixStand kp {got['FixStand kp'][29:]}, Passive kd {got['Passive kd'][29:]}")
os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, "config_check.md"), "w") as f:
    f.write("\n".join(check) + "\n")
for c in check:
    print("config check: " + c)


def ids(m):
    qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in SLOTS])
    dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in SLOTS])
    aid = np.array([m.actuator(j).id for j in SLOTS])
    foot = {i for i in range(m.ngeom) if m.geom(i).name and FOOT.match(m.geom(i).name)}
    return qadr, dadr, aid, foot


HEAD_LOCAL = np.array([0.00312387, 0.0, 0.57771])  # torso2_collision (head shell) pos in h2x.xml


def head_z(m, d):
    t = m.body("torso_link").id
    return float((d.xpos[t] + d.xmat[t].reshape(3, 3) @ HEAD_LOCAL)[2])


def tilt_deg(m, d):
    z = d.xmat[m.body("pelvis").id].reshape(3, 3)[:, 2]
    return math.degrees(math.acos(max(-1.0, min(1.0, z[2]))))


def nonfoot(m, d, foot):
    fl = m.geom("floor").id
    for k in range(d.ncon):
        c = d.contact[k]
        if fl in (c.geom1, c.geom2):
            o = c.geom2 if c.geom1 == fl else c.geom1
            if o not in foot:
                return m.geom(o).name or f"geom{o}"
    return None


def start(m, pose, off):
    qadr, _, _, foot = ids(m)
    d = mujoco.MjData(m)
    d.qpos[3:7] = [1, 0, 0, 0]
    d.qpos[qadr] = pose
    d.qpos[2] = 1.2
    mujoco.mj_forward(m, d)
    low = min(float(d.geom_xpos[i][2] - (m.geom_size[i][0] if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_SPHERE
                                         else m.geom_size[i][2])) for i in foot)
    d.qpos[2] = 1.2 - low + off
    mujoco.mj_forward(m, d)
    return d


def run(ver, row, off, explicit_1k=False, ankle_kp=None):
    """row: fixstand (hold its own pose) | passive (kp 0, kd 3 from that pose) | stand_then_stop (FixStand 3 s,
    then Passive). Times are from the start, or from the press for stand_then_stop."""
    m = M1K if explicit_1k else M
    dt = m.opt.timestep
    v = VERSIONS[ver]
    qadr, dadr, aid, foot = ids(m)
    kp, kd, tgt = np.array(v["kp"], float), np.array(v["kd"], float), np.array(v["q"], float)
    if ankle_kp is not None:
        kp[[i for i, n in enumerate(SLOTS) if "ankle" in n]] = ankle_kp
    lim = m.actuator_forcerange[aid, 1].copy()
    d = start(m, tgt, off)
    t0 = PRESS_S if row == "stand_then_stop" else 0.0
    n = int(round((t0 + AFTER_S) / dt))
    first = shape = under = None
    before = None
    hz0, hmin, past = head_z(m, d), 9.0, 0
    for k in range(n):
        t = k * dt
        passive = row == "passive" or (row == "stand_then_stop" and t >= t0 - 1e-9)
        q, dq = d.qpos[qadr], d.qvel[dadr]
        tau = -PASSIVE_KD * dq if passive else kp * (tgt - q) - kd * dq
        past += int(np.any(np.abs(tau) > lim))
        if explicit_1k:
            m.actuator_gainprm[aid, 0] = 1.0
            m.actuator_biasprm[aid, :3] = 0.0
            d.ctrl[aid] = np.clip(tau, -lim, lim)
        else:
            if passive:
                m.actuator_gainprm[aid, 0] = 0.0
                m.actuator_biasprm[aid, 1] = 0.0
                m.actuator_biasprm[aid, 2] = -PASSIVE_KD
            else:
                m.actuator_gainprm[aid, 0] = kp
                m.actuator_biasprm[aid, 1] = -kp
                m.actuator_biasprm[aid, 2] = -kd
            d.ctrl[aid] = tgt
        mujoco.mj_step(m, d)
        tt = (k + 1) * dt
        s = nonfoot(m, d, foot)
        if s and tt <= t0 and before is None:
            before = (round(tt, 3), s)
        if tt <= t0:
            continue
        hz = head_z(m, d)
        hmin = min(hmin, hz)
        if under is None and hz < 0.5:
            under = tt - t0
        if first is None and s:
            first, shape = tt - t0, s
    need(np.all(np.isfinite(d.qpos)), f"{ver} {row} blew up")
    need(d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0, f"{ver} {row}: unstable step")
    up = bool(d.qpos[2] > 0.6 and tilt_deg(m, d) < 30)
    first, under = [None if x is None else round(x, 3) for x in (first, under)]
    return {"upright_end": up, "first_nonfoot_s": first, "shape": shape, "head_z_start": round(hz0, 3),
            "head_z_min": round(hmin, 3), "head_under_0p5_s": under, "steps_pd_past_limit": past,
            "pelvis_z_end": round(float(d.qpos[2]), 3), "nonfoot_touch_before_press": before}


say("\n## each stand pose at rest, 2 mm start: centre of mass height above the ankle pitch axes")
com_h = {}
for ver, v in VERSIONS.items():
    d0 = start(M, np.array(v["q"], float), 0.002)
    com = d0.subtree_com[M.body("pelvis").id].copy()
    ank = np.mean([d0.xanchor[M.joint(f"{s}_ankle_pitch_joint").id] for s in ("left", "right")], axis=0)
    h = float(com[2] - ank[2])
    com_h[ver] = round(h, 4)
    say(f"{ver}: centre of mass {com[2]:.3f} m up, {h:.3f} m above the ankle pitch axes; m*g*h = "
        f"{mass * 9.81 * h:.0f} N*m/rad; FixStand ankle pitch kp 2 x {v['kp'][4]:g} = {2 * v['kp'][4]:g}")

OFFS = [0.0005, 0.002, 0.005]
ROWS = [("e37cf278", "fixstand"), ("e37cf278", "passive"), ("96a9c08", "fixstand"), ("96a9c08", "passive"),
        ("96a9c08", "stand_then_stop")]
res = {}
say(f"\n## each state from rest; {AFTER_S:g} s watched (stand_then_stop: FixStand {PRESS_S:g} s, then Passive, "
    f"{AFTER_S:g} s watched after the press; its times are from the press)")
say("feet mm | config | row | upright at the end | first non-foot touch s, shape | head under 0.5 m s | "
    "lowest head point m | steps with a motor's PD past its limit | pelvis z end m | non-foot touch before the press")
for off in OFFS:
    for ver, row in ROWS:
        r = run(ver, row, off)
        res[f"{off * 1000:g}mm/{ver}/{row}"] = r
        say(f"{off * 1000:g} | {ver} | {row} | {r['upright_end']} | {r['first_nonfoot_s']}, {r['shape']} | "
            f"{r['head_under_0p5_s']} | {r['head_z_min']} | {r['steps_pd_past_limit']} | {r['pelvis_z_end']} | "
            f"{r['nonfoot_touch_before_press']}")

say("\n## cross-check: the same rows, 2 mm start, PD computed explicitly every 0.001 s (1 kHz) instead of implicitly "
    "at 0.005 s")
say("config | row | upright at the end | head under 0.5 m s | steps with a motor's PD past its limit")
cross = {}
for ver, row in ROWS:
    r = run(ver, row, 0.002, explicit_1k=True)
    cross[f"{ver}/{row}"] = r
    say(f"{ver} | {row} | {r['upright_end']} | {r['head_under_0p5_s']} | {r['steps_pd_past_limit']}")

say("\n## e37cf278 FixStand at its own pose, ankle pitch and roll kp raised (all else as e37cf278), 2 mm start")
say("ankle kp | upright at 6 s | head under 0.5 m s | steps with a motor's PD past its limit")
sweep = {}
for akp in [78.5, 120, 160, 200, 250, 300, 350, 400, 500, 800]:
    r = run("e37cf278", "fixstand", 0.002, ankle_kp=akp)
    sweep[akp] = r
    say(f"{akp:g} | {r['upright_end']} | {r['head_under_0p5_s']} | {r['steps_pd_past_limit']}")
ok = [k for k, r in sweep.items() if r["upright_end"]]
say(f"lowest ankle kp in the sweep that stays upright 6 s: {min(ok) if ok else 'none'}")
say("\nSimulation only: Unitree's training model (no head joints, 67.6 kg), Unitree's deploy gains with the training "
    "torque limits, standing free on a floor from rest. No real robot.")
with open(os.path.join(OUT, "h2x_deploy_stop.md"), "w") as f:
    f.write("\n".join(LINES) + "\n")
with open(os.path.join(OUT, "deploy_results.json"), "w") as f:
    json.dump({"mass_kg": round(mass, 3), "com_above_ankle_m": com_h, "rows": res, "cross_check_1khz": cross,
               "ankle_sweep_e37cf278": {str(k): v for k, v in sweep.items()}}, f, indent=1, sort_keys=True)
