#!/usr/bin/env python3
"""Print one line you can paste back after running h2x_stop.py and h2x_deploy_stop.py.

Usage: python3 result_line.py <your out/h2x_stop.md> <results/2026-12-05-h2x_stop.md>
                              <your out/h2x_deploy_stop.md> <results/2026-12-08-h2x_deploy_stop.md>

From YOUR printouts it reads, for each state, which shape other than a foot touched the floor first and when (the
2026-11-29 test), and whether the robot was upright at the end or when the head point went under 0.5 m (Unitree's
deploy states), over the three start heights. It then compares each printout with the published one line for line:
'rows' is a short hash of yours, 'published' of ours; MATCH means your machine printed every line of the published
result. Nothing is sent anywhere: you decide whether to paste the line.
"""
import hashlib
import platform
import sys

STOP_ROWS = ("fixstand_hold", "passive_kd3", "power_cut")
DEPLOY_ROWS = (("e37cf278", "fixstand"), ("e37cf278", "passive"), ("96a9c08", "fixstand"), ("96a9c08", "passive"),
               ("96a9c08", "stand_then_stop"))


def lines(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        out = [ln.rstrip("\n").rstrip() for ln in fh]
    while out and not out[-1]:
        out.pop()
    return out


def version(mod):
    try:
        return __import__(mod).__version__
    except Exception:
        return "?"


def touches(mine, rows, ncol, col, label):
    touch = {r: [] for r in rows}
    for ln in mine:
        c = [x.strip() for x in ln.split("|")]
        if len(c) == ncol and c[1] in rows:
            t, shape = [x.strip() for x in c[col].split(",", 1)]
            touch[c[1]].append((t, shape.replace("_collision", "")))
    if any(len(v) != 3 for v in touch.values()):
        raise SystemExit("could not read the 9 rows from " + label + ": did the script finish?")
    parts = []
    for r in rows:
        ts = [float(t) for t, _ in touch[r]]
        shapes = "/".join(sorted({s for _, s in touch[r]}))
        parts.append("{} {} at {:g}-{:g} s".format(r, shapes, min(ts), max(ts)))
    return "; ".join(parts)


def deploy(mine, label):
    got = {r: [] for r in DEPLOY_ROWS}
    for ln in mine:
        c = [x.strip() for x in ln.split("|")]
        if len(c) == 10 and (c[1], c[2]) in got:
            got[(c[1], c[2])].append((c[3] == "True", c[5]))
    if any(len(v) != 3 for v in got.values()):
        raise SystemExit("could not read the 15 deploy rows from " + label + ": did the script finish?")
    parts = []
    for (ver, row), v in got.items():
        up = sum(1 for u, _ in v if u)
        ts = [float(t) for u, t in v if not u and t != "None"]
        txt = "{} {}: upright {} of 3".format(ver, row, up)
        if ts:
            span = "{:g}".format(min(ts)) if min(ts) == max(ts) else "{:g}-{:g}".format(min(ts), max(ts))
            txt += ", head under 0.5 m at {} s{}".format(span, " after the press" if row == "stand_then_stop" else "")
        parts.append(txt)
    return "; ".join(parts)


def compare(mine, published):
    a = hashlib.sha256("\n".join(mine).encode()).hexdigest()[:8]
    b = hashlib.sha256("\n".join(published).encode()).hexdigest()[:8]
    diff = sum(1 for x, y in zip(mine, published) if x != y) + abs(len(mine) - len(published))
    return "rows {} | published {} {}".format(a, b, "MATCH" if a == b else "DIFFERENT ({} lines)".format(diff))


def main():
    if len(sys.argv) != 5:
        raise SystemExit(__doc__)
    s_mine, s_pub, d_mine, d_pub = (lines(p) for p in sys.argv[1:5])
    print("BOTINFO-RESULT h2x-stop | first non-foot touch over 3 starts: {} | {} | Unitree H2X deploy states: {} | {} | "
          "mujoco {} numpy {} | {} {} py{}".format(
              touches(s_mine, STOP_ROWS, 9, 3, sys.argv[1]), compare(s_mine, s_pub),
              deploy(d_mine, sys.argv[3]), compare(d_mine, d_pub),
              version("mujoco"), version("numpy"), platform.system(), platform.machine(), platform.python_version()))


if __name__ == "__main__":
    main()
