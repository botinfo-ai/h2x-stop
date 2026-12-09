#!/usr/bin/env bash
# One command: fetch Unitree's H2X model (unitree_rl_mjlab at a pinned commit) and its two H2X deploy configs, run both
# tests (h2x_stop.py and h2x_deploy_stop.py, about 15 seconds), and print one result line you can paste back.
# Needs git and python3 with numpy and mujoco (pip install numpy==2.0.2 mujoco==3.3.7 to compare numbers exactly).
# Another interpreter: PYTHON=/path/to/python ./run.sh
set -euo pipefail
cd "$(dirname "$0")"
PY="${PYTHON:-python3}"
"$PY" -c "import numpy, mujoco" 2>/dev/null || {
  echo "run.sh needs numpy and mujoco for $PY: pip install numpy==2.0.2 mujoco==3.3.7" >&2; exit 1; }

U=f954f6e28d214153a340e43e475853cbcc16df88    # unitreerobotics/unitree_rl_mjlab, 'add h2 and h2x robot' (2026-11-25), on main
S=96a9c08fc7d030ea72e39d20ea59602de550403e    # same repo, tip of branch supermimic on 2026-12-08
E=e37cf27829b0813d55f78e1629c12135e4c0e80a    # same repo, 'add h2x supermimic deploy' (2026-12-05 UTC); on no branch
                                              # since supermimic was force-pushed on 2026-12-06, so GitHub may drop it
IN=in-h2x
REPO="$IN/unitreerobotics/unitree_rl_mjlab"
if [ ! -f "$REPO/src/assets/robots/unitree_h2x/xmls/h2x.xml" ] || [ ! -f "$IN/configs/96a9c08/config.yaml" ]; then
  rm -rf "$REPO" "$IN/configs"
  mkdir -p "$IN/unitreerobotics" "$IN/configs/96a9c08" "$IN/configs/e37cf278"
  # sparse clone: only the H2X model folder is checked out, at the pinned commit (git reports a detached HEAD)
  git clone --quiet --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_rl_mjlab "$REPO"
  git -C "$REPO" sparse-checkout set src/assets/robots/unitree_h2x
  git -C "$REPO" -c advice.detachedHead=false checkout --quiet "$U"
  # the H2X deploy configs live on branch supermimic: copy config.yaml out of each commit
  git -C "$REPO" fetch --quiet --filter=blob:none origin "$S"
  git -C "$REPO" show "$S:deploy/robots/h2x/config/config.yaml" > "$IN/configs/96a9c08/config.yaml"
  if git -C "$REPO" fetch --quiet --filter=blob:none origin "$E" 2>/dev/null \
     && git -C "$REPO" show "$E:deploy/robots/h2x/config/config.yaml" > "$IN/configs/e37cf278/config.yaml" 2>/dev/null; then
    :
  else
    rm -f "$IN/configs/e37cf278/config.yaml"
    echo "note: GitHub no longer serves $E; h2x_deploy_stop.py runs its copied e37cf278 lists unchecked" >&2
  fi
fi

mkdir -p out
echo "running h2x_stop.py and h2x_deploy_stop.py (about 15 seconds) ..."
"$PY" h2x_stop.py "$IN" out > out/stdout.txt
"$PY" h2x_deploy_stop.py "$IN" out > out/deploy_stdout.txt
cat out/config_check.md
echo "full printouts: out/h2x_stop.md and out/h2x_deploy_stop.md (compare with results/)"
"$PY" result_line.py out/h2x_stop.md results/2026-12-05-h2x_stop.md \
  out/h2x_deploy_stop.md results/2026-12-08-h2x_deploy_stop.md
