#!/bin/bash
# Start ArduPlane SITL (built-in plane model), fly one case, stop SITL.
# Usage: sitl/run.sh <name> <guided|auto> [fly.py options, e.g. --wind 8,270 --turb 2]
# Results in runs/<name>/ (log.csv, fly.txt, sitl.txt).
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
NAME=$1; MODE=$2; shift 2
OUT=$REPO/runs/$NAME; mkdir -p "$OUT"
AP=${ARDUPILOT:-$HOME/ardupilot}
PY=${PYTHON:-$HOME/venv-ardupilot/bin/python}
SPEEDUP=${SPEEDUP:-5}
HOME_LOC=$("$PY" -c "import yaml;print(','.join(map(str,yaml.safe_load(open('$REPO/config/sitl_plane.yaml'))['site']['home'])))")
INST=${INST:-0}; PORT=$((5760 + 10 * INST))
for i in $(seq 30); do ss -ltn | grep -q ":$PORT " || break; sleep 1; done
ss -ltn | grep -q ":$PORT " && { echo "port $PORT busy"; exit 1; }
(cd "$OUT" && exec "$AP/build/sitl/bin/arduplane" --model plane --speedup "$SPEEDUP" -w -I$INST \
   --defaults "$AP/Tools/autotest/models/plane.parm,$REPO/sitl/sim.param" --home "$HOME_LOC" > sitl.txt 2>&1) &
SITL=$!
trap 'kill $SITL 2>/dev/null' EXIT INT TERM
sleep 2; kill -0 $SITL 2>/dev/null || { echo "SITL exited:"; tail -3 "$OUT/sitl.txt"; exit 1; }
cd "$REPO" && "$PY" -E -s -m sitl.fly --mode "$MODE" --out "$OUT" --connect tcp:127.0.0.1:$PORT "$@" 2>&1 | tee "$OUT/fly.txt"
