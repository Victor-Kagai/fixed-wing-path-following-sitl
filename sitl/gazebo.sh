#!/bin/bash
# Fly our guidance on the Gazebo Zephyr flying wing, with the planned path drawn in the world and a
# chase camera recording from the moment our guidance takes over.
#
# Needs: ardupilot (arduplane SITL built), ardupilot_gazebo built, Gazebo Harmonic with its Python
# bindings (python3-gz-transport13, python3-gz-msgs10), OpenCV and Pillow for python3 (video only).
# Usage: sitl/gazebo.sh [--no-video]     GUI=1 also opens the Gazebo window to watch the flight.
# Results: runs/gazebo-guided/ (log.csv, fly.txt, frames/), docs/gazebo-zephyr.webm and .gif
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
AP=${ARDUPILOT:-$HOME/ardupilot}
AG=${ARDUPILOT_GAZEBO:-$HOME/ardupilot_gazebo}
PY=${PYTHON:-$HOME/venv-ardupilot/bin/python}
WORLD=$REPO/sitl/worlds/zephyr_runway_4ms.sdf
CFG=$REPO/config/gazebo_zephyr.yaml
OUT=$REPO/runs/gazebo-guided; FRAMES=$OUT/frames
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH=$AG/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$AG/models:$AG/worlds:$GZ_SIM_RESOURCE_PATH

[ -x "$AP/build/sitl/bin/arduplane" ] || { echo "arduplane SITL not built in $AP (see README)"; exit 1; }
[ -f "$AG/build/libArduPilotPlugin.so" ] || { echo "ardupilot_gazebo not built in $AG (see README)"; exit 1; }
python3 -I -c "import gz.transport13, gz.msgs10" 2>/dev/null \
  || { echo "Gazebo Python bindings missing: sudo apt install python3-gz-transport13 python3-gz-msgs10"; exit 1; }
if [ "$1" != "--no-video" ]; then
  python3 -I -c "import cv2, PIL" 2>/dev/null \
    || { echo "video needs OpenCV and Pillow for python3 (sudo apt install python3-opencv python3-pil), or pass --no-video"; exit 1; }
fi
if gz topic -l 2>/dev/null | grep -q "^/world/zephyr_runway/"; then
  echo "another Gazebo zephyr_runway world is already running; close it first"; exit 1
fi

rm -rf "$OUT"; mkdir -p "$OUT" "$REPO/docs"
HOME_LOC=$("$PY" -c "import yaml;print(','.join(map(str,yaml.safe_load(open('$CFG'))['site']['home'])))")

# The server renders the chase camera itself, so no window is needed.
gz sim -s -r --headless-rendering "$WORLD" > "$OUT/gz.txt" 2>&1 & GZ=$!
cleanup() { kill $REC $GUI $SITL $GZ 2>/dev/null; sleep 2; kill -9 $GUI $GZ 2>/dev/null; true; }
trap cleanup EXIT INT TERM
for i in $(seq 60); do gz topic -l 2>/dev/null | grep -q "/world/zephyr_runway/clock" && break; sleep 1; done
python3 -I "$REPO/sitl/draw_path.py" "$CFG"
if [ -n "$GUI" ]; then gz sim -g > "$OUT/gui.txt" 2>&1 & GUI=$!; fi

(cd "$OUT" && exec "$AP/build/sitl/bin/arduplane" --model JSON --speedup 1 -w -I0 \
   --defaults "$AP/Tools/autotest/default_params/gazebo-zephyr.parm,$REPO/sitl/sim.param" \
   --home "$HOME_LOC" > sitl.txt 2>&1) & SITL=$!

# Record from the moment our guidance takes control until the flight ends.
if [ "$1" != "--no-video" ]; then
  ( while ! grep -q "our guidance has control" "$OUT/fly.txt" 2>/dev/null; do sleep 0.2; done
    exec python3 -I "$REPO/sitl/record_frames.py" "$FRAMES" ) & REC=$!
fi

cd "$REPO" && "$PY" -E -s -m sitl.fly --mode guided --config "$CFG" --out "$OUT" 2>&1 | tee "$OUT/fly.txt"

if [ "$1" != "--no-video" ]; then
  kill $REC 2>/dev/null; wait $REC 2>/dev/null || true
  python3 -I "$REPO/sitl/make_video.py" "$FRAMES" "$REPO/docs/gazebo-zephyr"
fi
