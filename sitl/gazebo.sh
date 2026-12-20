#!/bin/bash
# Fly our guidance on the Gazebo Zephyr in real time, with the camera following and a video recorded.
# Needs ardupilot_gazebo built (libArduPilotPlugin.so). Results in runs/gazebo-guided/, video in docs/.
# Usage: sitl/gazebo.sh [--headless]
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
AP=${ARDUPILOT:-$HOME/ardupilot}
AG=${ARDUPILOT_GAZEBO:-$HOME/ardupilot_gazebo}
PY=${PYTHON:-$HOME/venv-ardupilot/bin/python}
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH=$AG/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$AG/models:$AG/worlds:$GZ_SIM_RESOURCE_PATH
OUT=$REPO/runs/gazebo-guided; mkdir -p "$OUT" "$REPO/docs"
VIDEO=$REPO/docs/gazebo-zephyr.mp4
CFG=$REPO/config/gazebo_zephyr.yaml
HOME_LOC=$("$PY" -c "import yaml;print(','.join(map(str,yaml.safe_load(open('$CFG'))['site']['home'])))")

GZARGS=(-r zephyr_runway.sdf)
[ "$1" = "--headless" ] && GZARGS=(-s -r --headless-rendering zephyr_runway.sdf)
gz sim "${GZARGS[@]}" > "$OUT/gz.txt" 2>&1 & GZ=$!
trap 'kill $GZ $SITL 2>/dev/null; sleep 1; kill -9 $GZ 2>/dev/null' EXIT INT TERM
for i in $(seq 60); do gz topic -l 2>/dev/null | grep -q "/world/zephyr_runway/clock" && break; sleep 1; done

(cd "$OUT" && exec "$AP/build/sitl/bin/arduplane" --model JSON --speedup 1 -w -I0 \
   --defaults "$AP/Tools/autotest/default_params/gazebo-zephyr.parm,$REPO/sitl/sim.param" \
   --home "$HOME_LOC" > sitl.txt 2>&1) & SITL=$!
sleep 3

if [ "$1" != "--headless" ]; then
  sleep 5
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 \
     --req 'data: "zephyr_with_ardupilot"' || true
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 \
     --req 'x: -18, y: -8, z: 7' || true
  gz service -s /gui/record_video --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean --timeout 3000 \
     --req "start: true, format: \"mp4\", save_filename: \"$VIDEO\"" || true
fi

cd "$REPO" && "$PY" -E -s -m sitl.fly --mode guided --config "$CFG" --out "$OUT" 2>&1 | tee "$OUT/fly.txt"

if [ "$1" != "--headless" ]; then
  gz service -s /gui/record_video --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean --timeout 10000 \
     --req 'stop: true' || true
  sleep 5
fi
