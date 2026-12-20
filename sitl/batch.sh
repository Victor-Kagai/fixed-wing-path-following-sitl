#!/bin/bash
# Fly every case with both controllers, then score them and draw the figures into docs/.
set -e
cd "$(dirname "$0")/.."
for mode in guided auto; do
  sitl/run.sh calm-$mode  $mode
  sitl/run.sh wind-$mode  $mode --wind 8,270
  sitl/run.sh gusty-$mode $mode --wind 8,270 --turb 3
done
${PYTHON:-$HOME/venv-ardupilot/bin/python} -m analysis.report runs/*-guided runs/*-auto --out docs
