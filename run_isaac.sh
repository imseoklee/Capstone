#!/usr/bin/env bash
# Terminal 1: launch Isaac Sim with the ROS 2 bridge and fully auto-start it.
#
# This replaces README steps 1, 2 AND 3:
#   env source -> launch -> open RE stage -> Play -> run isaac_lift_bridge.py
#   -> Stop -> Play. By default NO manual click inside Isaac is needed.
#
# Escape hatch: CAPSTONE_AUTOPLAY=0 only opens the stage (no bridge/play), so
# you can do the Script Editor + Play/Stop/Play by hand if you ever need to.
set -e

source "${HOME}/Capstone-Capstone_version4_2/use_v4_env.sh"

# Kill any leftover Isaac Sim first. Launching a second instance over a live one
# collides on the GPU/sim context and segfaults (we hit exactly this). Set
# CAPSTONE_NO_CLEAN=1 to skip.
if [[ "${CAPSTONE_NO_CLEAN:-0}" != "1" ]] && pgrep -f "isaacsim/kit/kit" >/dev/null 2>&1; then
  echo "[run_isaac] killing leftover Isaac Sim (prevents two-instance segfault) ..."
  pkill -9 -f "isaacsim/kit/kit" || true
  sleep 3
fi

export CAPSTONE_STAGE="${CAPSTONE_ROOT}/environment/usd/Capston_Map01_RE.usd"
export CAPSTONE_LIFT_BRIDGE="${CAPSTONE_ROOT}/amr_navigation/isaac_lift_bridge.py"
if [[ ! -f "${CAPSTONE_STAGE}" ]]; then
  echo "[run_isaac] ERROR: stage not found: ${CAPSTONE_STAGE}" >&2
  exit 1
fi

AUTOPLAY="${CAPSTONE_AUTOPLAY:-1}"
if [[ "${AUTOPLAY}" == "1" ]]; then
  STARTUP="${CAPSTONE_ROOT}/tools/autostart.py"
  echo "[run_isaac] FULL autostart: stage + lift bridge + Play/Stop/Play"
else
  STARTUP="${CAPSTONE_ROOT}/tools/open_stage.py"
  echo "[run_isaac] open-stage only (CAPSTONE_AUTOPLAY=0): do bridge + Play by hand"
fi
echo "[run_isaac] stage:  ${CAPSTONE_STAGE}"
echo "[run_isaac] script: ${STARTUP}"

# The startup work is done by a Kit script (--exec) a few frames after boot,
# which is more reliable than passing the .usd positionally (that just left a
# New/empty stage). Keep --exec LAST: Kit treats everything after it as args
# to the script.
exec "${HOME}/isaacsim/isaac-sim.sh" --enable isaacsim.ros2.bridge \
  --exec "${STARTUP}"
