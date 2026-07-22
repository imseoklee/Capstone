#!/usr/bin/env bash
# Terminal 1: launch Isaac Sim with the ROS 2 bridge (README step 1).
#
# After Isaac opens: open the stage at $CAPSTONE_STAGE, then in the Script
# Editor run $CAPSTONE_LIFT_BRIDGE (the lift_joint driver), then Play.
set -e

source "${HOME}/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh"

# Kill any leftover Isaac Sim first. Launching a second instance over a live one
# collides on the GPU/sim context and segfaults. Set CAPSTONE_NO_CLEAN=1 to skip.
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
echo "[run_isaac] stage:       ${CAPSTONE_STAGE}"
echo "[run_isaac] lift bridge:  ${CAPSTONE_LIFT_BRIDGE}"
echo "[run_isaac]   (in Isaac: open stage -> Script Editor run lift bridge -> Play)"

# Isaac's bundled torch (2.7.0+cu128) needs the cu12 CUDA libs (libcudart.so.12,
# libcublas.so.12, libcusparseLt.so.0, ...). A stray CUDA 13 nvidia pip install in the
# Kit python (site-packages/nvidia/cu13) shadowed the namespace so torch could not find
# them, failing the RTX sensor extensions. Two-part fix: (1) site-packages/nvidia/* was
# symlinked to Isaac's cu12 prebundle (one-time, persistent); (2) every nvidia lib dir is
# put on LD_LIBRARY_PATH here so transitive deps (e.g. libcusparseLt.so.0) also resolve.
_ISAAC_SP_NV="${HOME}/isaacsim/kit/python/lib/python3.11/site-packages/nvidia"
_ISAAC_PB="${HOME}/isaacsim/exts/omni.isaac.ml_archive/pip_prebundle"
for _libdir in "${_ISAAC_SP_NV}"/*/lib "${_ISAAC_PB}"/nvidia/*/lib "${_ISAAC_PB}"/cusparselt/lib; do
  [[ -d "${_libdir}" ]] && LD_LIBRARY_PATH="${_libdir}:${LD_LIBRARY_PATH}"
done
export LD_LIBRARY_PATH
echo "[run_isaac] prepended Isaac cu12 nvidia lib dirs to LD_LIBRARY_PATH (torch/RTX fix)"

exec "${HOME}/isaacsim/isaac-sim.sh" --enable isaacsim.ros2.bridge
