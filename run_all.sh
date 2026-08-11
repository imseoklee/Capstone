#!/usr/bin/env bash
# One-shot launcher: opens Isaac Sim, Nav2+RViz, and the planner in 3 tabs of a
# single gnome-terminal window.
#
# ⚠️ Isaac 은 One_AMR 방식(수동 Play)이다. Isaac 탭은 스테이지를 열기만 하므로, 사람이
#    직접: 스테이지 열기 -> Script Editor 에서 isaac_lift_bridge.py 실행 -> Play 를 눌러야
#    한다(자동 Play/Stop/Play 폐기 — static TF latch 누락 방지). Play 전까지 /clock 이
#    안 나오므로 아래 Nav2/Planner 탭은 자동으로 대기한다.
#
# Ordering is self-correcting (not fixed sleeps):
#   - Isaac tab: 스테이지 열림 -> (사람이 bridge 실행 + Play)
#   - Nav2 tab waits for Isaac's /clock (i.e. it is Playing) before launching.
#   - Planner tab waits for Nav2's bt_navigator nodes before launching.
# So each tab simply waits as long as the one before it needs.
set -e

ROOT="${HOME}/Capstone-Capstone_version4_2"

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "[run_all] gnome-terminal not found. Run these in 3 separate terminals instead:" >&2
  echo "  ${ROOT}/run_isaac.sh" >&2
  echo "  ${ROOT}/run_nav2.sh" >&2
  echo "  ${ROOT}/run_planner.sh" >&2
  exit 1
fi

# Always start from a clean slate. A leftover Isaac Sim from a previous run is
# the #1 cause of a segfault on the next launch (two GPU/sim contexts collide),
# so kill any stragglers before opening new windows. Set RUN_ALL_NO_CLEAN=1 to
# skip this if you really want to keep an existing session.
if [[ "${RUN_ALL_NO_CLEAN:-0}" != "1" ]]; then
  "${ROOT}/stop_all.sh" || true
  sleep 2
fi

echo "[run_all] opening 3 terminal windows (Isaac / Nav2+RViz / Planner) — fully automatic"

# NOTE: gnome-terminal cannot reliably open multiple tabs that each run a
# different command in one invocation (the `--` swallows the rest of the line),
# so we open three SEPARATE windows instead — one per stage.
# `exec bash` keeps each window open after its process exits, so logs stay visible.
gnome-terminal --title="1-IsaacSim"  -- bash -lc "'${ROOT}/run_isaac.sh'; exec bash"
gnome-terminal --title="2-Nav2+RViz" -- bash -lc "'${ROOT}/run_nav2.sh'; exec bash"
gnome-terminal --title="3-Planner"   -- bash -lc "'${ROOT}/run_planner.sh'; exec bash"
