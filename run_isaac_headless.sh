#!/usr/bin/env bash
# Terminal 1 (headless): Isaac Sim + lift bridge + Play 를 사람 손 없이 기동한다.
#
# GUI 방식(run_isaac.sh)은 사람이 셋을 손으로 했다:
#   스테이지 열기 → Script Editor 에서 isaac_lift_bridge.py 실행 → Play
# headless 에는 Script Editor 도 Play 버튼도 없으므로 run_isaac_headless.py 가
# 그 순서를 코드로 수행한다. 브리지 코드 자체는 수정하지 않았다.
#
# 사용:
#   ./run_isaac_headless.sh              # 창 없이 (기본)
#   CAPSTONE_HEADLESS=0 ./run_isaac_headless.sh   # 창 띄우고 같은 자동화 순서 (디버그용)
set -e

source "${HOME}/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh"

ISAAC_PY="${HOME}/isaacsim/python.sh"
RUNNER="${CAPSTONE_ROOT}/run_isaac_headless.py"

if [[ ! -x "${ISAAC_PY}" ]]; then
  echo "[run_isaac_headless] ERROR: ${ISAAC_PY} 없음 (Isaac Sim 설치 경로 확인)" >&2
  exit 1
fi
if [[ ! -f "${RUNNER}" ]]; then
  echo "[run_isaac_headless] ERROR: ${RUNNER} 없음" >&2
  exit 1
fi

# 남아 있는 Isaac 인스턴스 정리. 두 개가 동시에 뜨면 GPU/sim 컨텍스트가 충돌해
# segfault 난다. 건너뛰려면 CAPSTONE_NO_CLEAN=1.
if [[ "${CAPSTONE_NO_CLEAN:-0}" != "1" ]] && pgrep -f "isaacsim/kit/kit" >/dev/null 2>&1; then
  echo "[run_isaac_headless] killing leftover Isaac Sim ..."
  pkill -9 -f "isaacsim/kit/kit" || true
  sleep 3
fi

export CAPSTONE_STAGE="${CAPSTONE_STAGE:-${CAPSTONE_ROOT}/environment/usd/Capston_Map01_RE.usd}"
export CAPSTONE_LIFT_BRIDGE="${CAPSTONE_LIFT_BRIDGE:-${CAPSTONE_ROOT}/amr_navigation/isaac_lift_bridge.py}"
export CAPSTONE_HEADLESS="${CAPSTONE_HEADLESS:-1}"
# 렌더 관련 실험용 스위치. 지정하지 않으면 run_isaac_headless.py 가 headless 기본값
# (asyncRendering=0)을 넣는다. 값이 실제로 브리지까지 갔는지 아래 echo 로 확인할 것 —
# 예전에 프리픽스가 전달되지 않아 known-good 설정으로 측정하고는 실험이 끝난 줄 안 적이 있다.
[[ -n "${CAPSTONE_ASYNC_RENDERING:-}" ]] && export CAPSTONE_ASYNC_RENDERING
[[ -n "${CAPSTONE_ASYNC_RENDERING_LOWLATENCY:-}" ]] && export CAPSTONE_ASYNC_RENDERING_LOWLATENCY
echo "[run_isaac_headless] asyncRendering=${CAPSTONE_ASYNC_RENDERING:-<기본:0>} lowLatency=${CAPSTONE_ASYNC_RENDERING_LOWLATENCY:-<기본:1>}"

echo "[run_isaac_headless] stage       : ${CAPSTONE_STAGE}"
echo "[run_isaac_headless] lift bridge : ${CAPSTONE_LIFT_BRIDGE}"
echo "[run_isaac_headless] headless    : ${CAPSTONE_HEADLESS}"

exec "${ISAAC_PY}" "${RUNNER}"
