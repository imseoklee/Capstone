"""주문 조합 → 결과 폴더 라벨. v4_2 의 experiment_labels 를 One_AMR 구조에 맞춘 것.

왜 필요한가: 지금은 모든 실험이 result/ 하나에 쌓이고, 다음 실험을 돌리면 직전
회차들이 .prev 로 밀린다(_invalidate_stale_outputs). 그래서 "B_02 를 10회" 와
"E/K/B/H 4주문" 결과가 같은 자리를 두고 덮어쓴다. 주문 조합별로 폴더를 갈라
누적하면 조건별 비교가 가능해진다.

v4_2 와 다른 점 — **디렉터리 레이아웃**:
    v4_2   : <label>_Result/trial_N.json        (결과 파일이 로봇 구분 없이 1개)
    One_AMR: <label>_Result/<namespace>/trial_N.json
One_AMR 은 두 인스턴스가 각자 미션을 돌려 result/<ns>/ 로 갈라 쓰고, render_kpi
._load_results 도 그 구조(result_dir/<ns>/trial_*.json)를 전제한다. 그래서 라벨
폴더 안에도 같은 ns 계층을 유지해야 render_kpi 를 그대로 재사용할 수 있다.
"""

import os

RESULT_DIR_SUFFIX = "_Result"


def label_from_orders(orders) -> str:
    """주문 목록 → 라벨. ["PalletBin_B_02"] → "B_02".

    ["PalletBin_E_02", "PalletBin_K_02", "PalletBin_B_02", "PalletBin_H_02"]
        → "E_K_B_H_02"
    접미사("02")는 **모든 주문이 같을 때만** 뒤에 한 번 붙인다. 섞여 있으면 라인
    문자만 이어 붙인다(어느 주문이 _01 인지 라벨로 표현할 방법이 없으므로).
    주문 순서는 보존한다 — 처리 순서가 곧 실험 조건이다.
    """
    parts = []
    suffixes = set()
    for name in orders or []:
        segments = str(name).strip().split("_")
        if len(segments) < 3:
            continue
        parts.append(segments[-2])
        suffixes.add(segments[-1])
    if not parts:
        return ""
    suffix = suffixes.pop() if len(suffixes) == 1 else ""
    return "_".join(parts) + (("_" + suffix) if suffix else "")


def labeled_dir(result_dir: str, label: str) -> str:
    """result/<label>_Result 경로. label 이 비면 빈 문자열(= 조건별 저장 안 함)."""
    if not label:
        return ""
    return os.path.join(result_dir, label + RESULT_DIR_SUFFIX)


def trial_no(path: str) -> int:
    """파일명에서 회차 번호. trial_12.json → 12. 없으면 0."""
    digits = "".join(ch for ch in os.path.basename(path) if ch.isdigit())
    return int(digits) if digits else 0


def existing_max_trial(directory: str) -> int:
    """라벨 폴더에 이미 쌓인 최대 회차 번호. 없으면 0.

    다음 세션의 회차 번호 오프셋으로 쓴다. 10 회씩 세 번 돌리면 1..30 이 누적되어
    render_kpi 가 30 회 전체를 한 번에 집계한다.
    One_AMR 은 ns 하위에 trial 이 있으므로 한 겹 더 내려가 스캔한다.
    """
    if not directory or not os.path.isdir(directory):
        return 0
    best = 0
    for entry in os.listdir(directory):
        ns_dir = os.path.join(directory, entry)
        if not os.path.isdir(ns_dir) or entry.startswith("session_"):
            continue
        for name in os.listdir(ns_dir):
            if name.startswith("trial_") and name.endswith(".json"):
                best = max(best, trial_no(name))
    return best


def next_session_dir(directory: str) -> str:
    """비어 있는 session_N 경로. 존재 여부로만 판단하고 생성하지는 않는다."""
    index = 1
    while os.path.isdir(os.path.join(directory, "session_%d" % index)):
        index += 1
    return os.path.join(directory, "session_%d" % index)
