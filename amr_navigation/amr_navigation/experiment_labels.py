"""실험 조건 라벨링 + 조건별 결과 폴더 규칙 (experiment_runner / collect_experiment 공용).

한 실험 조건 = 그 실행이 처리한 **주문 시퀀스**. 결과는 조건별 폴더에 쌓는다:

    result/B_02_Result/          단일주문 B
    result/E_K_B_H_02_Result/    4주문 E→K→B→H

라벨은 `PalletBin_Order` 파일이 아니라 **결과 JSON 안의 orders** 에서 뽑는다. 주문 파일은
플래너 기동 시 1회만 읽히므로 실행 중 편집돼 있으면 실제 실행 내용과 어긋난다
(실측 2026-08-04: 주문 파일은 4주문인 채로 B_02 단독 실험으로 알고 진행될 뻔했다).

회차 번호는 폴더에 이미 있는 마지막 번호 뒤로 이어붙인다 — 10회씩 세 번 돌리면 1..30.
"""

import glob
import os

RESULT_DIR_SUFFIX = "_Result"


def trial_no(path) -> int:
    """'.../trial_12.json' -> 12 (숫자가 없으면 0)."""
    digits = "".join(ch for ch in os.path.basename(path) if ch.isdigit())
    return int(digits) if digits else 0


def trial_files(directory) -> list:
    """디렉터리 안의 trial_*.json 을 회차 번호 순으로.

    사전식 정렬이면 trial_10 이 trial_2 앞에 온다 — 30회 실험에서 순서가 뒤섞인다.
    """
    return sorted(glob.glob(os.path.join(directory, "trial_*.json")), key=trial_no)


def order_signature(data) -> tuple:
    """결과 JSON -> (('E','02'), ('K','02'), ...) 주문 시퀀스."""
    sig = []
    for order in (data or {}).get("orders") or []:
        name = order.get("target_name") or ""
        parts = name.split("_")
        if len(parts) >= 3:
            sig.append((parts[-2], parts[-1]))
        elif name:
            sig.append((name, ""))
    return tuple(sig)


def label_from_signature(sig) -> str:
    """(('E','02'),('K','02'),...) -> 'E_K_B_H_02'. 주문이 없으면 ''."""
    if not sig:
        return ""
    letters = [s[0] for s in sig]
    suffixes = {s[1] for s in sig if s[1]}
    suffix = suffixes.pop() if len(suffixes) == 1 else ""
    return "_".join(letters) + (f"_{suffix}" if suffix else "")


def label_from_result(data) -> str:
    return label_from_signature(order_signature(data))


def labeled_dir(result_dir, label) -> str:
    return os.path.join(result_dir, f"{label}{RESULT_DIR_SUFFIX}")


def existing_max_trial(directory) -> int:
    return max((trial_no(p) for p in trial_files(directory)), default=0)


def next_session_dir(directory) -> str:
    """세션별 부속 파일(summary/latest_result/...) 보관 폴더 — session_1, session_2 …

    회차 파일과 달리 이들은 회차마다 갈라지지 않는 단일 파일이라, 세션을 나누지 않으면
    다음 세션이 덮어쓴다.
    """
    n = 1
    while os.path.exists(os.path.join(directory, f"session_{n}")):
        n += 1
    return os.path.join(directory, f"session_{n}")
