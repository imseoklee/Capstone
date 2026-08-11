#!/usr/bin/env python3
"""result/ 에 남은 회차 결과를 실험 조건별 폴더로 모으고 KPI 리포트를 만든다.

**보통은 필요 없다** — experiment_runner 가 회차마다 `result/<라벨>_Result/` 에 직접
누적 저장하고 마지막에 리포트까지 만든다(`experiment_labels` 참고). 이 스크립트는
그 기능이 없던 시절에 돌린 실행이나, 라벨 자동 판별이 실패한 실행의 결과를 나중에
수습할 때 쓴다.

사용법:
    python3 amr_navigation/scripts/collect_experiment.py            # 라벨 자동
    python3 amr_navigation/scripts/collect_experiment.py B_02       # 라벨 직접 지정
    python3 amr_navigation/scripts/collect_experiment.py --dry-run  # 계획만 확인

이미 대상 폴더에 들어간 회차는 **내용 해시로 걸러 건너뛴다.** 러너가 자동 저장한 뒤에
이 스크립트를 또 돌려도 같은 회차가 두 번 쌓이지 않는다.
"""

import argparse
import hashlib
import json
import os
import shutil
import sys

ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)
sys.path.insert(0, os.path.join(ROOT, "amr_navigation"))

from amr_navigation import experiment_labels  # noqa: E402

DEFAULT_RESULT_DIR = os.path.join(ROOT, "result")

# 회차 파일과 함께 세션 폴더에 남겨 둘 부속 산출물.
SIDE_FILES = (
    "summary.json",
    "latest_result.json",
    "latest_result.md",
    "amcl_diagnostics.csv",
    "result_log",
)


def _load(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _sha(path):
    try:
        with open(path, "rb") as handle:
            return hashlib.sha256(handle.read()).hexdigest()
    except OSError:
        return None


def _dest_signature(dest_dir):
    for path in experiment_labels.trial_files(dest_dir):
        data = _load(path)
        if data:
            return experiment_labels.order_signature(data)
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("label", nargs="?", default=None,
                        help="실험 라벨(예: B_02). 생략하면 결과 JSON 에서 자동 판별.")
    parser.add_argument("--result-dir", default=DEFAULT_RESULT_DIR,
                        help=f"원본 result 폴더 (기본 {DEFAULT_RESULT_DIR})")
    parser.add_argument("--dry-run", action="store_true",
                        help="실제로 옮기지 않고 계획만 출력")
    parser.add_argument("--copy", action="store_true",
                        help="이동 대신 복사(원본 result/ 를 그대로 남긴다)")
    args = parser.parse_args(argv)

    result_dir = os.path.expanduser(args.result_dir)
    sources = experiment_labels.trial_files(result_dir)
    if not sources:
        print(f"[collect] {result_dir} 에 trial_*.json 이 없습니다.")
        return 1

    # --- 주문 시퀀스 일치 검사 (섞이면 평균이 무의미해진다) -----------------
    sigs = {}
    for path in sources:
        data = _load(path)
        if data is None:
            print(f"[collect] 읽기 실패, 건너뜀: {path}")
            continue
        sigs.setdefault(experiment_labels.order_signature(data), []).append(
            os.path.basename(path))
    if not sigs:
        print("[collect] 읽을 수 있는 회차 파일이 없습니다.")
        return 1
    if len(sigs) > 1:
        print("[collect] ✗ 회차마다 주문 구성이 다릅니다. 한 폴더에 섞으면 안 됩니다:")
        for sig, files in sigs.items():
            print(f"    {experiment_labels.label_from_signature(sig)}: {', '.join(files)}")
        return 1
    sig = next(iter(sigs))

    label = args.label or experiment_labels.label_from_signature(sig)
    if not label:
        print("[collect] 라벨을 판별할 수 없습니다. 인자로 직접 지정하세요.")
        return 1
    dest_dir = experiment_labels.labeled_dir(result_dir, label)

    # --- 대상 폴더가 다른 조건의 결과를 갖고 있으면 중단 --------------------
    if os.path.isdir(dest_dir):
        dest_sig = _dest_signature(dest_dir)
        if dest_sig and dest_sig != sig:
            print(f"[collect] ✗ {dest_dir} 에는 다른 조건"
                  f"({experiment_labels.label_from_signature(dest_sig)})의 회차가 있습니다.")
            return 1

    # --- 이미 반영된 회차는 내용 해시로 제외 --------------------------------
    dest_hashes = {_sha(p) for p in experiment_labels.trial_files(dest_dir)} \
        if os.path.isdir(dest_dir) else set()
    pending, already = [], []
    for path in sources:
        (already if _sha(path) in dest_hashes else pending).append(path)

    print(f"[collect] 라벨   : {label}  (주문 {len(sig)}개: "
          f"{', '.join('_'.join(s) for s in sig)})")
    print(f"[collect] 대상   : {dest_dir}")
    if already:
        print(f"[collect] 이미 반영됨({len(already)}개, 건너뜀): "
              f"{', '.join(os.path.basename(p) for p in already)}")
    if not pending:
        print("[collect] 새로 옮길 회차가 없습니다.")
        if os.path.isdir(dest_dir) and not args.dry_run:
            # 리포트만 최신화한다(회차는 그대로여도 render_kpi 가 바뀌었을 수 있다).
            from amr_navigation import render_kpi
            render_kpi.main([dest_dir])
        return 0

    offset = experiment_labels.existing_max_trial(dest_dir) if os.path.isdir(dest_dir) else 0
    session_dir = experiment_labels.next_session_dir(dest_dir)
    verb = "복사" if args.copy else "이동"
    print(f"[collect] 회차   : {len(pending)}개를 "
          f"{offset + 1}~{offset + len(pending)} 번으로 {verb}")

    plan = [(p, os.path.join(dest_dir, f"trial_{offset + i}.json"))
            for i, p in enumerate(pending, start=1)]
    for name in SIDE_FILES:
        src = os.path.join(result_dir, name)
        if os.path.exists(src):
            plan.append((src, os.path.join(session_dir, name)))

    for src, dst in plan:
        print(f"    {os.path.relpath(src, result_dir)} -> "
              f"{os.path.relpath(dst, result_dir)}")
    if args.dry_run:
        print("[collect] --dry-run: 아무것도 옮기지 않았습니다.")
        return 0

    os.makedirs(session_dir, exist_ok=True)
    for src, dst in plan:
        if os.path.exists(dst):
            print(f"[collect] ✗ 대상이 이미 존재합니다(덮어쓰지 않음): {dst}")
            return 1
        # 부속 파일은 항상 복사 — result/ 의 최신 상태를 지우지 않는다.
        if args.copy or os.path.dirname(dst) == session_dir:
            shutil.copy2(src, dst)
        else:
            shutil.move(src, dst)

    # 회차 재번호 매핑을 남긴다. 실패 회차가 있으면 원본 번호에 결번이 생기는데
    # (실측: 10회 중 5·8 실패 → 1,2,3,4,6,7,9,10 이 1..8 로 압축), 매핑이 없으면
    # 리포트의 회차 번호를 실행 로그와 대조할 수 없다.
    manifest = {
        "label": label,
        "source_result_dir": result_dir,
        "trials": [{"source": os.path.basename(s), "stored": os.path.basename(d)}
                   for s, d in plan if os.path.dirname(d) == dest_dir],
    }
    try:
        with open(os.path.join(session_dir, "collect_manifest.json"), "w",
                  encoding="utf-8") as handle:
            json.dump(manifest, handle, indent=2, ensure_ascii=False)
    except OSError as exc:
        print(f"[collect] 매니페스트 기록 실패: {exc}")

    total = experiment_labels.existing_max_trial(dest_dir)
    print(f"[collect] 완료: {dest_dir} 에 총 {total} 회차")

    from amr_navigation import render_kpi
    render_kpi.main([dest_dir])
    return 0


if __name__ == "__main__":
    sys.exit(main())
