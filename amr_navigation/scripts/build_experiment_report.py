#!/usr/bin/env python3
"""조건별 결과 폴더(result/<라벨>_Result) -> 정리된 리포트 폴더(result/<라벨>_Report).

`render_kpi` 가 만드는 kpi_report.html 은 회차 데이터의 **원본 뷰**다. 이 스크립트는
그 위에 실험 보고용 정리를 얹는다:

  1. 요약 KPI (평균·95%CI·변동계수·성공/실패)
  2. 회차별 원자료 표
  3. 주문 × 역할 처리시간 표 (평균 ± 표준편차)
  4. 6분류 카테고리 내역 표
  5. **절대 시간축 평균 간트차트** — 주문별 support/main 두 행을 미션 시작 기준으로
     배치해 두 역할의 상호작용(support 가 dig 하는 동안 main 은 gate 대기)이 보인다
  6. 대표 회차(총시간 중앙값)의 절대 시간축 간트차트
  7. 로봇별 총계 (이동거리 · Nav2 시간 · 카테고리)

사용법:
    python3 amr_navigation/scripts/build_experiment_report.py E_K_B_H_02
    python3 amr_navigation/scripts/build_experiment_report.py --src result/X_Result --out result/X_Report
"""

import argparse
import json
import os
import statistics
import sys

ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)
sys.path.insert(0, os.path.join(ROOT, "amr_navigation"))

from amr_navigation import experiment_labels  # noqa: E402
from amr_navigation.render_kpi import (  # noqa: E402
    CATEGORY_ORDER,
    _anchor_offset,
    _category_totals,
    _esc,
    _legend,
    _order_label,
    _phase_color_map,
    _segments,
    _stats,
    _svg_gantt,
)

ROLES = (("amr1", "support (블로커)"), ("amr2", "main (타겟)"))

# 주 지표(work_completion_excl_return)에서 빠지는 카테고리.
RETURN_CAT = "복귀"


def _load(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _fmt2(v, unit=""):
    return f"{v:.2f}{unit}" if isinstance(v, (int, float)) else "—"


def _table(headers, rows, first_col_left=True):
    head = "".join(f"<th>{_esc(h)}</th>" for h in headers)
    body = []
    for row in rows:
        cells = []
        for i, cell in enumerate(row):
            cls = " class='rl'" if i == 0 and first_col_left else ""
            cells.append(f"<td{cls}>{cell}</td>")
        body.append("<tr>" + "".join(cells) + "</tr>")
    return (f"<table><thead><tr>{head}</tr></thead>"
            f"<tbody>{''.join(body)}</tbody></table>")


def build(src_dir, label, session_summary):
    paths = experiment_labels.trial_files(src_dir)
    trials = [(p, _load(p)) for p in paths]
    trials = [(p, d) for p, d in trials if d]
    if not trials:
        return None, f"{src_dir} 에 읽을 수 있는 trial_*.json 이 없습니다."

    totals = [d.get("total_processing_time_sec") for _, d in trials]
    totals = [t for t in totals if isinstance(t, (int, float))]
    st = _stats(totals)
    n = len(trials)

    body = [f"<h1>{_esc(label)} — 협업 2 AMR 반복실험 리포트</h1>"]

    # --- 1. 요약 -----------------------------------------------------------
    orders = [_order_label(o) for o in (trials[0][1].get("orders") or [])]
    failed = (session_summary or {}).get("failed_trials") or []
    attempted = (session_summary or {}).get("repeat_count")
    cv = (st["std"] / st["mean"] * 100.0) if st and st["mean"] else 0.0
    body.append("<h2>1. 요약</h2>")
    body.append(
        "<p class='kpi'>"
        f"주문 {len(orders)}개 (<b>{' → '.join(orders)}</b>) · 성공 <b>{n}</b>회"
        + (f" / 시도 {attempted}회" if attempted else "")
        + (f" · 실패 회차 <b>{failed}</b>" if failed else "")
        + "</p>")
    if st:
        body.append(
            "<p class='kpi'>처리시간(주 지표, <b>복귀 제외</b>) 평균 "
            f"<b>{st['mean']:.2f} s</b> · 95%CI [{st['mean']-st['ci']:.2f}, "
            f"{st['mean']+st['ci']:.2f}] · 표준편차 {st['std']:.2f} s · "
            f"변동계수 <b>{cv:.1f}%</b> · 범위 {min(totals):.1f}~{max(totals):.1f} s</p>")
    mo = _stats([d.get("mean_order_processing_time_sec") for _, d in trials])
    wr = _stats([d.get("total_with_return_sec") for _, d in trials])
    rt = _stats([d.get("return_time_sec") for _, d in trials])
    aux = []
    if mo:
        aux.append(f"주문당 평균 <b>{mo['mean']:.2f} s</b>")
    if wr:
        aux.append(f"복귀 포함 <b>{wr['mean']:.2f} s</b>")
    if rt:
        aux.append(f"복귀 구간 <b>{rt['mean']:.2f} s</b>")
    if aux:
        body.append("<p class='note'>보조지표 — " + " · ".join(aux) + "</p>")

    # --- 2. 회차별 원자료 ---------------------------------------------------
    body.append("<h2>2. 회차별 원자료</h2>")
    rows = []
    for path, d in trials:
        rows.append([
            experiment_labels.trial_no(path),
            _fmt2(d.get("total_processing_time_sec")),
            _fmt2(d.get("mean_order_processing_time_sec")),
            _fmt2(d.get("total_with_return_sec")),
            _fmt2(d.get("return_time_sec")),
        ])
    body.append(_table(["회차", "처리시간(복귀 제외, s)", "주문당 평균(s)",
                        "복귀 포함(s)", "복귀(s)"], rows))
    if failed:
        body.append(f"<p class='note'>※ 회차 번호는 이 폴더 기준으로 재부여된 값이다. "
                    f"원본 실행에서는 {failed} 회차가 실패해 결번이 있었다 — 매핑은 "
                    f"session_*/collect_manifest.json 참고.</p>")

    # --- 3. 주문 × 역할 -----------------------------------------------------
    # (order, amr) -> 회차별 작업시간(복귀 제외) / 복귀 / 카테고리별 값.
    # **복귀를 합계에서 뺀다** — 주 지표가 work_completion_excl_return 이므로 여기서
    # 복귀를 포함하면 표와 헤드라인 KPI 의 기준이 어긋난다. 실측(2026-08-04): 한 회차의
    # H_02 main 복귀가 188.7 s(평시 ~10 s)로 튀어 그 주문 평균이 102 → 122 s 로 부풀었다.
    # 그 회차의 total_processing_time_sec 은 428.5 s 로 정상이었다.
    agg, agg_ret, agg_cat, anchors = {}, {}, {}, {}
    for _, d in trials:
        for order in d.get("orders") or []:
            olabel = _order_label(order)
            for amr, rlabel in ROLES:
                key = (olabel, amr, rlabel)
                cats = _category_totals(_segments(order, amr))
                agg.setdefault(key, []).append(
                    sum(v for c, v in cats.items() if c != RETURN_CAT))
                agg_ret.setdefault(key, []).append(cats.get(RETURN_CAT, 0.0))
                for cat, v in cats.items():
                    agg_cat.setdefault(key, {}).setdefault(cat, []).append(v)
                off = _anchor_offset(d, order, amr)
                if off is not None:
                    anchors.setdefault(key, []).append(off)

    body.append("<h2>3. 주문 · 역할별 작업시간 (복귀 제외)</h2>")
    body.append("<p class='note'>주 지표와 기준을 맞춰 <b>복귀 구간을 제외</b>한 값이다. "
                "복귀는 다음 주문 배치에 따라 크게 변동해 작업 성능과 무관하다.</p>")
    rows = []
    for (olabel, amr, rlabel), vals in agg.items():
        s = _stats(vals)
        r = _stats(agg_ret[(olabel, amr, rlabel)])
        rows.append([f"{olabel} · {rlabel}", f"{s['mean']:.2f}", f"{s['std']:.2f}",
                     f"[{s['mean']-s['ci']:.2f}, {s['mean']+s['ci']:.2f}]",
                     f"{r['mean']:.1f}" if r else "—", s["n"]])
    body.append(_table(["주문 · 역할", "작업시간 평균(s)", "표준편차(s)", "95% 신뢰구간",
                        "복귀 평균(s)", "N"], rows))

    # --- 4. 카테고리 내역 ---------------------------------------------------
    cats_present = [c for c in CATEGORY_ORDER
                    if any(c in v for v in agg_cat.values())]
    body.append("<h2>4. 6분류 카테고리 내역 (평균, s)</h2>")
    rows = []
    for (olabel, amr, rlabel) in agg_cat:
        row = [f"{olabel} · {rlabel}"]
        for cat in cats_present:
            vals = agg_cat[(olabel, amr, rlabel)].get(cat)
            row.append(f"{statistics.fmean(vals):.1f}" if vals else "—")
        row.append(f"<b>{statistics.fmean(agg[(olabel, amr, rlabel)]):.1f}</b>")
        rows.append(row)
    body.append(_table(["주문 · 역할"] + cats_present + ["합계(복귀 제외)"], rows))

    phase_colors = _phase_color_map(cats_present)

    # --- 5. 평균 간트(절대 시간축) ------------------------------------------
    body.append("<h2>5. 평균 간트차트 (미션 시작 기준 절대 시간축)</h2>")
    body.append("<p class='note'>각 행의 시작 위치는 그 역할이 해당 주문에서 처음 움직인 "
                "시각의 평균이고, 막대는 카테고리별 평균 소요시간이다. 두 역할이 겹치는 "
                "구간이 곧 협업으로 병렬화된 시간이다.</p>")
    mean_rows = []
    for (olabel, amr, rlabel) in agg_cat:
        key = (olabel, amr, rlabel)
        segs = [(c, statistics.fmean(v)) for c, v in agg_cat[key].items()]
        start = statistics.fmean(anchors[key]) if anchors.get(key) else 0.0
        mean_rows.append((f"{olabel} · {rlabel}", start, segs))
    body.append(_svg_gantt(mean_rows, phase_colors))
    body.append(_legend(phase_colors))

    # --- 6. 대표 회차 -------------------------------------------------------
    median = statistics.median(totals)
    rep_path, rep = min(trials, key=lambda t: abs(
        (t[1].get("total_processing_time_sec") or 0) - median))
    body.append(f"<h2>6. 대표 회차 간트차트 "
                f"(회차 {experiment_labels.trial_no(rep_path)}, "
                f"총 {rep.get('total_processing_time_sec'):.1f} s — 중앙값에 가장 가까움)</h2>")
    rep_rows = []
    for order in rep.get("orders") or []:
        olabel = _order_label(order)
        for amr, rlabel in ROLES:
            off = _anchor_offset(rep, order, amr) or 0.0
            rep_rows.append((f"{olabel} · {rlabel}", off,
                             list(_category_totals(_segments(order, amr)).items())))
    body.append(_svg_gantt(rep_rows, phase_colors))
    body.append(_legend(phase_colors))

    # --- 7. 로봇별 총계 -----------------------------------------------------
    body.append("<h2>7. 로봇별 총계 (회차 평균)</h2>")
    rows = []
    for amr, rlabel in ROLES:
        recs = [d.get(amr) or {} for _, d in trials]
        ns = next((r.get("namespace") for r in recs if r.get("namespace")), amr)
        role = next((r.get("role") for r in recs if r.get("role")), "—")
        dist = _stats([r.get("distance_total_m") for r in recs])
        act = _stats([r.get("active_total_sec") for r in recs])
        nav = _stats([r.get("nav2_total_sec") for r in recs])
        rows.append([
            f"{ns}<br><span class='sub'>{_esc(rlabel)} · {_esc(role)}</span>",
            f"{dist['mean']:.1f} ± {dist['std']:.1f}" if dist else "—",
            f"{act['mean']:.1f} ± {act['std']:.1f}" if act else "—",
            f"{nav['mean']:.1f} ± {nav['std']:.1f}" if nav else "—",
        ])
    body.append(_table(["로봇", "이동거리(m)", "가동시간(s)", "Nav2 시간(s)"], rows))

    data = {
        "label": label,
        "orders": orders,
        "trials_used": n,
        "failed_trials": failed,
        "total_processing_time_sec": {
            "mean": st["mean"], "std": st["std"], "ci95": st["ci"],
            "min": min(totals), "max": max(totals), "cv_percent": cv,
            "values": totals,
        } if st else None,
        "per_order_role_work_sec": {
            f"{o}|{r}": {"mean": statistics.fmean(v),
                         "return_mean": statistics.fmean(agg_ret[(o, _a, r)]),
                         "n": len(v)}
            for (o, _a, r), v in agg.items()
        },
    }
    return _html(label, "".join(body)), data


_CSS = """
body{font-family:sans-serif;margin:24px;color:#222;background:#fafafa;max-width:1140px}
h1{font-size:22px} h2{font-size:17px;margin-top:30px;border-bottom:2px solid #ddd;padding-bottom:4px}
table{border-collapse:collapse;margin:8px 0 18px;font-size:13px;background:#fff}
th,td{border:1px solid #ddd;padding:5px 9px;text-align:right}
th{background:#f0f0f0} td.rl{text-align:left;font-weight:600}
.sub{font-weight:400;color:#777;font-size:11px}
.legend{margin:8px 0 14px;font-size:12px}
.legend span{margin-right:14px;white-space:nowrap;display:inline-block}
.legend i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:4px;vertical-align:-1px}
.kpi{font-size:13px;background:#eef;padding:9px 13px;border-radius:6px;display:inline-block;margin:4px 0}
.note{color:#777;font-size:12px;margin:6px 0 12px}
"""


def _html(label, body):
    return (f"<!doctype html><html lang='ko'><head><meta charset='utf-8'>"
            f"<meta name='viewport' content='width=device-width,initial-scale=1'>"
            f"<title>{_esc(label)} 실험 리포트</title><style>{_CSS}</style></head>"
            f"<body>{body}<p class='note'>역할: support = 블로커(_01) 추출·재배치, "
            f"main = 타겟(_02) 회수·PackingStation 운반. 시간은 모두 시뮬레이션 시간이다. "
            f"주 지표는 복귀 구간을 제외한 처리시간.</p></body></html>")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("label", nargs="?", help="실험 라벨 (예: E_K_B_H_02)")
    parser.add_argument("--src", help="결과 폴더 경로 (라벨 대신 직접 지정)")
    parser.add_argument("--out", help="리포트 출력 폴더 (기본 result/<라벨>_Report)")
    args = parser.parse_args(argv)

    result_dir = os.path.join(ROOT, "result")
    if args.src:
        src = os.path.expanduser(args.src)
        label = args.label or os.path.basename(src.rstrip("/")).replace("_Result", "")
    elif args.label:
        label = args.label
        src = experiment_labels.labeled_dir(result_dir, label)
    else:
        parser.error("label 또는 --src 중 하나는 필요합니다.")
    if not os.path.isdir(src):
        print(f"[report] 결과 폴더가 없습니다: {src}")
        return 1

    session_summary = None
    for name in sorted(os.listdir(src)):
        cand = os.path.join(src, name, "summary.json")
        if name.startswith("session_") and os.path.exists(cand):
            session_summary = _load(cand)
    out = os.path.expanduser(args.out) if args.out \
        else os.path.join(result_dir, f"{label}_Report")

    html, data = build(src, label, session_summary)
    if html is None:
        print(f"[report] {data}")
        return 1
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "index.html"), "w", encoding="utf-8") as handle:
        handle.write(html)
    with open(os.path.join(out, "summary_kpi.json"), "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2, ensure_ascii=False)
    print(f"[report] 생성: {os.path.join(out, 'index.html')}")
    print(f"[report] 생성: {os.path.join(out, 'summary_kpi.json')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
