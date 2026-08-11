#!/usr/bin/env python3
"""협업(v4_2) vs 비협업(One_AMR) 비교 리포트.

같은 주문 조건을 두 시스템에서 반복 실행한 결과를 나란히 놓는다.

  협업   : result/<라벨>_Result/trial_*.json            (이 워크스페이스)
  비협업 : <ONE_AMR>/result/<라벨>_Result/<ns>/trial_*.json

**KPI 기준이 같다는 근거** — 두 시스템 모두 "첫 이동 → 작업 완료"이고 복귀는 뺀다:
  v4_2    total_processing_time_sec           = work_end_time - mission_start_time
  One_AMR durations.total_processing_time_sec = final_delivery_time - amr1_move_start_time

★ 2026-08-06: 예전엔 One_AMR 쪽을 `durations.total_time_sec` 으로 읽었는데 그 필드는
  **복귀 포함**(= amr1_home_arrival_time - amr1_move_start_time)이다. 실측 B_H trial_1:
  total_time_sec 268.983(복귀 포함) vs total_processing_time_sec 234.733(복귀 제외).
  복귀 제외인 v4_2 값과 붙여 놓으면 비협업이 ~34 s(15%) 부풀어 **협업에 유리하게**
  편향된다. 복귀 포함 값은 별도 보조 행으로만 보여준다.

★ 2026-08-06: One_AMR 회차 파일은 `result/<ns>/` 가 아니라 조건별 폴더
  `result/<라벨>_Result/<ns>/` 에 쌓인다. 예전 경로만 뒤지면 조용히 0 회차가 잡혀
  비협업 열이 통째로 비는데, 리포트는 정상 생성돼 알아채기 어렵다.

3단 지표 구조(2026-08-06 확정):
  Tier 1 주 지표   makespan(복귀 제외) — 같은 주문셋끼리만 비교
  Tier 2 메커니즘  주문당 digging time (pre_dock 도착 → target 을 싣고 pre_dock 복귀)
                   이동거리에 둔감해 라인이 달라도 비교 가능. **union/sum 집계 금지**
                   (실측상 정반대 결론이 난다) — 주문 단위로만 본다.
  Tier 3 자원비용  로봇시간 = 참여 로봇 수 × 구간 벽시계. 협업은 digging 에 2대가 묶인다.

**두 패키지 모두 이름이 `amr_navigation`** 이라 일반 import 로는 동시에 못 올린다.
One_AMR 쪽은 파일 경로로 직접 로드해 구간 정의(SEGMENTS)를 원본 그대로 재사용한다 —
복사해 두면 저쪽이 바뀌었을 때 조용히 어긋난다.

사용법:
    python3 amr_navigation/scripts/compare_experiments.py B_02
    python3 amr_navigation/scripts/compare_experiments.py B_02 --one-amr-root ~/other
"""

import argparse
import glob
import importlib.util
import json
import math
import os
import statistics
import sys

ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)
ONE_AMR_ROOT = os.path.expanduser("~/Capstone-Capston_Workspace_One_AMR")
sys.path.insert(0, os.path.join(ROOT, "amr_navigation"))

from amr_navigation import experiment_labels  # noqa: E402
from amr_navigation.render_kpi import (  # noqa: E402
    CATEGORY_ORDER,
    _category_totals,
    _esc,
    _legend,
    _phase_color_map,
    _segments,
    _stats,
    _svg_gantt,
)


def _load_one_amr_kpi(one_amr_root):
    """One_AMR 의 render_kpi 를 **파일 경로로** 로드(패키지명 충돌 회피)."""
    path = os.path.join(one_amr_root, "amr_navigation", "amr_navigation",
                        "render_kpi.py")
    if not os.path.exists(path):
        return None
    spec = importlib.util.spec_from_file_location("one_amr_render_kpi", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _one_amr_ns_dirs(one_amr_root, label):
    """One_AMR 회차 파일이 실제로 있는 네임스페이스 폴더들.

    1순위는 조건별 폴더 `result/<라벨>_Result/<ns>/` 다. 러너가 회차마다 여기에 쌓는다.
    `result/<ns>/` 는 **직전 실행의 작업 사본**이라 다음 실행이 .prev 로 밀어버린다 —
    조건을 지정해 비교하는 이 스크립트에서는 1순위가 비었을 때의 폴백으로만 쓴다.
    """
    result_dir = os.path.join(one_amr_root, "result")
    if not os.path.isdir(result_dir):
        return [], None
    labeled = experiment_labels.labeled_dir(result_dir, label)
    if os.path.isdir(labeled):
        dirs = [os.path.join(labeled, e) for e in sorted(os.listdir(labeled))
                if os.path.isdir(os.path.join(labeled, e))]
        dirs = [d for d in dirs if glob.glob(os.path.join(d, "trial_*.json"))]
        if dirs:
            return dirs, labeled
    dirs = [os.path.join(result_dir, e) for e in sorted(os.listdir(result_dir))
            if os.path.isdir(os.path.join(result_dir, e))]
    dirs = [d for d in dirs if glob.glob(os.path.join(d, "trial_*.json"))]
    return dirs, (result_dir if dirs else None)


def _one_amr_trials(one_amr_root, label, order_label=None):
    """[(ns, trial_no, data), ...] — 완료 회차만.

    order_label 을 주면 그 주문을 맡은 회차만 남긴다(조건별 폴더가 없어 폴백 경로를
    쓸 때 다른 조건의 회차가 섞여 들어오는 것을 막는 용도).
    """
    out = []
    ns_dirs, src = _one_amr_ns_dirs(one_amr_root, label)
    for ns_dir in ns_dirs:
        ns = os.path.basename(ns_dir)
        for path in sorted(glob.glob(os.path.join(ns_dir, "trial_*.json")),
                           key=experiment_labels.trial_no):
            data = _load(path)
            if not data or data.get("status") != "completed":
                continue
            if order_label and _pallet_line(data.get("target_pallet")) != order_label:
                continue
            out.append((ns, experiment_labels.trial_no(path), data))
    return out, src


def _pallet_line(name):
    """'PalletBin_E_02' -> 'E_02'. 빈 값이면 ''(일 안 한 로봇)."""
    name = name or ""
    return name[len("PalletBin_"):] if name.startswith("PalletBin_") else name


def _span(start, end):
    """end - start. 둘 중 하나라도 없거나 뒤집혀 있으면 None."""
    if isinstance(start, (int, float)) and isinstance(end, (int, float)) and end >= start:
        return end - start
    return None


def _solo_missions(solo):
    """회차번호 -> 미션 단위 makespan. One_AMR 은 두 ns 파일에 같은 값을 복사해 둔다.

    N=1 조건에서는 놀고 있는 ns 파일에도 미션 값이 그대로 들어가므로, 회차별로 묶어
    한 번만 집계해야 표본이 두 배로 뻥튀기되지 않는다.
    """
    per = {}
    for _, trial, data in solo:
        d = data.get("durations") or {}
        excl, incl = d.get("total_processing_time_sec"), d.get("total_time_sec")
        slot = per.setdefault(trial, {"excl": None, "incl": None})
        for key, val in (("excl", excl), ("incl", incl)):
            if isinstance(val, (int, float)):
                slot[key] = val if slot[key] is None else max(slot[key], val)
    return per


def _collab_orders(collab):
    """v4_2 회차들 -> [{line, dig, relocate, gate_wait, robots}, ...] (주문 단위).

    dig = AMR1 이 pre_dock 에서 수동 도킹을 시작한 시각 → AMR2 가 target 을 싣고
    pre_dock 으로 돌아온 시각. One_AMR 의 durations.digging_time_sec 과 같은 정의다.
    이 구간에는 두 대가 모두 묶인다(AMR1 은 stay_zone 대기 중에도 다른 일을 못 한다).
    """
    out = []
    for _, data in collab:
        for order in data.get("orders") or []:
            a1, a2 = order.get("amr1") or {}, order.get("amr2") or {}
            out.append({
                "line": _pallet_line(order.get("target_name")),
                "dig": _span(a1.get("digging_start"), a2.get("transport_back_complete")),
                "relocate": _span(a1.get("move_to_relocation_start"),
                                  a1.get("relocation_placed")),
                "gate_wait": _span(a2.get("wait_at_gate_start"),
                                   a2.get("resume_to_predock_start")),
                "robots": 2,
            })
    return out


def _solo_orders(solo):
    """One_AMR 회차들 -> 주문 단위 지표. 일 안 한 ns(target 빈 값)는 뺀다."""
    out = []
    for _, _, data in solo:
        line = _pallet_line(data.get("target_pallet"))
        if not line:
            continue
        d = data.get("durations") or {}
        out.append({
            "line": line,
            "dig": d.get("digging_time_sec"),
            "relocate": d.get("relocate_time_sec"),
            "gate_wait": None,   # 단일 로봇이라 상대를 기다리는 구간이 없다
            "robots": 1,
        })
    return out


def _by_line(orders, key):
    """[{line, ...}] -> {line: [값, ...]} (None 제외)."""
    per = {}
    for o in orders:
        v = o.get(key)
        if isinstance(v, (int, float)):
            per.setdefault(o["line"], []).append(v)
    return per


def _one_amr_segments(oa_kpi, data):
    """One_AMR events -> [(카테고리, 초), ...]. 원본 SEGMENTS 정의를 그대로 쓴다."""
    events = data.get("events") or {}
    segs = []
    for name, start_key, end_key in oa_kpi.SEGMENTS:
        a, b = events.get(start_key), events.get(end_key)
        if isinstance(a, (int, float)) and isinstance(b, (int, float)) and b > a:
            segs.append((name, b - a))
    return segs


def _welch(a, b):
    """Welch t-검정 (등분산 가정 없음). (t, df, 유의여부@0.05) 반환."""
    na, nb = len(a), len(b)
    if na < 2 or nb < 2:
        return None
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    va, vb = statistics.variance(a), statistics.variance(b)
    sa, sb = va / na, vb / nb
    if sa + sb <= 0:
        return None
    t = (ma - mb) / math.sqrt(sa + sb)
    df = (sa + sb) ** 2 / (sa ** 2 / (na - 1) + sb ** 2 / (nb - 1))
    # df>=10 이면 |t|>2.23 정도가 0.05 경계. 보수적으로 2.5 를 쓴다(정확한 t분포
    # CDF 없이 판정하므로, 경계 근처는 "유의"로 단정하지 않는다).
    return t, df, abs(t) > 2.5


def _table(headers, rows):
    head = "".join(f"<th>{_esc(h)}</th>" for h in headers)
    body = "".join(
        "<tr>" + "".join(
            f"<td{' class=\"rl\"' if i == 0 else ''}>{c}</td>"
            for i, c in enumerate(row)) + "</tr>"
        for row in rows)
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def _metric_table(c_orders, s_orders, key):
    """라인별로 협업/비협업 주문 단위 지표를 나란히. 같은 라인이 양쪽에 있으면 차이(%)도."""
    c_per, s_per = _by_line(c_orders, key), _by_line(s_orders, key)
    rows = []
    for line in sorted(set(c_per) | set(s_per)):
        row = [line]
        for per in (c_per, s_per):
            st = _stats(per.get(line, []))
            row.append(f"{st['mean']:.2f} ± {st['std']:.2f}" if st else "—")
            row.append(st["n"] if st else 0)
        cst, sst = _stats(c_per.get(line, [])), _stats(s_per.get(line, []))
        if cst and sst and sst["mean"]:
            d = (cst["mean"] - sst["mean"]) / sst["mean"] * 100.0
            row.append(f"<b>{d:+.1f}%</b>")
        else:
            row.append("—")
        rows.append(row)
    if not rows:
        return "<p class='note'>해당 지표를 뽑을 수 있는 회차가 없다.</p>"
    return _table(["라인", "협업 (s)", "N", "비협업 (s)", "N", "차이"], rows)


def _spread_table(named_orders, key):
    """시스템별로 라인 간 편차를 보여 지표의 레이아웃 비의존성을 뒷받침한다."""
    rows = []
    for name, orders in named_orders:
        per = _by_line(orders, key)
        means = {ln: statistics.fmean(v) for ln, v in per.items() if v}
        if not means:
            rows.append([name, "—", "—", "—", 0])
            continue
        lo, hi = min(means.values()), max(means.values())
        detail = ", ".join(f"{ln} {m:.2f}" for ln, m in sorted(means.items()))
        pct = (hi - lo) / lo * 100.0 if lo else float("nan")
        rows.append([name, detail, f"{hi - lo:.2f}", f"<b>{pct:.1f}%</b>", len(means)])
    return _table(["구성", "라인별 평균(s)", "최대-최소(s)", "상대 편차", "라인 수"], rows)


def build(label, one_amr_root, solo_label=None):
    # --- 협업 ---------------------------------------------------------------
    collab_dir = experiment_labels.labeled_dir(os.path.join(ROOT, "result"), label)
    collab = [(p, _load(p)) for p in experiment_labels.trial_files(collab_dir)]
    collab = [(p, d) for p, d in collab
              if d and d.get("status") in (None, "completed")]
    if not collab:
        return None, f"협업 결과가 없습니다: {collab_dir}"
    c_tot = [d["total_processing_time_sec"] for _, d in collab
             if isinstance(d.get("total_processing_time_sec"), (int, float))]
    c_tot_incl = [d["total_with_return_sec"] for _, d in collab
                  if isinstance(d.get("total_with_return_sec"), (int, float))]

    # --- 비협업 -------------------------------------------------------------
    oa_kpi = _load_one_amr_kpi(one_amr_root)
    if oa_kpi is None:
        return None, f"One_AMR render_kpi 를 찾을 수 없습니다: {one_amr_root}"
    # 주문셋이 다르면 Tier 1 은 성립하지 않지만 Tier 2/3 은 성립한다 — 그래서 비협업
    # 라벨을 따로 지정할 수 있다(예: 협업 E_K_B_H_02 vs 비협업 B_H_02 에서 B/H 만 매칭).
    solo_label = solo_label or label
    matched = solo_label == label
    # 단일주문 라벨('B_02')일 때만 주문으로 한 번 더 거른다 — 조건별 폴더가 없어
    # 폴백 경로(result/<ns>/)를 쓰는 경우 다른 조건의 회차가 섞이는 것을 막는다.
    order_label = solo_label if solo_label.count("_") == 1 else None
    solo, solo_src = _one_amr_trials(one_amr_root, solo_label, order_label)
    missions = _solo_missions(solo)
    s_tot = [m["excl"] for m in missions.values() if m["excl"] is not None]
    s_tot_incl = [m["incl"] for m in missions.values() if m["incl"] is not None]

    cs, ss = _stats(c_tot), _stats(s_tot)
    title = _esc(label) if matched else f"{_esc(label)} vs {_esc(solo_label)}"
    body = [f"<h1>{title} — 협업(v4_2) vs 비협업(One_AMR)</h1>"]
    if not matched:
        body.append(
            f"<p class='warn'>주문셋이 다르다 — 협업 <b>{_esc(label)}</b> vs 비협업 "
            f"<b>{_esc(solo_label)}</b>. 이동거리가 달라지므로 <b>Tier 1(makespan)은 "
            f"비교할 수 없다</b>. 아래 1·2절 값은 각각의 참고치일 뿐 차이를 읽으면 안 된다. "
            f"양쪽에 공통으로 나타나는 라인에 한해 <b>Tier 2(3절)·Tier 3(5절)만 유효</b>하다.</p>")

    c_orders, s_orders = _collab_orders(collab), _solo_orders(solo)
    worked_ns = sorted({ns for ns, _, d in solo if _pallet_line(d.get("target_pallet"))})
    solo_name = f"비협업 (One_AMR, {len(worked_ns) or 1} AMR)"

    if not s_tot:
        body.append(
            "<p class='warn'>비협업 회차를 찾지 못했다. One_AMR 쪽에 "
            f"<code>result/{_esc(label)}_Result/&lt;ns&gt;/trial_*.json</code> 이 "
            "있는지 확인할 것 — 같은 주문셋으로 돌린 결과가 없으면 이 라벨은 "
            "<b>매칭 비교가 성립하지 않는다.</b></p>")

    # --- 1. 요약 비교 -------------------------------------------------------
    body.append("<h2>1. Tier 1 — Makespan (복귀 제외, 시뮬레이션 시간)</h2>")
    rows = []
    for name, s, vals in (("협업 (v4_2, 2 AMR)", cs, c_tot),
                          (solo_name, ss, s_tot)):
        if not s:
            rows.append([name, "—", "—", "—", "—", 0])
            continue
        rows.append([name, f"<b>{s['mean']:.2f}</b>", f"{s['std']:.2f}",
                     f"[{s['mean']-s['ci']:.2f}, {s['mean']+s['ci']:.2f}]",
                     f"{min(vals):.1f} ~ {max(vals):.1f}", s["n"]])
    body.append(_table(["구성", "평균(s)", "표준편차(s)", "95% 신뢰구간",
                        "범위(s)", "N"], rows))

    if cs and ss and not matched:
        body.append("<p class='note'>주문셋이 달라 두 행의 차이는 계산하지 않는다.</p>")
    if cs and ss and matched:
        diff = ss["mean"] - cs["mean"]
        ratio = ss["mean"] / cs["mean"] if cs["mean"] else float("nan")
        w = _welch(c_tot, s_tot)
        verdict = ""
        if w:
            t, df, sig = w
            verdict = (f" · Welch t={t:.2f} (df≈{df:.1f}) — "
                       + ("<b>통계적으로 유의</b>" if sig else "유의하다고 보기 어려움"))
        body.append(
            f"<p class='kpi'>비협업 대비 협업이 <b>{diff:+.2f} s</b> "
            f"({'단축' if diff > 0 else '증가'}) · 배율 <b>{ratio:.2f}×</b>{verdict}</p>")
        if diff > 0:
            body.append(f"<p class='note'>협업이 {diff/ss['mean']*100:.1f}% 빠르다.</p>")

    # 복귀 포함 값도 함께 낸다. 둘 다 제시해야 "복귀를 빼서 유리하게 만든 것 아니냐"는
    # 반론이 성립하지 않는다. 주 지표는 어디까지나 위의 복귀 제외 값이다.
    ci, si = _stats(c_tot_incl), _stats(s_tot_incl)
    if ci or si:
        body.append("<p class='note'>참고 — 복귀 포함(보조 지표): "
                    + " · ".join(
                        f"{nm} {s['mean']:.2f} s (N={s['n']})"
                        for nm, s in (("협업", ci), (solo_name.split(" ")[0], si)) if s)
                    + "</p>")

    # --- 2. 회차별 원자료 ---------------------------------------------------
    body.append("<h2>2. 회차별 원자료</h2>")
    n = max(len(c_tot), len(s_tot))
    rows = []
    for i in range(n):
        rows.append([
            i + 1,
            f"{c_tot[i]:.2f}" if i < len(c_tot) else "—",
            f"{s_tot[i]:.2f}" if i < len(s_tot) else "—",
        ])
    body.append(_table(["회차", "협업(s)", "비협업(s)"], rows))
    if solo:
        ns_used = sorted({ns for ns, _, _ in solo})
        body.append(f"<p class='note'>비협업은 네임스페이스 {', '.join(ns_used)} 의 회차를 "
                    f"미션 단위로 묶어(같은 값이 ns 마다 복사돼 있으므로) 집계했다. "
                    f"출처: <code>{_esc(solo_src or '—')}</code></p>")

    # --- 3. Tier 2 — 주문당 digging ----------------------------------------
    body.append("<h2>3. Tier 2 — 주문당 digging time (레이아웃 비의존)</h2>")
    body.append("<p class='note'>pre_dock 도착 → target 을 싣고 pre_dock 복귀. 통로 진입 "
                "이동이 정의상 빠지므로 라인이 달라도 비교할 수 있다. "
                "<b>주문 단위로만 본다</b> — 여러 주문을 union(겹침 병합)/sum(합) 중 무엇으로 "
                "묶느냐에 따라 결론이 정반대로 뒤집히기 때문이다.</p>")
    body.append(_metric_table(c_orders, s_orders, "dig"))

    body.append("<h4>블로커 재배치 (relocate)</h4>")
    body.append(_metric_table(c_orders, s_orders, "relocate"))

    gate = [o["gate_wait"] for o in c_orders if isinstance(o.get("gate_wait"), (int, float))]
    if gate:
        gs = _stats(gate)
        body.append(f"<p class='note'>협업 전용 비용 — AMR2 gate 대기: "
                    f"{gs['mean']:.2f} ± {gs['std']:.2f} s (N={gs['n']}). "
                    f"비협업에는 구조적으로 존재하지 않는 구간이다.</p>")

    # --- 4. 라인 불변성 -----------------------------------------------------
    body.append("<h2>4. digging 의 라인 불변성 근거</h2>")
    body.append("<p class='note'>한 시스템 안에서 라인별 digging 을 나열한다. 편차가 작을수록 "
                "이 지표가 이동거리에 둔감하다는 뜻이고, 그래야 서로 다른 주문셋 간 비교의 "
                "근거가 된다.</p>")
    body.append(_spread_table([("협업 (v4_2)", c_orders), (solo_name, s_orders)], "dig"))

    # --- 5. Tier 3 — 로봇시간 ----------------------------------------------
    body.append("<h2>5. Tier 3 — 주문당 로봇시간 (자원 비용)</h2>")
    rows = []
    for name, orders in (("협업 (v4_2)", c_orders), (solo_name, s_orders)):
        vals = [o["dig"] for o in orders if isinstance(o.get("dig"), (int, float))]
        if not vals:
            rows.append([name, "—", "—", "—", 0])
            continue
        robots = max(o["robots"] for o in orders)
        wall = statistics.fmean(vals)
        rows.append([name, f"{wall:.2f}", robots, f"<b>{wall * robots:.2f}</b>", len(vals)])
    body.append(_table(["구성", "벽시계(s)", "참여 로봇", "로봇시간(robot·s)", "N"], rows))
    body.append("<p class='note'>협업의 digging 구간에는 두 대가 모두 묶인다 — AMR1 은 "
                "stay_zone 에서 대기하는 동안에도 다른 주문을 처리할 수 없다. 지연시간 이득을 "
                "로봇시간으로 얼마에 샀는지를 먼저 밝혀야, 논의가 '그 거래가 언제 이득이냐'로 "
                "넘어가고 그 답은 Tier 1 이 담당한다.</p>")

    # --- 6. 카테고리 비교 ---------------------------------------------------
    body.append("<h2>6. 6분류 카테고리 (평균, s)</h2>")
    c_cat = {}
    for _, d in collab:
        for order in d.get("orders") or []:
            for amr in ("amr1", "amr2"):
                for cat, v in _category_totals(_segments(order, amr)).items():
                    c_cat.setdefault(f"협업 · {'support' if amr == 'amr1' else 'main'}",
                                     {}).setdefault(cat, []).append(v)
    s_cat = {}
    for _, _, d in solo:
        for cat, v in _one_amr_segments(oa_kpi, d):
            s_cat.setdefault("비협업 · 단일 AMR", {}).setdefault(cat, []).append(v)
    all_cat = {**c_cat, **s_cat}
    cats = [c for c in CATEGORY_ORDER if any(c in v for v in all_cat.values())]
    rows = []
    for row_name, per in all_cat.items():
        row = [row_name]
        for cat in cats:
            vals = per.get(cat)
            row.append(f"{statistics.fmean(vals):.1f}" if vals else "—")
        row.append(f"<b>{sum(statistics.fmean(v) for v in per.values()):.1f}</b>")
        rows.append(row)
    body.append(_table(["구성"] + cats + ["합계"], rows))
    body.append("<p class='note'>One_AMR 은 단일 로봇이라 '대기'(상대를 기다리는 구간)가 "
                "구조적으로 존재하지 않는다. 협업의 '대기'는 그 대가로 지불한 시간이고, "
                "그보다 큰 병렬화 이득이 있어야 협업이 유리하다.</p>")

    # --- 7. 간트 비교 -------------------------------------------------------
    body.append("<h2>7. 평균 간트차트 (각 행 0 기준)</h2>")
    colors = _phase_color_map(cats)
    rows_g = []
    for row_name, per in all_cat.items():
        segs = [(c, statistics.fmean(per[c])) for c in cats if c in per]
        rows_g.append((row_name, 0.0, segs))
    body.append(_svg_gantt(rows_g, colors))
    body.append(_legend(colors))

    def _per_line(orders, key):
        return {ln: {"n": len(v), "mean": statistics.fmean(v),
                     "std": statistics.stdev(v) if len(v) > 1 else 0.0}
                for ln, v in _by_line(orders, key).items()}

    data = {
        "label": label,
        "solo_label": solo_label,
        "order_set_matched": matched,
        "kpi_basis": "makespan_excl_return",
        "solo_source": solo_src,
        "collab": {"n": len(c_tot), "mean": cs["mean"] if cs else None,
                   "std": cs["std"] if cs else None, "values": c_tot,
                   "with_return_mean": ci["mean"] if ci else None,
                   "digging_by_line": _per_line(c_orders, "dig"),
                   "relocate_by_line": _per_line(c_orders, "relocate"),
                   "robots_per_dig": 2},
        "solo": {"n": len(s_tot), "mean": ss["mean"] if ss else None,
                 "std": ss["std"] if ss else None, "values": s_tot,
                 "with_return_mean": si["mean"] if si else None,
                 "digging_by_line": _per_line(s_orders, "dig"),
                 "relocate_by_line": _per_line(s_orders, "relocate"),
                 "robots_per_dig": 1},
    }
    if cs and ss and matched:
        data["diff_sec"] = ss["mean"] - cs["mean"]
        data["ratio"] = ss["mean"] / cs["mean"] if cs["mean"] else None
    return _html(title, "".join(body)), data


_CSS = """
body{font-family:sans-serif;margin:24px;color:#222;background:#fafafa;max-width:1140px}
h1{font-size:22px} h2{font-size:17px;margin-top:28px;border-bottom:2px solid #ddd;padding-bottom:4px}
table{border-collapse:collapse;margin:8px 0 18px;font-size:13px;background:#fff}
th,td{border:1px solid #ddd;padding:5px 9px;text-align:right}
th{background:#f0f0f0} td.rl{text-align:left;font-weight:600}
.legend{margin:8px 0 14px;font-size:12px}
.legend span{margin-right:14px;white-space:nowrap;display:inline-block}
.legend i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:4px;vertical-align:-1px}
.kpi{font-size:13px;background:#eef;padding:9px 13px;border-radius:6px;display:inline-block;margin:4px 0}
.note{color:#777;font-size:12px;margin:6px 0 12px}
.warn{font-size:13px;background:#fff3cd;border-left:4px solid #e0a800;padding:9px 13px;margin:10px 0}
h4{font-size:14px;margin:16px 0 4px;color:#444}
code{background:#eee;padding:1px 4px;border-radius:3px;font-size:12px}
"""


def _html(label, body):
    return (f"<!doctype html><html lang='ko'><head><meta charset='utf-8'>"
            f"<meta name='viewport' content='width=device-width,initial-scale=1'>"
            f"<title>{_esc(label)} 협업 vs 비협업</title><style>{_CSS}</style></head>"
            f"<body>{body}<p class='note'>주 지표(Tier 1)는 두 시스템 모두 "
            f"'첫 이동 → 마지막 주문 작업 완료' 구간이고 복귀는 제외한다. 협업은 2 AMR 이 "
            f"한 주문을 나눠 순차 처리하고, 비협업은 각 AMR 이 서로 다른 주문을 "
            f"블로커 추출·타겟 회수·배달·블로커 재배치까지 혼자 끝까지 처리한다(주문 수가 "
            f"로봇 수보다 적으면 남는 로봇은 놀고, 그 회차는 미션 단위로 한 번만 집계된다). "
            f"<b>서로 다른 주문셋끼리 Tier 1 을 비교하면 안 된다</b> — 이동거리가 달라진다. "
            f"주문셋이 다를 때 쓰라고 있는 것이 Tier 2 다.</p></body></html>")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("label", help="협업(v4_2) 쪽 조건 라벨 (예: B_02)")
    parser.add_argument("--solo-label", help=(
        "비협업(One_AMR) 쪽 라벨이 다를 때 지정 (예: --solo-label B_H_02). "
        "주문셋이 다르므로 Tier 1 은 비교하지 않고 Tier 2/3 만 유효하다."))
    parser.add_argument("--one-amr-root", default=ONE_AMR_ROOT)
    parser.add_argument("--out", help="출력 폴더 (기본 result/compare_<라벨>)")
    args = parser.parse_args(argv)

    html, data = build(args.label, os.path.expanduser(args.one_amr_root),
                       solo_label=args.solo_label)
    if html is None:
        print(f"[compare] {data}")
        return 1
    out = os.path.expanduser(args.out) if args.out \
        else os.path.join(ROOT, "result", f"compare_{args.label}")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "index.html"), "w", encoding="utf-8") as h:
        h.write(html)
    with open(os.path.join(out, "comparison.json"), "w", encoding="utf-8") as h:
        json.dump(data, h, indent=2, ensure_ascii=False)
    print(f"[compare] 생성: {os.path.join(out, 'index.html')}")
    if data.get("ratio"):
        print(f"[compare] Tier1 makespan(복귀 제외): "
              f"협업 {data['collab']['mean']:.2f}s (N={data['collab']['n']}) "
              f"vs 비협업 {data['solo']['mean']:.2f}s (N={data['solo']['n']}) "
              f"-> {data['ratio']:.2f}×")
    elif not data["solo"]["n"]:
        print(f"[compare] !! 비협업 회차 0개 — One_AMR 에 "
              f"result/{data['solo_label']}_Result/<ns>/trial_*.json 이 있는지 확인할 것. "
              f"매칭 비교가 성립하지 않는다.")
    elif not data["order_set_matched"]:
        print(f"[compare] 주문셋 불일치(협업 {data['label']} / 비협업 "
              f"{data['solo_label']}) — Tier1 은 생략, Tier2 만 유효.")
    for line in sorted(set(data["collab"]["digging_by_line"])
                       | set(data["solo"]["digging_by_line"])):
        c = data["collab"]["digging_by_line"].get(line)
        s = data["solo"]["digging_by_line"].get(line)
        fmt = lambda v: f"{v['mean']:.2f}±{v['std']:.2f}(N={v['n']})" if v else "—"  # noqa: E731
        tail = ""
        if c and s and s["mean"]:
            tail = f"  -> {(c['mean'] - s['mean']) / s['mean'] * 100:+.1f}%"
        print(f"[compare] Tier2 digging {line}: 협업 {fmt(c)}  비협업 {fmt(s)}{tail}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
