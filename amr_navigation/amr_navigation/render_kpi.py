"""KPI + 간트차트 리포트 생성 (version4_2 협업 2대).

result/latest_result.json (단일 실행) 또는 result/trial_<i>.json (반복 실험)을 읽어,
**주문별(B_02, H_02 …)로 main / support** 두 역할의 phase 별 간트차트 + KPI 표를 하나의
자기완결 HTML(result/kpi_report.html)로 만든다.

역할 매핑: 각 order 의 amr1 = **support (블로커 처리)**, amr2 = **main (타겟 회수·운반)**.
order 마다 amr1/amr2 의 phase 별 소요시간(amr1_phase_durations_sec / amr2_phase_durations_sec)
과 phase 이벤트의 절대 시각(order["amr1"] / order["amr2"])이 들어 있어, 소요시간은 표/막대
길이로, 절대 시각은 간트의 가로 위치(미션 t0 기준)로 쓴다.

단일 실행: 주문별로 support/main 두 행을 **절대 시간축** 간트에 함께 그려 두 역할의 상호작용
(예: support 가 먼저 dig 하는 동안 main 은 gate 대기)이 보이게 한다.
반복 실험(N≥2): 주문×역할별로 phase durations 를 모아 평균/표준편차/95%CI 통계 + 평균 간트.

표준 라이브러리만 사용. experiment_runner 가 실험 종료 시 자동 호출하며 수동 실행도 가능:
    python3 -m amr_navigation.render_kpi [result_dir]
"""

import glob
import json
import math
import os
import sys

_PALETTE = ["#4e79a7", "#f28e2b", "#59a14f", "#e15759", "#b07aa1",
            "#76b7b2", "#edc948", "#ff9da7", "#9c755f", "#bab0ac",
            "#86bcb6", "#d37295", "#a0cbe8", "#ffbe7d", "#8cd17d"]

# 사용자 지정 6분류. 색과 순서를 **두 프로젝트에서 동일하게** 고정해, v4_2 와 One_AMR
# 간트를 나란히 놓고 색만으로 비교할 수 있게 한다.
CATEGORY_ORDER = [
    "이동", "대기", "재배치", "재배치 중 대기", "PackingStation 이동", "복귀",
]
CATEGORY_COLORS = {
    "이동": "#4e79a7",                 # 파랑  — Nav2 로 pre_dock 까지
    "대기": "#bab0ac",                 # 회색  — Nav2 주행 중 대기
    "재배치": "#f28e2b",               # 주황  — 도킹 중 이동 전부
    "재배치 중 대기": "#ffbe7d",        # 연주황 — 재배치 도중 정지
    "PackingStation 이동": "#59a14f",  # 초록  — pre_dock → PackingStation
    "복귀": "#b07aa1",                 # 보라  — 초기위치로
}

# 역할 라벨: amr1 = support(블로커), amr2 = main(타겟).
_ROLES = (("amr1", "support (블로커)"), ("amr2", "main (타겟)"))

_T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447,
        7: 2.365, 8: 2.306, 9: 2.262, 10: 2.228, 12: 2.179, 15: 2.131,
        20: 2.086, 25: 2.060, 30: 2.042}


def _t95(df):
    if df <= 0:
        return 0.0
    if df in _T95:
        return _T95[df]
    if df >= 30:
        return 1.96
    keys = [k for k in _T95 if k <= df]
    return _T95[max(keys)] if keys else 12.706


def _stats(values):
    vals = [v for v in values if v is not None]
    n = len(vals)
    if n == 0:
        return None
    mean = sum(vals) / n
    if n == 1:
        return {"n": 1, "mean": mean, "std": 0.0, "ci": 0.0}
    var = sum((v - mean) ** 2 for v in vals) / (n - 1)
    std = math.sqrt(var)
    return {"n": n, "mean": mean, "std": std, "ci": _t95(n - 1) * std / math.sqrt(n)}


def _safe_load(path):
    try:
        with open(path, "r", encoding="utf-8") as h:
            return json.load(h)
    except (OSError, ValueError):
        return None


def _trial_sort_key(path):
    """trial_2 < trial_10 이 되도록 숫자 기준 정렬.

    사전식으로 두면 30회 실험에서 trial_1, trial_10, trial_11 … trial_2 순으로 읽혀
    회차 순서가 뒤섞인다(평균/표준편차 값 자체는 무관하지만 표시 순서가 틀린다).
    """
    base = os.path.basename(path)
    digits = "".join(ch for ch in base if ch.isdigit())
    return (int(digits) if digits else 0, base)


def _load_results(result_dir):
    """(latest_data|None, [trial_data,...]) 반환 — v4_2 는 단일 result 파일."""
    latest = _safe_load(os.path.join(result_dir, "latest_result.json"))
    trials = []
    for tp in sorted(glob.glob(os.path.join(result_dir, "trial_*.json")),
                     key=_trial_sort_key):
        d = _safe_load(tp)
        if d is not None:
            # 회차 번호를 파일명에서 실어 보낸다. 회차별 표에서 "몇 번째 회차인지"를
            # 보여주려면 필요하고, 실패 회차로 결번이 생겨도(trial_3 없음) 남은 파일의
            # 번호가 그대로 유지된다 — 리스트 인덱스로 세면 번호가 밀린다.
            d["_trial_no"] = _trial_sort_key(tp)[0]
            trials.append(d)
    return latest, trials


def _order_label(order):
    """'PalletBin_B_02' -> 'B_02' (없으면 order index/기타)."""
    name = order.get("target_name") or ""
    if name.startswith("PalletBin_"):
        return name[len("PalletBin_"):]
    return name or "order"


def _order_role_iter(trial):
    """(order_label, role_amr, role_label, order_dict) 를 순서대로 yield."""
    for order in (trial.get("orders") or []):
        olabel = _order_label(order)
        for amr, rlabel in _ROLES:
            yield olabel, amr, rlabel, order


def _segments(order, amr):
    """[(분류, duration_or_0), ...] — None 은 0 으로 (막대 폭 0).

    새 형식은 **순서 있는 리스트**([[분류, 초], ...])다. 같은 분류가 한 역할 안에서 여러
    번 나오기 때문에 dict 이면 뒤엣것이 앞엣것을 덮어써 막대가 사라진다.
    예전 dict 형식 파일도 계속 읽을 수 있게 둘 다 지원한다.
    """
    durs = order.get(f"{amr}_phase_durations_sec")
    if isinstance(durs, dict):
        items = list(durs.items())
    elif isinstance(durs, list):
        items = [(row[0], row[1]) for row in durs
                 if isinstance(row, (list, tuple)) and len(row) >= 2]
    else:
        items = []
    return [(p, float(d) if isinstance(d, (int, float)) else 0.0) for p, d in items]


def _category_totals(segs):
    """[(분류, dur), ...] -> {분류: 합계} (CATEGORY_ORDER 순서 유지)."""
    totals = {}
    for cat, dur in segs:
        totals[cat] = totals.get(cat, 0.0) + dur
    return {c: totals[c] for c in CATEGORY_ORDER if c in totals} | {
        c: v for c, v in totals.items() if c not in CATEGORY_ORDER
    }


def _anchor(order, amr):
    """해당 order·역할의 첫 phase 이벤트 절대 시각(없으면 None)."""
    events = order.get(amr) or {}
    tvals = [v for v in events.values() if isinstance(v, (int, float))]
    return min(tvals) if tvals else None


def _anchor_offset(trial, order, amr):
    """미션 시작 기준 이 역할의 첫 이벤트 시각(초). 없으면 None.

    회차마다 sim time 의 절대 원점이 다르므로(1회차는 t=56, 10회차는 t=2500) 원시 시각은
    회차 간 정렬이 안 된다. mission_start_time 을 빼서 **미션 시작=0** 으로 옮기면
    회차끼리 겹쳐 놓을 수 있고, 그래야 반복 실험의 평균 간트를 절대 시간축으로 그린다.
    """
    events = order.get(amr) or {}
    tvals = [v for v in events.values() if isinstance(v, (int, float))]
    if not tvals:
        return None
    start = trial.get("mission_start_time")
    return min(tvals) - start if isinstance(start, (int, float)) else min(tvals)


def _end(order, amr):
    events = order.get(amr) or {}
    tvals = [v for v in events.values() if isinstance(v, (int, float))]
    return max(tvals) if tvals else None


def _esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def _fmt(v):
    return f"{v:.2f}s" if isinstance(v, (int, float)) else "—"


def _svg_gantt(rows, phase_colors, markers=None):
    """rows = [(label, start_offset_sec, [(phase, dur), ...]), ...].

    start_offset 로 각 행을 공통 가로축(초)에 절대 배치한다. 상대(0 기준) 간트는
    start_offset 을 0 으로 넘기면 된다. phase_colors 는 phase→color(전역 일관).

    markers = [(라벨, 초), ...] — 세로 점선 + 라벨. 주 지표가 끝나는 시각(복귀 제외)처럼
    "축의 어디까지가 KPI 인지"를 표시하는 용도.
    """
    rows = [r for r in rows if r is not None]
    if not rows:
        return "<p>표시할 phase 데이터가 없습니다.</p>"
    left, row_h, top, width, bottom_axis = 230, 40, 30, 1080, 34
    markers = [(lbl, t) for lbl, t in (markers or [])
               if isinstance(t, (int, float)) and t > 0]
    if markers:
        top += 16          # 마커 라벨을 얹을 자리
    t_max = max([start + sum(d for _, d in segs) for _, start, segs in rows]
                + [t for _, t in markers], default=1.0) or 1.0
    plot_w = width - left - 30
    height = top + row_h * len(rows) + bottom_axis

    def x(t):
        return left + plot_w * (t / t_max)

    parts = [f'<svg viewBox="0 0 {width} {height}" width="100%" '
             f'style="max-width:{width}px" font-family="sans-serif" font-size="12">']
    ticks = 10
    for i in range(ticks + 1):
        t = t_max * i / ticks
        xp = x(t)
        parts.append(f'<line x1="{xp:.1f}" y1="{top}" x2="{xp:.1f}" '
                     f'y2="{top + row_h*len(rows)}" stroke="#e8e8e8"/>')
        parts.append(f'<text x="{xp:.1f}" y="{top + row_h*len(rows) + 16}" '
                     f'text-anchor="middle" fill="#666">{t:.0f}s</text>')
    for r, (label, start, segs) in enumerate(rows):
        y = top + r * row_h + 5
        parts.append(f'<text x="8" y="{y + 20}" font-weight="600">{_esc(label)}</text>')
        cum = float(start or 0.0)
        for phase, dur in segs:
            color = phase_colors.get(phase, "#bbb")
            xp, wp = x(cum), max(0.0, plot_w * (dur / t_max))
            if wp >= 1.0:
                parts.append(
                    f'<rect x="{xp:.1f}" y="{y}" width="{wp:.1f}" height="{row_h-12}" '
                    f'rx="3" fill="{color}" opacity="0.9"><title>{_esc(phase)}: '
                    f'{dur:.1f}s</title></rect>')
                if wp > 26:
                    parts.append(
                        f'<text x="{xp + wp/2:.1f}" y="{y + (row_h-12)/2 + 4:.1f}" '
                        f'text-anchor="middle" fill="#fff">{dur:.0f}</text>')
            cum += dur
    for lbl, t in markers:
        xp = x(t)
        parts.append(f'<line x1="{xp:.1f}" y1="{top - 14}" x2="{xp:.1f}" '
                     f'y2="{top + row_h*len(rows)}" stroke="#c0392b" '
                     f'stroke-width="1.5" stroke-dasharray="5 3"/>')
        parts.append(f'<text x="{xp - 4:.1f}" y="{top - 18}" text-anchor="end" '
                     f'fill="#c0392b" font-weight="600">{_esc(lbl)} {t:.1f}s</text>')
    parts.append("</svg>")
    return "".join(parts)


def _legend(phase_colors):
    leg = ['<div class="legend">']
    for ph, color in phase_colors.items():
        leg.append(f'<span><i style="background:{color}"></i>{_esc(ph)}</span>')
    leg.append("</div>")
    return "".join(leg)


def _phase_color_map(phase_labels):
    """6분류는 고정색, 그 밖의 라벨(옛 결과 파일)만 팔레트에서 자동 배정."""
    colors = {}
    for ph in CATEGORY_ORDER:
        if ph in phase_labels:
            colors[ph] = CATEGORY_COLORS[ph]
    extra = 0
    for ph in phase_labels:
        if ph not in colors:
            colors[ph] = _PALETTE[extra % len(_PALETTE)]
            extra += 1
    return colors


def _kpi_basis_note(d):
    """주 지표가 어떤 구간을 재는지 + 보조지표를 한 줄로 덧붙인다.

    kpi_basis 키가 없는 결과 파일은 **복귀를 포함한** 예전 정의라, 새 값과 섞어서
    평균 내면 안 된다(실측: 같은 실행에서 183.8s vs 211.5s). 그래서 명시적으로 경고한다.
    """
    if d.get("kpi_basis") != "work_completion_excl_return":
        return ("<p class='note'>⚠ 이 결과는 <b>예전 기준(복귀 포함)</b>으로 측정됐습니다. "
                "새 기준(복귀 제외) 결과와 섞어서 비교하지 마세요.</p>")
    parts = []
    mean_order = d.get("mean_order_processing_time_sec")
    if isinstance(mean_order, (int, float)):
        parts.append(f"주문당 평균 <b>{_fmt(mean_order)}</b>")
    with_ret = d.get("total_with_return_sec")
    if isinstance(with_ret, (int, float)):
        ret = d.get("return_time_sec")
        extra = f" (그중 복귀 {_fmt(ret)})" if isinstance(ret, (int, float)) else ""
        parts.append(f"보조지표 — 복귀 포함 <b>{_fmt(with_ret)}</b>{extra}")
    note = ("주 지표 = 미션 시작 → 모든 주문의 배달·재배치 완료(makespan). "
            "One_AMR 은 재배치가 배달보다 먼저라 '마지막 배달'이 곧 전체 완료이므로 "
            "이 기준이 두 버전에서 같은 작업 집합을 가리킨다.")
    return "<p class='note'>" + " · ".join(parts + [note]) + "</p>"


def _build_single(d):
    """단일 실행: 주문별 support/main 절대 시간축 간트 + KPI 표."""
    body = []
    tp = d.get("total_processing_time_sec")
    body.append("<h2>단일 실행 KPI — 주문별 main / support</h2>")
    body.append(f"<p class='kpi'>처리시간(주 지표, <b>복귀 제외</b>): "
                f"<b>{_fmt(tp)}</b></p>")
    body.append(_kpi_basis_note(d))

    # 전역 phase 색상(간트/범례 일관): 등장 순서 유지.
    phase_order = []
    for _, amr, _, order in _order_role_iter(d):
        for p, _dur in _segments(order, amr):
            if p not in phase_order:
                phase_order.append(p)
    phase_colors = _phase_color_map(phase_order)

    # 미션 t0: mission_start_time 우선, 없으면 모든 anchor 의 최소.
    anchors = [a for _, amr, _, o in _order_role_iter(d)
               for a in (_anchor(o, amr),) if a is not None]
    t0 = d.get("mission_start_time")
    if not isinstance(t0, (int, float)):
        t0 = min(anchors) if anchors else 0.0

    # 전체 주문 통합 간트(절대 시간축): 주문마다 support, main 두 행.
    combined = []
    for olabel, amr, rlabel, order in _order_role_iter(d):
        anc = _anchor(order, amr)
        start = (anc - t0) if isinstance(anc, (int, float)) else 0.0
        combined.append((f"{olabel} · {rlabel}", max(0.0, start), _segments(order, amr)))
    body.append("<h3>전체 주문 간트차트 (미션 시작 기준 절대 시간축)</h3>")
    body.append(_svg_gantt(combined, phase_colors))
    body.append(_legend(phase_colors))

    # 주문별 상세: makespan + support/main phase 표.
    for order in (d.get("orders") or []):
        olabel = _order_label(order)
        starts = [a for amr in ("amr1", "amr2")
                  for a in (_anchor(order, amr),) if a is not None]
        ends = [e for amr in ("amr1", "amr2")
                for e in (_end(order, amr),) if e is not None]
        makespan = (max(ends) - min(starts)) if starts and ends else None
        body.append(f"<h3>주문 {olabel} — makespan {_fmt(makespan)}</h3>")
        for amr, rlabel in _ROLES:
            segs = _segments(order, amr)
            total = sum(dv for _, dv in segs)
            totals = _category_totals(segs)
            cells = "".join(
                f"<tr><td class='rl'>{_esc(p)}</td><td>{_fmt(dv if dv else None)}</td>"
                f"<td>{(dv/total*100 if total else 0):.1f}%</td></tr>"
                for p, dv in totals.items())
            body.append(
                f"<h4>{_esc(olabel)} · {_esc(rlabel)} — 합계 {total:.2f}s</h4>"
                "<table><thead><tr><th>분류</th><th>시간(s)</th><th>비중</th></tr></thead>"
                f"<tbody>{cells}</tbody></table>")
    return "".join(body)


def _trial_table(trials):
    """회차별 KPI 표(1~N 원자료).

    평균/신뢰구간만으로는 회차 하나가 튄 건지 전체가 고르게 느린 건지 구분이 안 된다.
    반복 실험의 원자료를 그대로 실어 두면 이상 회차를 눈으로 골라낼 수 있다.
    """
    rows = []
    for t in trials:
        no = t.get("_trial_no")
        basis = t.get("kpi_basis")
        warn = "" if basis == "work_completion_excl_return" else " ⚠"
        rows.append(
            f"<tr><td class='rl'>{no if no else '-'}{warn}</td>"
            f"<td>{_fmt(t.get('total_processing_time_sec'))}</td>"
            f"<td>{_fmt(t.get('mean_order_processing_time_sec'))}</td>"
            f"<td>{_fmt(t.get('total_with_return_sec'))}</td>"
            f"<td>{_fmt(t.get('return_time_sec'))}</td></tr>")
    return ("<h3>회차별 KPI (원자료)</h3>"
            "<table><thead><tr><th>회차</th><th>처리시간(복귀 제외, s)</th>"
            "<th>주문당 평균(s)</th><th>복귀 포함(s)</th><th>복귀(s)</th></tr></thead>"
            f"<tbody>{''.join(rows)}</tbody></table>")


def _build_repeat(trials):
    """반복 실험: 주문×역할별 phase durations 통계 + 평균 간트."""
    body = [f"<h2>반복 실험 요약 (N={len(trials)}회) — 주문별 main / support</h2>"]

    # (order_label, amr) -> phase -> [durations]  (등장 순서 유지)
    agg = {}
    anchors = {}         # (order, role) -> [미션 시작 기준 시작 오프셋, ...]
    order_role_seq = []  # 표시 순서
    phase_order = []
    for tr in trials:
        for olabel, amr, rlabel, order in _order_role_iter(tr):
            key = (olabel, amr, rlabel)
            if key not in agg:
                agg[key] = {}
                order_role_seq.append(key)
            # **회차당 1개 값**을 넣어야 한다. 같은 분류가 한 역할에 여러 번 나오므로
            # 구간별로 append 하면 N 이 회차 수의 몇 배로 부풀고, 평균이 '구간 평균'이
            # 되어 회차 총합과 달라진다. 먼저 분류별로 합친 뒤 넣는다.
            for p, dv in _category_totals(_segments(order, amr)).items():
                if p not in phase_order:
                    phase_order.append(p)
                agg[key].setdefault(p, []).append(dv)
            # 회차마다 sim time 원점이 달라 원시 시각은 못 겹치지만, mission_start 를 뺀
            # 오프셋은 겹칠 수 있다. 이걸 평균 내 각 행의 가로 시작 위치로 쓴다 —
            # 그래야 2번째 주문이 1번째 주문이 끝난 만큼 오른쪽으로 밀려서 보인다.
            off = _anchor_offset(tr, order, amr)
            if off is not None:
                anchors.setdefault(key, []).append(off)
    phase_colors = _phase_color_map(phase_order)

    # 평균 간트 — 미션 시작(0) 기준 절대 시간축. 축 오른쪽 끝은 복귀까지 포함한 시각이고,
    # 주 지표(복귀 제외)가 끝나는 지점은 세로 점선으로 따로 표시한다.
    mean_rows = []
    for key in order_role_seq:
        olabel, amr, rlabel = key
        segs = [(p, (_stats(v) or {"mean": 0.0})["mean"]) for p, v in agg[key].items()]
        # main 의 delay 타이머가 mission_start 보다 1초 미만 앞설 수 있어 오프셋이 음수로
        # 나오는 회차가 있다. 그대로 두면 막대가 축 왼쪽 밖으로 나가므로 0 으로 붙인다
        # (_build_single 과 같은 처리).
        start = max(0.0, (_stats(anchors.get(key, [])) or {"mean": 0.0})["mean"])
        mean_rows.append((f"{olabel} · {rlabel}", start, segs))
    tp_mean = _stats([t.get("total_processing_time_sec") for t in trials])
    markers = [("주 지표 종료(복귀 제외)", tp_mean["mean"])] if tp_mean else []
    body.append("<h3>주문·역할별 평균 간트차트 (미션 시작 기준 절대 시간축)</h3>")
    body.append("<p class='note'>가로축은 미션 시작을 0 으로 둔 시뮬레이션 시간(초)이고, "
                "오른쪽 끝은 복귀까지 마친 시각이다. 각 행의 시작 위치는 그 역할이 해당 "
                "주문에서 처음 움직인 시각의 <b>회차 평균</b>이라, 뒤 주문은 앞 주문이 걸린 "
                "만큼 밀려서 그려진다. 두 역할의 막대가 겹치는 구간이 협업으로 병렬화된 "
                "시간이다. 회차마다 시각이 조금씩 달라 평균 타임라인에서는 막대 사이에 "
                "작은 틈이 생길 수 있다.</p>")
    body.append(_svg_gantt(mean_rows, phase_colors, markers=markers))
    body.append(_legend(phase_colors))

    tp = _stats([t.get("total_processing_time_sec") for t in trials])
    if tp:
        body.append(f"<p class='kpi'>처리시간(주 지표, <b>복귀 제외</b>) 평균 "
                    f"<b>{tp['mean']:.2f}s</b> "
                    f"(95%CI [{tp['mean']-tp['ci']:.2f}, {tp['mean']+tp['ci']:.2f}], "
                    f"std {tp['std']:.2f}, N={tp['n']})</p>")
    mo = _stats([t.get("mean_order_processing_time_sec") for t in trials])
    wr = _stats([t.get("total_with_return_sec") for t in trials])
    aux = []
    if mo:
        aux.append(f"주문당 평균 <b>{mo['mean']:.2f}s</b>")
    if wr:
        aux.append(f"보조지표 — 복귀 포함 <b>{wr['mean']:.2f}s</b> (std {wr['std']:.2f})")
    if aux:
        body.append("<p class='note'>" + " · ".join(aux) + "</p>")
    # 예전 기준(복귀 포함)으로 측정된 회차가 섞여 있으면 평균이 오염된다.
    stale = sum(1 for t in trials if t.get("kpi_basis") != "work_completion_excl_return")
    if stale:
        body.append(f"<p class='note'>⚠ {stale}/{len(trials)} 회차가 <b>예전 기준"
                    "(복귀 포함)</b>으로 측정됐습니다. 위 평균이 오염돼 있으니 "
                    "해당 회차를 다시 측정하거나 제외하세요.</p>")
    body.append(_trial_table(trials))

    for (olabel, amr, rlabel) in order_role_seq:
        rows_html, total = [], 0.0
        for phase, vals in agg[(olabel, amr, rlabel)].items():
            st = _stats(vals)
            if st is None:
                continue
            total += st["mean"]
            rows_html.append(
                f"<tr><td class='rl'>{_esc(phase)}</td><td>{st['mean']:.2f}</td>"
                f"<td>{st['std']:.2f}</td>"
                f"<td>[{st['mean']-st['ci']:.2f}, {st['mean']+st['ci']:.2f}]</td>"
                f"<td>{st['n']}</td></tr>")
        body.append(
            f"<h3>{_esc(olabel)} · {_esc(rlabel)} — phase 통계 (평균 합계 {total:.2f}s)</h3>"
            "<table><thead><tr><th>phase</th><th>평균(s)</th><th>표준편차(s)</th>"
            "<th>95% 신뢰구간</th><th>N</th></tr></thead>"
            f"<tbody>{''.join(rows_html)}</tbody></table>")
    return "".join(body)


def _build_html(result_dir):
    latest, trials = _load_results(result_dir)
    if latest is None and not trials:
        return None, "결과 파일이 없습니다 (result/latest_result.json 또는 trial_*.json)."

    if len(trials) >= 2:
        body = _build_repeat(trials)
    else:
        body = _build_single(latest or trials[0])

    css = """
    body{font-family:sans-serif;margin:24px;color:#222;background:#fafafa}
    h1{font-size:20px} h2{font-size:17px;margin-top:26px} h3{font-size:14px;color:#444}
    h4{font-size:13px;color:#555;margin:10px 0 2px}
    table{border-collapse:collapse;margin:6px 0 16px;font-size:13px;background:#fff}
    th,td{border:1px solid #ddd;padding:5px 9px;text-align:right}
    th{background:#f0f0f0} td.rl{text-align:left;font-weight:600}
    .legend{margin:8px 0 14px;font-size:12px}
    .legend span{margin-right:14px;white-space:nowrap;display:inline-block}
    .legend i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:4px;vertical-align:-1px}
    .kpi{font-size:13px;background:#eef;padding:8px 12px;border-radius:6px;display:inline-block;margin:4px 0}
    .note{color:#777;font-size:12px;margin-top:18px}
    """
    html = (f"<!doctype html><html lang='ko'><head><meta charset='utf-8'>"
            f"<title>version4_2 KPI 리포트 (주문별 main/support)</title>"
            f"<style>{css}</style></head><body>"
            f"<h1>version4_2 협업 2대 — 주문별 main · support KPI · 간트차트</h1>"
            + body
            + "<p class='note'>역할 매핑: 각 주문에서 support=블로커(_01) 처리(구 AMR1), "
              "main=타겟(_02) 회수·PackingStation 운반(구 AMR2). phase 소요시간은 result JSON "
              "의 amr1/amr2_phase_durations_sec, 간트 가로 위치는 phase 이벤트 절대 시각(미션 "
              "시작 기준). 반복 실험은 주문×역할별 평균·표본표준편차·95% t-신뢰구간.</p>"
              "</body></html>")
    return html, None


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if argv:
        result_dir = os.path.expanduser(argv[0])
    else:
        root = os.path.expanduser(
            os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
        )
        result_dir = os.path.join(root, "result")
    html, err = _build_html(result_dir)
    if err:
        print(f"[render_kpi] {err}")
        return 1
    out_path = os.path.join(result_dir, "kpi_report.html")
    try:
        with open(out_path, "w", encoding="utf-8") as h:
            h.write(html)
        print(f"[render_kpi] KPI 리포트 생성: {out_path}")
        return 0
    except OSError as exc:
        print(f"[render_kpi] 리포트 쓰기 실패: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
