"""KPI + 간트차트 리포트 생성 (One_AMR 독립 2대).

result/<ns>/latest_result.json (단일 실행) 또는 result/<ns>/trial_<i>.json (반복 실험)을
읽어, AMR1/AMR2 의 주문 처리 구간별 간트차트 + KPI 표(반복 실험은 평균/표준편차/95%CI)를
하나의 자기완결 HTML(result/kpi_report.html)로 만든다. 브라우저로 열면 된다.

표준 라이브러리만 사용(json/os/glob/math) — ROS 환경 없이도 실행 가능.
experiment_runner 가 실험 종료 시 자동 호출하며, 수동으로도 실행할 수 있다:
    python3 -m amr_navigation.render_kpi [result_dir]
"""

import glob
import json
import math
import os
import sys

# 주문 1건의 처리 구간 = (표시명, 시작 이벤트 키, 종료 이벤트 키). 플래너가 result JSON 의
# events 에 절대 ROS 시각(초)으로 기록한다. 로봇별 파일이라 키는 모두 amr1_* 접두어.
# 간트 구간 정의: (표시명, 시작 이벤트, 종료 이벤트).
# 플래너가 _set_robot_mission_state 훅에서 모든 상태 진입 시각을 "state_<STATE>" 로
# 자동 기록하므로, 여기서는 그 키를 조합해 구간만 정의하면 된다(플래너 수정 불필요).
# 값이 없는 구간은 _segments_from_events 가 dur=None 으로 두고 간트에서 생략한다.
# === 6분류 (2026-07-30, 사용자 지정) ===
# 예전에는 11구간으로 잘게 나눴는데, v4_2(협업)와 같은 축으로 비교하려면 분류가 같아야
# 한다. 색·순서·이름을 v4_2 render_kpi 와 **동일하게** 맞췄다.
CATEGORY_ORDER = [
    "이동", "대기", "재배치", "재배치 중 대기", "PackingStation 이동", "복귀",
]
CATEGORY_COLORS = {
    "이동": "#4e79a7",                 # 파랑  — Nav2 로 pre_dock 까지
    "대기": "#bab0ac",                 # 회색  — Nav2 주행 중 대기
    "재배치": "#f28e2b",               # 주황  — 도킹 중 이동 전부
    "재배치 중 대기": "#ffbe7d",        # 연주황 — 재배치 도중 정지
    "PackingStation 이동": "#59a14f",  # 초록  — pre_dock → PackingStation
    "정리": "#8cd17d",                 # 연초록 — 팔레트 삭제 + 리프트다운 + 180° 회전
    "복귀": "#b07aa1",                 # 보라  — 초기위치로
}

# 구간은 끊김 없이 이어지도록 정의한다. 같은 분류가 두 번 나오는 건 정상(사이에 대기가
# 끼어 있어 시간축에서 떨어져 있다).
# v4_2 와의 대응:
#   PACKING_FINALIZING~TURN_180(삭제+리프트다운) = v4_2 의 packing_delete_done~packing_arrival
#   TURN_180~COMPLETED(180°회전+귀가)          = v4_2 의 packing_arrival~role_finished
# One_AMR 은 단일 로봇이라 "대기"(Nav2 주행 중 상대를 기다리는 구간)가 존재하지 않는다.
# 이 분류가 항상 0 으로 나오는 것 자체가 두 시스템의 구조적 차이다.
SEGMENTS = [
    ("이동", "state_MOVE_TO_PRE_DOCK", "state_DIGGING"),
    ("재배치", "state_DIGGING", "state_WAIT"),
    ("재배치 중 대기", "state_WAIT", "state_LOWERING"),
    ("재배치", "state_LOWERING", "state_MOVING_TO_PACKING"),
    # 경계를 PACKING_TURN_180 이 아니라 PACKING_FINALIZING 으로 잡는다. 마지막 주문이든
    # 중간 주문이든 항상 찍히는 상태이기 때문이다.
    # ★ 2026-08-04: 예전 주석은 "마지막 팔레트를 배달한 로봇은 그 자리에서 회차가 끝나
    # (lift_down/180° 회전/귀가 생략) TURN_180 을 아예 거치지 않는다"고 했으나, 회차
    # 종료가 '전량 배달 + 전원 귀가' 로 바뀌면서 **모든 로봇이 같은 후처리를 거친다.**
    # 그래서 정리 구간과 실제 귀가 주행을 분리해 볼 수 있게 됐다.
    ("PackingStation 이동", "state_MOVING_TO_PACKING", "state_PACKING_FINALIZING"),
    ("정리", "state_PACKING_FINALIZING", "state_MOVING_HOME"),
    ("복귀", "state_MOVING_HOME", "state_COMPLETED"),
]

# 95% 양측 t 값(df -> t). df 가 표에 없으면 가장 가까운 하위 df, df>=30 이면 1.96.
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
    """평균, 표본표준편차, 95%CI 반폭 반환."""
    vals = [v for v in values if v is not None]
    n = len(vals)
    if n == 0:
        return None
    mean = sum(vals) / n
    if n == 1:
        return {"n": 1, "mean": mean, "std": 0.0, "ci": 0.0}
    var = sum((v - mean) ** 2 for v in vals) / (n - 1)
    std = math.sqrt(var)
    ci = _t95(n - 1) * std / math.sqrt(n)
    return {"n": n, "mean": mean, "std": std, "ci": ci}


def _order_of(trial):
    """이 회차에서 이 로봇이 맡은 주문 이름 ('B_02' 형태). 없으면 None."""
    name = (trial or {}).get("target_pallet")
    if not name:
        return None
    return name[len("PalletBin_"):] if name.startswith("PalletBin_") else name


def _robot_label(ns, order_index, order=None):
    """행 라벨. 담당 주문을 앞에 세운다.

    ★ 2026-08-02: 예전에는 "AMR1 (/ns)" 로만 찍혀 **어느 주문을 맡았는지 알 수
    없었다.** One_AMR 의 주문 배정은 고정이 아니라(order_status.json 파일락으로
    먼저 잡는 쪽이 첫 주문), 회차마다 바뀔 수 있다. B 와 H 는 pre_dock 거리부터
    달라(9.4 m vs 14.6 m) 섞이면 통계가 무의미해진다.
    """
    tag = "AMR1" if order_index == 0 else "AMR2"
    if order:
        return f"{order} · {tag} (/{ns})"
    return f"{tag} (/{ns})"


def _load_results(result_dir):
    """{ns: {'latest': data|None, 'trials': [data,...]}} 반환. ns 는 정렬 순서."""
    out = {}
    if not os.path.isdir(result_dir):
        return out
    for entry in sorted(os.listdir(result_dir)):
        ns_dir = os.path.join(result_dir, entry)
        if not os.path.isdir(ns_dir):
            continue
        latest_path = os.path.join(ns_dir, "latest_result.json")
        trial_paths = sorted(glob.glob(os.path.join(ns_dir, "trial_*.json")),
                             key=_trial_sort_key)
        if not os.path.exists(latest_path) and not trial_paths:
            continue
        rec = {"latest": None, "trials": []}
        if os.path.exists(latest_path):
            rec["latest"] = _safe_load(latest_path)
        for tp in trial_paths:
            d = _safe_load(tp)
            if d is not None:
                # 회차 번호를 파일명에서 실어 보낸다. 미션 단위 지표(총 처리시간)는 두
                # 네임스페이스 파일에 **같은 값이 복사돼** 있어, 회차로 묶지 않으면 N 이
                # 두 배로 부풀고 표준편차가 왜곡된다. 실패 회차로 결번이 생겨도
                # (trial_3 없음) 리스트 인덱스와 달리 번호가 밀리지 않는다.
                d["_trial_no"] = _trial_sort_key(tp)[0]
                rec["trials"].append(d)
        out[entry] = rec
    return out


def _safe_load(path):
    try:
        with open(path, "r", encoding="utf-8") as h:
            return json.load(h)
    except (OSError, ValueError):
        return None


def _trial_sort_key(path):
    """trial_2 < trial_10 이 되도록 숫자 기준 정렬(30회 실험에서 사전식이면 순서가 뒤섞인다)."""
    base = os.path.basename(path)
    digits = "".join(ch for ch in base if ch.isdigit())
    return (int(digits) if digits else 0, base)


def _segments_from_events(events):
    """이벤트 dict -> [(name, start, end, dur)]. 시각 없으면 dur=None(간트에서 생략)."""
    segs = []
    for name, k0, k1 in SEGMENTS:
        s = events.get(k0) if events else None
        e = events.get(k1) if events else None
        dur = None if (s is None or e is None or e < s) else (e - s)
        segs.append((name, s, e, dur))
    return segs


# ----------------------------- 렌더링 -----------------------------

def _esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def _svg_gantt(rows, mode, markers=None):
    """rows = [(label, [(name, start_rel, dur)])] (start_rel = 미션 시작 기준 시각).

    mode='abs'(단일 실행, 실제 시각) / 'mean'(반복 실험, 회차 평균).
    ★ 2026-08-06: 'mean' 도 **미션 시작 기준 절대 시간축**으로 바뀌었다. 예전에는 각 행을
    0 에서 시작해 구간을 순서대로 쌓아, 두 AMR 이 실제로 병렬 진행한 사실이 사라지고
    가로축 끝이 '가장 긴 한 행의 길이'가 돼 미션 전체 길이와 달랐다.

    markers = [(라벨, 초), ...] — 세로 점선 + 라벨. 주 지표가 끝나는 시각(복귀 제외)처럼
    "축의 어디까지가 KPI 인지"를 표시하는 용도.
    """
    if not rows:
        return "<p>표시할 구간 데이터가 없습니다.</p>"
    left = 190
    row_h = 46
    top = 30
    width = 1000
    bottom_axis = 34
    markers = [(lbl, t) for lbl, t in (markers or [])
               if isinstance(t, (int, float)) and t > 0]
    if markers:
        top += 16          # 마커 라벨을 얹을 자리
    t_max = 0.0
    for _, segs in rows:
        for _, s, d in segs:
            if s is not None and d is not None:
                t_max = max(t_max, s + d)
    for _, t in markers:
        t_max = max(t_max, t)
    t_max = max(t_max, 1.0)
    plot_w = width - left - 30
    height = top + row_h * len(rows) + bottom_axis

    def x(t):
        return left + plot_w * (t / t_max)

    parts = [f'<svg viewBox="0 0 {width} {height}" width="100%" '
             f'style="max-width:{width}px" font-family="sans-serif" font-size="12">']
    # 세로 눈금선 + 시간축
    ticks = 8
    for i in range(ticks + 1):
        t = t_max * i / ticks
        xp = x(t)
        parts.append(f'<line x1="{xp:.1f}" y1="{top}" x2="{xp:.1f}" '
                     f'y2="{top + row_h*len(rows)}" stroke="#e5e5e5"/>')
        parts.append(f'<text x="{xp:.1f}" y="{top + row_h*len(rows) + 16}" '
                     f'text-anchor="middle" fill="#666">{t:.0f}s</text>')
    # 로봇별 행
    for r, (label, segs) in enumerate(rows):
        y = top + r * row_h + 6
        parts.append(f'<text x="8" y="{y + 22}" font-weight="600">{_esc(label)}</text>')
        for si, (name, s, d) in enumerate(segs):
            if s is None or d is None:
                continue
            xp = x(s)
            wp = max(1.0, plot_w * (d / t_max))
            color = CATEGORY_COLORS.get(name, "#bbb")
            parts.append(f'<rect x="{xp:.1f}" y="{y}" width="{wp:.1f}" height="{row_h-14}" '
                         f'rx="3" fill="{color}" opacity="0.88"><title>{_esc(name)}: '
                         f'{d:.1f}s</title></rect>')
            if wp > 34:
                parts.append(f'<text x="{xp + wp/2:.1f}" y="{y + (row_h-14)/2 + 4:.1f}" '
                             f'text-anchor="middle" fill="#fff">{d:.1f}s</text>')
    for lbl, t in markers:
        xp = x(t)
        parts.append(f'<line x1="{xp:.1f}" y1="{top - 14}" x2="{xp:.1f}" '
                     f'y2="{top + row_h*len(rows)}" stroke="#c0392b" '
                     f'stroke-width="1.5" stroke-dasharray="5 3"/>')
        parts.append(f'<text x="{xp - 4:.1f}" y="{top - 18}" text-anchor="end" '
                     f'fill="#c0392b" font-weight="600">{_esc(lbl)} {t:.1f}s</text>')
    parts.append("</svg>")
    # 범례
    leg = ['<div class="legend">']
    for name in CATEGORY_ORDER:
        leg.append(f'<span><i style="background:{CATEGORY_COLORS[name]}"></i>{_esc(name)}</span>')
    leg.append("</div>")
    return "".join(parts) + "".join(leg)


def _fmt(v, unit="s"):
    return f"{v:.2f}{unit}" if v is not None else "—"


def _kpi_table_single(robots):
    """robots = [(label, segs, events)] — 단일 실행 KPI 표."""
    head = "".join(f"<th>{_esc(n)}</th>" for n in CATEGORY_ORDER)
    rows_html = []
    makespan_end, makespan_start = None, None
    for label, segs, events in robots:
        # 같은 분류가 여러 번 나오므로 합쳐서 6칸으로 만든다.
        by_cat = {}
        for name, _s, _e, d in segs:
            if d is not None:
                by_cat[name] = by_cat.get(name, 0.0) + d
        cells = "".join(f"<td>{_fmt(by_cat.get(n))}</td>" for n in CATEGORY_ORDER)
        starts = [s for _, s, _, _ in segs if s is not None]
        ends = [e for _, _, e, _ in segs if e is not None]
        total = (max(ends) - min(starts)) if starts and ends else None
        if starts:
            makespan_start = min(starts) if makespan_start is None else min(makespan_start, min(starts))
        if ends:
            makespan_end = max(ends) if makespan_end is None else max(makespan_end, max(ends))
        rows_html.append(f"<tr><td class='rl'>{_esc(label)}</td>{cells}"
                         f"<td class='tot'>{_fmt(total)}</td></tr>")
    makespan = (makespan_end - makespan_start) if (makespan_start is not None and makespan_end is not None) else None
    extra = (f"<p class='kpi'>Makespan(전체 완료 시간): <b>{_fmt(makespan)}</b>"
             f"{' · Throughput: <b>%.3f 주문/분</b>' % (len(robots)/(makespan/60)) if makespan else ''}</p>")
    return (f"<table><thead><tr><th>로봇</th>{head}<th>합계</th></tr></thead>"
            f"<tbody>{''.join(rows_html)}</tbody></table>{extra}")


def _kpi_table_repeat(keys, per_robot_seg_durations, repeat_count,
                      group_ns=None, group_order=None, per_seg=None):
    """per_robot_seg_durations = {그룹키: {분류: [회차별 값]}}. 통계 표.

    그룹키는 주문 이름(B_02 …)이 1순위, 주문 정보가 없는 옛 파일은 네임스페이스.

    per_seg = {그룹키: {SEGMENTS 인덱스: {'starts': [...], 'durs': [...]}}} 를 주면 간트를
    **미션 시작 기준 절대 시각**으로 배치한다(회차별 오프셋의 평균). 주지 않으면 예전처럼
    0 에서 구간을 순서대로 쌓는다 — 옛 결과 파일(구간 시각이 없는 경우) 폴백.
    """
    group_ns = group_ns or {}
    group_order = group_order or {}
    per_seg = per_seg or {}
    blocks = []
    mean_rows = []  # 간트용
    for order_index, key in enumerate(keys):
        segd = per_robot_seg_durations.get(key, {})
        ns = group_ns.get(key, key)
        order = group_order.get(key)
        rows_html = []
        cum = 0.0
        gantt_segs = []
        total_means = 0.0
        for name in CATEGORY_ORDER:
            st = _stats(segd.get(name, []))
            if st is None:
                rows_html.append(f"<tr><td class='rl'>{_esc(name)}</td>"
                                 "<td>—</td><td>—</td><td>—</td><td>—</td></tr>")
                continue
            rows_html.append(
                f"<tr><td class='rl'>{_esc(name)}</td>"
                f"<td>{st['mean']:.2f}</td><td>{st['std']:.2f}</td>"
                f"<td>[{st['mean']-st['ci']:.2f}, {st['mean']+st['ci']:.2f}]</td>"
                f"<td>{st['n']}</td></tr>")
            if key not in per_seg:      # 폴백: 0 기준 순차 배치
                gantt_segs.append((name, cum, st["mean"]))
            cum += st["mean"]
            total_means += st["mean"]
        if key in per_seg:
            # 절대 배치: SEGMENTS 정의 순서대로, 각 구간의 시작 오프셋 평균에 놓는다.
            # 분류를 합치지 않으므로 같은 분류가 두 번 나오는 것(사이에 대기가 낀 경우)도
            # 시간축에서 떨어져 그대로 보인다.
            for idx, acc in sorted(per_seg[key].items()):
                s, d = _stats(acc["starts"]), _stats(acc["durs"])
                if s is None or d is None:
                    continue
                gantt_segs.append((SEGMENTS[idx][0], max(0.0, s["mean"]), d["mean"]))
        mean_rows.append((_robot_label(ns, order_index, order), gantt_segs))
        blocks.append(
            f"<h3>{_esc(_robot_label(ns, order_index, order))} — 구간별 통계 "
            f"(총 평균 {total_means:.2f}s)</h3>"
            "<table><thead><tr><th>구간</th><th>평균(s)</th><th>표준편차(s)</th>"
            "<th>95% 신뢰구간</th><th>N</th></tr></thead>"
            f"<tbody>{''.join(rows_html)}</tbody></table>")
    return "".join(blocks), mean_rows


def _build_html(result_dir):
    data = _load_results(result_dir)
    if not data:
        return None, "결과 파일이 없습니다 (result/<ns>/latest_result.json 또는 trial_*.json)."

    is_repeat = any(len(rec["trials"]) >= 2 for rec in data.values())

    body = []
    if is_repeat:
        # 반복 실험: 구간별 durations 집계.
        # ★ 2026-08-02: 로봇이 아니라 **주문 기준**으로 묶는다. 배정이 회차마다
        # 바뀔 수 있으므로 로봇으로 묶으면 B/H 가 섞인 평균이 나온다. 주문 정보가
        # 없는 옛 결과 파일은 기존대로 네임스페이스로 묶는다(하위호환).
        per_robot = {}
        per_seg = {}       # 그룹키 -> {SEGMENTS 인덱스: {'starts': [...], 'durs': [...]}}
        group_ns = {}      # 그룹키 -> 대표 네임스페이스(라벨용)
        group_order = {}   # 그룹키 -> 주문 이름
        max_trials = 0
        # 미션 단위 지표는 회차로 묶어 **한 번만** 센다(두 ns 파일에 같은 값이 들어 있다).
        mission_by_trial = {}
        for ns, rec in data.items():
            max_trials = max(max_trials, len(rec["trials"]))
            for tr in rec["trials"]:
                order = _order_of(tr)
                key = order or ns
                per_robot.setdefault(key, {cat: [] for cat in CATEGORY_ORDER})
                group_ns.setdefault(key, ns)
                group_order[key] = order
                events = tr.get("events", {}) or {}
                segs = _segments_from_events(events)
                # **회차당 분류별로 1개 값**. 구간별로 넣으면 같은 분류가 두 번 들어가
                # N 이 부풀고 평균이 회차 총합과 달라진다.
                by_cat = {}
                for name, _s, _e, d in segs:
                    if d is not None:
                        by_cat[name] = by_cat.get(name, 0.0) + d
                for cat in CATEGORY_ORDER:
                    per_robot[key][cat].append(by_cat.get(cat))
                # 절대 시간축 간트용: 미션 시작(= 첫 로봇이 움직인 시각, 두 ns 에 같은
                # 값이 기록된다)을 0 으로 옮긴 구간 시작 오프셋을 회차마다 모은다.
                t0 = events.get("amr1_move_start_time")
                if not isinstance(t0, (int, float)):
                    starts = [s for _, s, _, _ in segs if s is not None]
                    t0 = min(starts) if starts else 0.0
                for idx, (_name, s, _e, d) in enumerate(segs):
                    if s is None or d is None:
                        continue
                    acc = per_seg.setdefault(key, {}).setdefault(
                        idx, {"starts": [], "durs": []})
                    acc["starts"].append(s - t0)
                    acc["durs"].append(d)
                durs = tr.get("durations") or {}
                slot = mission_by_trial.setdefault(
                    tr.get("_trial_no"), {"proc": None, "full": None})
                for name, field in (("proc", "total_processing_time_sec"),
                                    ("full", "total_time_sec")):
                    v = durs.get(field)
                    if isinstance(v, (int, float)):
                        slot[name] = v if slot[name] is None else max(slot[name], v)
        proc_totals = [m["proc"] for m in mission_by_trial.values() if m["proc"] is not None]
        full_totals = [m["full"] for m in mission_by_trial.values() if m["full"] is not None]
        keys = sorted(per_robot)   # 주문 이름 순(B_02, H_02 …)
        table_html, mean_rows = _kpi_table_repeat(
            keys, per_robot, max_trials, group_ns, group_order, per_seg)
        # 주 지표(복귀 제외)가 끝나는 지점. 축 오른쪽 끝(복귀 완료)과 이 선 사이가 복귀다.
        tp = _stats(proc_totals)
        markers = [("주 지표 종료(복귀 제외)", tp["mean"])] if tp else []
        body.append(f"<h2>반복 실험 요약 (N={max_trials}회)</h2>")
        body.append("<h3>구간별 평균 간트차트 (미션 시작 기준 절대 시간축)</h3>")
        body.append(
            "<p class='note'>가로축은 미션 시작을 0 으로 둔 시뮬레이션 시간(초)이고, "
            "오른쪽 끝은 복귀까지 마친 시각이다. 각 구간은 회차별 시작 오프셋의 "
            "<b>평균 위치</b>에 놓이므로, 두 AMR 이 서로 다른 주문을 동시에 처리하며 "
            "겹치는 구간이 그대로 보인다. 회차마다 시각이 조금씩 달라 평균 타임라인에서는 "
            "구간 사이에 작은 틈이 생길 수 있다.</p>")
        body.append(_svg_gantt(mean_rows, "mean", markers=markers))
        wr = _stats(full_totals)
        if tp or wr:
            aux = []
            if tp:
                aux.append(f"처리시간(복귀 제외) 평균 <b>{tp['mean']:.2f}s</b> "
                           f"(std {tp['std']:.2f}, N={tp['n']})")
            if wr:
                aux.append(f"복귀 포함 평균 <b>{wr['mean']:.2f}s</b>")
            body.append("<p class='kpi'>" + " · ".join(aux) + "</p>")
        body.append(table_html)
    else:
        # 단일 실행: 절대 시각 간트(동시성 표시).
        robots = []
        t0 = None
        for ns, rec in data.items():
            d = rec["latest"] or (rec["trials"][0] if rec["trials"] else None)
            if d is None:
                continue
            segs = _segments_from_events(d.get("events", {}))
            starts = [s for _, s, _, _ in segs if s is not None]
            if starts:
                t0 = min(starts) if t0 is None else min(t0, min(starts))
            robots.append((ns, segs, d.get("events", {}), _order_of(d)))
        t0 = t0 or 0.0
        gantt_rows = []
        table_robots = []
        for order_index, (ns, segs, events, order) in enumerate(robots):
            rel = [(name, (s - t0) if s is not None else None, d) for name, s, e, d in segs]
            gantt_rows.append((_robot_label(ns, order_index, order), rel))
            table_robots.append((_robot_label(ns, order_index, order),
                                 [(name, (s - t0 if s is not None else None),
                                   (e - t0 if e is not None else None), d)
                                  for name, s, e, d in segs], events))
        body.append("<h2>단일 실행 KPI</h2>")
        body.append("<h3>간트차트 (실제 시각 · 로봇 동시 진행)</h3>")
        body.append(_svg_gantt(gantt_rows, "abs"))
        body.append(_kpi_table_single(table_robots))

    css = """
    body{font-family:sans-serif;margin:24px;color:#222;background:#fafafa}
    h1{font-size:20px} h2{font-size:17px;margin-top:26px} h3{font-size:14px;color:#444}
    table{border-collapse:collapse;margin:8px 0 18px;font-size:13px;background:#fff}
    th,td{border:1px solid #ddd;padding:5px 9px;text-align:right}
    th{background:#f0f0f0} td.rl{text-align:left;font-weight:600} td.tot{font-weight:700;background:#f7f7f7}
    .legend{margin:8px 0 4px;font-size:12px}
    .legend span{margin-right:14px;white-space:nowrap}
    .legend i{display:inline-block;width:12px;height:12px;border-radius:2px;margin-right:4px;vertical-align:-1px}
    .kpi{font-size:13px;background:#eef;padding:8px 12px;border-radius:6px;display:inline-block}
    .note{color:#777;font-size:12px}
    """
    html = (f"<!doctype html><html lang='ko'><head><meta charset='utf-8'>"
            f"<title>One_AMR KPI 리포트</title><style>{css}</style></head><body>"
            f"<h1>One_AMR 독립 2대 — KPI · 간트차트</h1>"
            + "".join(body)
            + "<p class='note'>구간: 초기→pre_dock 이동 / 장애물 임시배치 / 타겟 임시배치 / "
              "장애물 재배치 / 타겟 packing 운반. 시간은 result JSON 이벤트 시각 기반. "
              "반복 실험은 회차별 구간 durations 의 평균·표본표준편차·95% t-신뢰구간.</p>"
            "</body></html>")
    return html, None


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if argv:
        result_dir = os.path.expanduser(argv[0])
    else:
        root = os.path.expanduser(
            os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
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
