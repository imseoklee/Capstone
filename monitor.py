"""진행률 산출 — 결과 JSON / 로그 파일 폴링.

두 프로젝트에는 실행 상태를 물어볼 ROS 서비스나 토픽이 없다. experiment_runner
자신도 회차 완료를 latest_result.json 파일 폴링으로 감지한다. 그래서 대시보드도
같은 방식을 쓴다.

### 근본 규칙

플래너 spawn 시각(session_start_wall)보다 **오래된 결과 파일은 전부 무시**한다.
이 한 줄이 아래를 한꺼번에 무력화한다:
  - v4_2 는 latest_result.json 을 .prev 로 회전하지 **않는다** (summary/trial 만 회전)
    → 직전 세션의 status="completed" 가 그대로 남아 새 실행이 시작하자마자 완료로 보인다.
  - One_AMR 은 latest_result.json 도 회전한다 → 두 프로젝트의 규칙이 다르다.
  - 회차 수가 줄어든 실행에서 회전이 놓친 옛 trial 파일.
"""

import glob
import json
import os
import re
import time

RE_MISSION_STATE = re.compile(r"Mission state changed: \S+ -> (\S+)")
RE_TRACKING = re.compile(r"state=(\S+)\s+phase=(\S+)")
RE_RUNNER_STARTED = re.compile(r"Experiment runner started: repeat_count=(\d+)")
RE_ORDER_QUEUE = re.compile(r"Order queue \(priority desc\): (.+)")
RE_LABELED_DIR = re.compile(r"조건별 결과 폴더: (\S+) \(기존 (\d+) 회차")
RE_LABELED_DIR_SOLO = re.compile(r"label=(\S+?),?\s.*?trial offset=(\d+)")

# 로그 tail 창. isaac_lift_bridge_log 는 실측 81 MB 까지 커진다 — 절대 통째로 읽지 않는다.
TAIL_BYTES = 64 * 1024


def read_json(path, cache, key):
    """찢어진 읽기를 '파일 없음'으로 취급하지 않는다.

    이 JSON 들은 우리가 폴링하는 동안 플래너가 덮어쓰고 있다. 파싱 실패를 None 으로
    돌려주면 UI 가 1초마다 깜빡인다. 직전 정상값을 유지하는 편이 항상 낫다.
    """
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            data = json.load(handle)
        cache[key] = data
        return data
    except (OSError, ValueError):
        return cache.get(key)


def tail_text(path, nbytes=TAIL_BYTES):
    try:
        size = os.path.getsize(path)
        with open(path, "rb") as handle:
            handle.seek(max(0, size - nbytes))
            return handle.read().decode("utf-8", "replace")
    except OSError:
        return ""


def head_text(path, nbytes=64 * 1024):
    """로그 **앞부분**. 기동 마커 전용.

    `[run_planner] Nav2 is up`, `Experiment runner started`, 조건 폴더 라벨 같은 값은
    실행당 **한 번, 로그 맨 앞**(실측 offset 400~2200 바이트)에만 찍힌다. 그런데
    planner.log 는 회차가 돌면서 수백 KB 로 자라므로, tail 만 읽으면 이 마커들이
    창 밖으로 밀려나 단계 판정이 영원히 'ISAAC_STARTING' 에 머문다(실측).
    """
    try:
        with open(path, "rb") as handle:
            return handle.read(nbytes).decode("utf-8", "replace")
    except OSError:
        return ""


def last_match(pattern, text):
    found = None
    for m in pattern.finditer(text or ""):
        found = m
    return found


def mtime(path):
    try:
        return os.path.getmtime(path)
    except OSError:
        return 0.0


def fresh(path, since):
    return mtime(path) >= since


class Monitor:
    def __init__(self, config, manager):
        self.config = config
        self.manager = manager
        self._cache = {}

    # ------------------------------------------------------------------
    def snapshot(self):
        run = self.manager.run
        if not run:
            return {"run": None, "progress": None, "warnings": []}

        spec = self.config["projects"][run["project"]]
        root = os.path.expanduser(spec["root"])
        result_dir = os.path.join(root, "result")
        since = float(run.get("session_start_wall") or 0.0)
        warnings = []

        stages = self.manager.stage_liveness()
        planner_log = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   run["logs"]["planner"])
        nav2_log = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                run["logs"]["nav2"])
        # 기동 마커는 head, 회차 마커(Trial N completed / All N trials done)는 tail.
        planner_head = head_text(planner_log, 64 * 1024)
        nav2_head = head_text(nav2_log, 32 * 1024)
        planner_tail = tail_text(planner_log, 256 * 1024)

        stage_name = self._pipeline_stage(planner_head, nav2_head, planner_tail, stages)

        # --- 회차 카운트 ---
        primary = (result_dir if spec["result_layout"] == "flat"
                   else os.path.join(result_dir, spec["namespaces"][0]))
        trial_files = [p for p in glob.glob(os.path.join(primary, "trial_*.json"))
                       if fresh(p, since)]
        done_ok = len(trial_files)

        summary_path = os.path.join(result_dir, "summary.json")
        summary = (read_json(summary_path, self._cache, "summary")
                   if fresh(summary_path, since) else None)
        failed = list((summary or {}).get("failed_trials") or [])
        repeat = int(run["repeat_count"])
        done = done_ok + len(failed)
        current = min(done + 1, repeat)

        # --- 종료 판정 ---
        status, note = self._resolve_status(run, stages, planner_tail, done, repeat)
        if status != run.get("status"):
            self.manager.set_status(status)

        # --- 주문 반영 검증 ---
        mismatch, actual_orders = self._verify_orders(run, spec, root, planner_head)
        if mismatch:
            warnings.append(
                "주문 불일치 — 이 실행의 결과는 선택한 조건이 아닙니다. "
                f"선택 {run['orders']} / 실제 {actual_orders}"
            )

        # --- repeat_count 도달 검증 ---
        m = last_match(RE_RUNNER_STARTED, planner_head)
        if m and int(m.group(1)) != repeat:
            warnings.append(
                f"반복 횟수 불일치 — 요청 {repeat} 회, 러너 인식 {m.group(1)} 회"
            )

        # --- 조건 폴더 / 회차 오프셋 ---
        labeled_dir, trial_offset = self._labeled_dir(planner_head)

        # --- 회차 내 실시간 ---
        live = self._live_state(spec, root, result_dir, since)
        stall = live.pop("_stall_sec", None)
        # 회차가 실제로 도는 중에만 정체를 본다. 기동 단계(Isaac 로딩 2~3분, Nav2/AMCL
        # 대기)에는 플래너가 아직 아무것도 안 쓰는 게 정상이라, 여기서 경고하면 매 실행마다
        # 빨간 배너가 뜬다.
        if (stall is not None and stall > 300
                and status == "running" and stage_name == "TRIAL_RUNNING"):
            warnings.append(f"정체 감지 — {int(stall)}초 동안 갱신 없음")

        # --- 스테이지 사망 경고 ---
        if status == "running" and not all(s["alive"] for s in stages.values()):
            dead = [n for n, s in stages.items() if not s["alive"]]
            warnings.append(f"프로세스 사망: {', '.join(dead)}")
        if status == "orphaned":
            warnings.append("플래너는 죽었는데 Isaac 이 살아 있습니다. 중지하세요.")

        elapsed = time.time() - float(run["started_at_wall"])
        eta = None
        if done_ok > 0 and status == "running":
            per = (time.time() - since) / done_ok
            eta = max(0.0, per * (repeat - done))

        progress = {
            "stage": stage_name,
            "status_note": note,
            "trial": current,
            "trial_total": repeat,
            "trials_done": done,
            "trials_ok": done_ok,
            "trials_failed": failed,
            "trial_times": self._trial_times(summary, spec),
            "mean_total_sec": self._mean(summary, spec),
            "labeled_dir": os.path.basename(labeled_dir) if labeled_dir else None,
            "trial_offset": trial_offset,
            "elapsed_sec": elapsed,
            "eta_wall_sec": eta,
            "stall_sec": stall,
            "order_mismatch": mismatch,
            "actual_orders": actual_orders,
        }
        progress.update(live)

        run_view = dict(run)
        run_view["status"] = status
        run_view["stages"] = stages
        return {"run": run_view, "progress": progress, "warnings": warnings}

    # ------------------------------------------------------------------
    def _pipeline_stage(self, planner_head, nav2_head, planner_tail, stages):
        # 완료가 최우선 — 이 마커만 로그 끝에 찍힌다.
        if "trials done. Experiment finished." in planner_tail:
            return "FINISHED"
        if RE_RUNNER_STARTED.search(planner_head):
            return "TRIAL_RUNNING"
        if "[run_planner] Nav2 is up" in planner_head:
            return "PLANNER_STARTING"
        if "[run_planner] waiting for Nav2" in planner_head:
            return "WAIT_NAV2"
        if "[run_nav2] /clock is live" in nav2_head:
            return "NAV2_LAUNCHING"
        if "[run_nav2] waiting for Isaac /clock" in nav2_head:
            return "WAIT_CLOCK"
        return "ISAAC_STARTING" if stages.get("isaac", {}).get("alive") else "STARTING"

    def _resolve_status(self, run, stages, planner_tail, done, repeat):
        """FINISHING 이 핵심이다.

        experiment_runner 는 모든 회차가 끝나도 state="DONE" 으로 무한 no-op 할 뿐
        **프로세스가 종료되지 않는다.** ros2 launch 도 Isaac 도 계속 살아 있다.
        프로세스 종료를 기다리면 영원히 '실행 중'으로 보인다.
        """
        if run.get("status") in ("aborted", "finished", "crashed"):
            return run["status"], None
        planner_alive = stages.get("planner", {}).get("alive")
        if not planner_alive:
            if "trials done. Experiment finished." in planner_tail:
                return "finished", None
            if done >= repeat:
                return "finished", "완료 로그를 놓쳤지만 회차 수가 채워졌습니다."
            if self.manager.stop_requested:
                return "aborted", None
            return "crashed", "플래너가 예기치 않게 종료되었습니다."
        if done >= repeat:
            return "finishing", "모든 회차 완료 — 정리하려면 중지하세요."
        if run.get("status") == "orphaned":
            return "orphaned", None
        return "running", None

    def _verify_orders(self, run, spec, root, planner_tail):
        """주문 파일이 실제로 반영됐는지 확인.

        협업은 플래너가 적재한 큐를 로그로 찍는다. 비협업은 order_status.json 의
        키 집합이 곧 플래너가 적재한 큐 그 자체다(work-stealing 공유 큐).
        """
        expected = list(run["orders"])
        if spec.get("has_order_status"):
            path = os.path.join(root, "amr_navigation", "config", "order_status.json")
            data = read_json(path, self._cache, "order_status")
            if not isinstance(data, dict) or not data:
                return False, None
            actual = sorted(data.keys())
            return actual != sorted(expected), actual
        m = last_match(RE_ORDER_QUEUE, planner_tail)
        if not m:
            return False, None
        actual = [t.strip() for t in m.group(1).split(",") if t.strip()]
        return actual != expected, actual

    def _labeled_dir(self, planner_tail):
        m = last_match(RE_LABELED_DIR, planner_tail)
        if m:
            return m.group(1), int(m.group(2))
        m = last_match(RE_LABELED_DIR_SOLO, planner_tail)
        if m:
            return m.group(1), int(m.group(2))
        return None, 0

    def _trial_times(self, summary, spec):
        if not summary:
            return []
        if spec["result_layout"] == "flat":
            return list(summary.get("trials") or [])
        ns = spec["namespaces"][0]
        return list(((summary.get("namespaces") or {}).get(ns) or {}).get("trials") or [])

    def _mean(self, summary, spec):
        if not summary:
            return None
        if spec["result_layout"] == "flat":
            return summary.get("mean_total_sec")
        ns = spec["namespaces"][0]
        return ((summary.get("namespaces") or {}).get(ns) or {}).get("mean_total_sec")

    def _live_state(self, spec, root, result_dir, since):
        """회차 내 실시간 상태. 결과 레이아웃이 버전마다 다르다.

        정체 감지는 **이번 세션 안에서** 마지막으로 뭔가 갱신된 시점을 기준으로 한다.
        파일의 절대 나이를 쓰면 안 된다 — 기동 직후에는 직전 실행이 남긴 로그가 그대로
        있어서 "10044초 동안 갱신 없음" 같은 값이 나온다(실측). since 로 바닥을 깔면
        기동 직후 정체값은 0 에서 시작해 자연스럽게 자란다.
        """
        out = {"mission": {}, "robots": {}, "orders_progress": None}
        newest = float(since or 0.0)

        if spec["result_layout"] == "flat":
            path = os.path.join(result_dir, "latest_result.json")
            data = read_json(path, self._cache, "latest") if fresh(path, since) else None
            if fresh(path, since):
                newest = max(newest, mtime(path))
            if data:
                out["mission"]["_"] = {
                    "status": data.get("status"),
                    "sim_time": data.get("updated_ros_time_sec"),
                    "start": data.get("mission_start_time"),
                }
                orders = data.get("orders") or []
                # 주문 완료 = AMR2 가 PackingStation 에 배달하고 프림 삭제까지 끝난 시점.
                # packing_arrival(도착)이 아니라 packing_delete_done 을 쓰는 이유는
                # 도착 후에도 리프트다운/180도 회전이 남아 있어 아직 끝난 게 아니기 때문.
                done = sum(1 for o in orders
                           if (o.get("amr2") or {}).get("packing_delete_done") is not None)
                out["orders_progress"] = {"done": done, "total": len(orders),
                                          "names": [o.get("target_name") for o in orders]}
        else:
            for ns in spec["namespaces"]:
                path = os.path.join(result_dir, ns, "latest_result.json")
                data = read_json(path, self._cache, f"latest:{ns}") if fresh(path, since) else None
                if fresh(path, since):
                    newest = max(newest, mtime(path))
                if data:
                    out["mission"][ns] = {
                        "status": data.get("status"),
                        "sim_time": data.get("updated_ros_time_sec"),
                        "target": data.get("target_pallet"),
                    }
            path = os.path.join(root, "amr_navigation", "config", "order_status.json")
            data = read_json(path, self._cache, "order_status")
            if isinstance(data, dict) and data:
                done = sum(1 for v in data.values()
                           if isinstance(v, dict) and v.get("status") == "done")
                out["orders_progress"] = {"done": done, "total": len(data),
                                          "detail": data}

        for ns in spec["namespaces"]:
            log = os.path.join(root, f"{ns}_log")
            text = tail_text(log, 32 * 1024)
            if fresh(log, since):
                newest = max(newest, mtime(log))
            state = last_match(RE_MISSION_STATE, text)
            track = last_match(RE_TRACKING, text)
            out["robots"][ns] = {
                "state": state.group(1) if state else None,
                "phase": track.group(2) if track else None,
                "log_age_sec": (time.time() - mtime(log)) if mtime(log) else None,
            }

        out["_stall_sec"] = time.time() - newest
        return out
