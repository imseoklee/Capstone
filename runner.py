"""실험 실행 감독자 — 주문 파일 기록 + 세 스크립트 spawn/stop/adopt.

이 모듈은 **ROS 를 소스하지 않고 rclpy 를 import 하지 않는다.** 대시보드는 실험의
참여자가 아니라 감독자다. 하는 일은 셋뿐이다:
  1) PalletBin_Order 를 쓰고
  2) run_isaac_headless.sh / run_nav2.sh / run_planner.sh 를 띄우고
  3) 파일을 읽는다.

세 스크립트는 각각 /clock 과 bt_navigator 를 기다리며 **스스로 순서를 맞춘다**
(run_all.sh 와 동일). 그래서 셋을 한꺼번에 띄워도 된다.
"""

import fcntl
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATE_DIR = os.path.join(BASE_DIR, "state")
RUNS_DIR = os.path.join(BASE_DIR, "runs")
CURRENT_RUN = os.path.join(STATE_DIR, "current_run.json")

# GUI 모드도 run_isaac.sh 가 아니라 run_isaac_headless.sh 를 쓴다 (CAPSTONE_HEADLESS=0).
# run_isaac.sh 는 사람이 스테이지 열기 → Script Editor 브리지 실행 → Play 를 손으로
# 해야 한다. run_isaac_headless.py 는 그 순서를 코드로 수행하므로 창을 띄운 채로도
# Play 버튼을 누를 필요가 없다.
STAGES = ("isaac", "nav2", "planner")
STAGE_SCRIPT = {
    "isaac": "run_isaac_headless.sh",
    "nav2": "run_nav2.sh",
    "planner": "run_planner.sh",
}

# 세 스크립트는 모두 마지막에 `exec` 로 자기를 대체한다 → **명령줄이 바뀐다.**
#   run_isaac_headless.sh -> /bin/bash ~/isaacsim/python.sh .../run_isaac_headless.py
#   run_nav2.sh           -> ros2 launch iw_hub_navigation multiple_robot_..._navigation.launch.py
#   run_planner.sh        -> ros2 launch amr_navigation amr_navigation.launch.py
# 스크립트 이름만 보고 생존을 판정하면, 대시보드를 재시작했을 때(adopt) 살아 있는 실행을
# 전부 죽은 것으로 오판한다. 그래서 exec 전/후 양쪽 이름을 다 받아둔다.
STAGE_NEEDLES = {
    "isaac": ["run_isaac_headless.sh", "run_isaac_headless.py"],
    "nav2": ["run_nav2.sh", "multiple_robot_iw_hub_navigation.launch.py"],
    "planner": ["run_planner.sh", "amr_navigation.launch.py"],
}

LABEL_RE = re.compile(r"^[A-Za-z0-9_]{1,64}$")


# --------------------------------------------------------------------------
# 주문 이름 / 라벨 helpers
# --------------------------------------------------------------------------
def parse_order_file(text):
    """capstone_logic.load_order_list 와 같은 규칙으로 파싱.

    ROS 패키지를 import 하지 않고 여기서 다시 구현한다 — 두 저장소의 패키지 이름이
    똑같이 `amr_navigation` 이라 동시에 올릴 수 없고, sys.path 로 끌어오면 비침습
    원칙이 깨진다. 파싱 자체는 8줄이라 중복 비용이 거의 없다.
    """
    orders = []
    for line in (text or "").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        for token in line.split(","):
            token = token.strip()
            if token:
                orders.append(token)
    return orders


def label_from_orders(orders):
    """['PalletBin_E_02', 'PalletBin_K_02'] -> 'E_K_02'.

    experiment_labels.label_from_signature 와 같은 규칙(라인 글자들 + 공통 접미).
    러너는 라벨을 결과 JSON 에서 뽑지만, 대시보드는 실행 전에 폴더 이름을 미리
    보여줘야 하므로 주문 이름에서 같은 값을 계산한다.
    """
    letters, suffixes = [], set()
    for name in orders or []:
        parts = str(name).split("_")
        if len(parts) >= 3:
            letters.append(parts[-2])
            suffixes.add(parts[-1])
        elif name:
            letters.append(str(name))
    if not letters:
        return ""
    suffix = suffixes.pop() if len(suffixes) == 1 else ""
    return "_".join(letters) + (f"_{suffix}" if suffix else "")


def _atomic_write(path, text):
    """같은 디렉터리에 .tmp 로 쓰고 fsync 후 rename.

    같은 파일시스템이므로 rename 이 원자적이다 → 플래너가 반쯤 쓰인 주문 파일을
    읽는 일이 구조적으로 불가능하다.
    """
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


# --------------------------------------------------------------------------
# 프로세스 생존 확인
# --------------------------------------------------------------------------
def _cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as handle:
            return handle.read().replace(b"\0", b" ").decode("utf-8", "replace")
    except OSError:
        return None


def pid_alive(pid, needles):
    """PID 생존 + 명령줄 일치.

    명령줄까지 보는 이유는 PID 재사용이다. 대시보드가 재시작된 뒤 옛 PID 가 전혀
    다른 프로세스에 재할당돼 있으면 '실행 중'으로 오판한다.

    needles 는 문자열 하나 또는 목록. 하나라도 맞으면 산 것으로 본다(exec 전/후).
    """
    if not pid:
        return False
    line = _cmdline(int(pid))
    if not line:
        return False
    if not needles:
        return True
    if isinstance(needles, str):
        needles = [needles]
    return any(n in line for n in needles)


class RunManagerError(Exception):
    def __init__(self, message, reason="error", status=400):
        super().__init__(message)
        self.reason = reason
        self.status = status


# --------------------------------------------------------------------------
class RunManager:
    def __init__(self, config):
        self.config = config
        self.lock = threading.RLock()
        self.run = None            # 진행/종료된 실행의 메타데이터 dict
        self._procs = {}           # 우리가 직접 띄운 Popen (adopt 된 실행에는 없음)
        self._stop_requested = False
        os.makedirs(STATE_DIR, exist_ok=True)
        os.makedirs(RUNS_DIR, exist_ok=True)
        # 대시보드 두 개가 같은 상태 파일을 두고 싸우지 않도록 프로세스 수명 동안 붙잡는다.
        self._lockfile = open(os.path.join(STATE_DIR, "dashboard.lock"), "w")
        try:
            fcntl.flock(self._lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise SystemExit(
                "다른 대시보드가 이미 실행 중입니다 (state/dashboard.lock)."
            )

    # -- 프로젝트 helpers ---------------------------------------------------
    def project(self, key):
        spec = self.config["projects"].get(key)
        if not spec:
            raise RunManagerError(f"알 수 없는 버전: {key}", "bad_project")
        return spec

    def root(self, key):
        return os.path.expanduser(self.project(key)["root"])

    def order_file(self, key):
        return os.path.join(self.root(key), "amr_navigation", "config", "PalletBin_Order")

    def token(self, line):
        return self.config["order_token"].replace("{L}", line)

    def prefix_orders(self, n):
        seq = self.config["prefix_sequence"][: max(0, int(n))]
        return [self.token(line) for line in seq]

    def is_prefix(self, orders):
        return list(orders) == self.prefix_orders(len(orders))

    # -- 타임아웃 추정 ------------------------------------------------------
    def estimate_timeout(self, order_count):
        """회차 타임아웃(벽시계) 추정.

        experiment_runner 의 trial_timeout_sec 은 **벽시계**다(그 노드는 use_sim_time
        을 켜지 않는다). 기본 2500 s 는 RTF 27% 에서 sim 675 s ≈ 주문 3개 분량이라,
        주문이 4개 이상이면 정상 진행 중인 회차가 FAILED 로 기록된다.
        """
        d = self.config["defaults"]
        sim = float(d["sim_sec_per_order"]) * max(1, int(order_count))
        wall = sim / float(d["rtf_estimate"]) * float(d["timeout_safety"])
        return round(max(float(d["timeout_floor"]), wall))

    # -- 상태 저장/복구 -----------------------------------------------------
    def _persist(self):
        if self.run is None:
            try:
                os.remove(CURRENT_RUN)
            except OSError:
                pass
            return
        _atomic_write(CURRENT_RUN, json.dumps(self.run, ensure_ascii=False, indent=2))

    def adopt(self):
        """대시보드 재시작 후 진행 중이던 실행을 다시 붙잡는다.

        진행률 산출이 전부 파일 기반(무상태)이라, PID 생존 여부만 확인하면 그대로
        이어서 감시할 수 있다.
        """
        try:
            with open(CURRENT_RUN, "r", encoding="utf-8") as handle:
                run = json.load(handle)
        except (OSError, ValueError):
            return
        if run.get("status") != "running":
            self.run = run
            return

        alive = {
            name: pid_alive(run["pids"].get(name),
                            STAGE_NEEDLES.get(name) or run["cmdlines"].get(name))
            for name in STAGES
        }
        run["adopted"] = True
        if alive.get("planner"):
            run["status"] = "running"
        elif any(alive.values()):
            run["status"] = "orphaned"
        else:
            log = os.path.join(BASE_DIR, run["logs"]["planner"])
            run["status"] = (
                "finished" if _log_contains(log, "trials done. Experiment finished.")
                else "crashed"
            )
        self.run = run
        self._persist()

    # -- 실행 ---------------------------------------------------------------
    def start(self, project_key, mode, orders, repeat_count, trial_timeout_sec=None,
              rviz=False):
        with self.lock:
            if self.run and self.run.get("status") in ("running", "finishing"):
                raise RunManagerError("이미 실행 중입니다.", "run_active", 409)

            spec = self.project(project_key)
            root = self.root(project_key)
            if not os.path.isdir(root):
                raise RunManagerError(f"프로젝트 폴더 없음: {root}", "bad_root")

            orders = [str(o).strip() for o in (orders or []) if str(o).strip()]
            if not orders:
                raise RunManagerError("주문을 하나 이상 선택하세요.", "no_orders")

            headless = (mode != "gui")
            if not headless and not os.environ.get("DISPLAY"):
                raise RunManagerError(
                    "DISPLAY 가 없어 GUI 모드를 쓸 수 없습니다 (headless 로 실행하세요).",
                    "no_display", 409,
                )

            # 다른 Isaac 인스턴스가 살아 있으면 거부. 둘이 동시에 뜨면 GPU/sim 컨텍스트가
            # 충돌해 segfault 난다.
            # 예전엔 "isaacsim/kit/kit" 하나만 봤는데, 그 패턴은 headless/GUI 러너
            # (isaacsim/python.sh + kit/python)를 못 잡아 사실상 무력했다.
            leftover = isaac_pids()
            if leftover:
                raise RunManagerError(
                    "Isaac Sim 이 이미 떠 있습니다 (PID %s). 'Isaac Sim 종료' 를 먼저 누르세요."
                    % ", ".join(str(p) for p in sorted(leftover)),
                    "isaac_alive", 409,
                )

            repeat_count = max(1, int(repeat_count or 1))
            timeout = float(trial_timeout_sec or self.estimate_timeout(len(orders)))

            # --- 주문 파일 ---
            self._write_order_file(project_key, orders)

            # 비협업은 두 플래너가 order_status.json 으로 work-stealing 한다. 다른 주문
            # 집합의 잔재가 남아 있으면 큐가 어긋나므로 미리 지운다(런치도 지우지만,
            # 우리가 먼저 지워 두면 monitor 가 '아직 미초기화' 상태를 구분할 수 있다).
            if spec.get("has_order_status"):
                lift = os.path.join(root, "amr_navigation", "config")
                for name in ("order_status.json", "experiment_marks.json"):
                    try:
                        os.remove(os.path.join(lift, name))
                    except OSError:
                        pass

            # --- 이전 잔재 정리 ---
            self._run_stop_script(project_key, wait=True)
            time.sleep(2)

            run_id = time.strftime("%Y%m%d_%H%M%S") + "_" + project_key
            log_dir = os.path.join(RUNS_DIR, run_id)
            os.makedirs(log_dir, exist_ok=True)

            base_env = dict(os.environ)
            base_env["PYTHONUNBUFFERED"] = "1"
            base_env["RCUTILS_COLORIZED_OUTPUT"] = "0"

            rv = spec["rviz_env"]
            stage_env = {
                # async rendering 은 RTX 라이다를 죽인다 — 퍼블리셔만 남고 스캔이 하나도
                # 안 나와 AMCL 이 map->odom 을 못 내고 Nav2 기동이 통째로 멈춘다.
                # run_isaac_headless.py 도 이제 강제로 끄지만(2026-09-07 수정), 오래된
                # 체크아웃에서도 안전하도록 여기서도 명시한다.
                "isaac": {"CAPSTONE_HEADLESS": "0" if not headless else "1",
                          "CAPSTONE_ASYNC_RENDERING": "0",
                          "CAPSTONE_ASYNC_RENDERING_LOWLATENCY": "0"},
                "nav2": dict(spec.get("extra_env") or {},
                             **{rv["name"]: rv["on"] if rviz else rv["off"]}),
                "planner": {"REPEAT_COUNT": str(repeat_count),
                            "TRIAL_TIMEOUT_SEC": str(timeout)},
            }

            pids, cmdlines, logs = {}, {}, {}
            self._procs = {}
            self._stop_requested = False
            planner_spawn_wall = None

            for name in STAGES:
                script = os.path.join(root, STAGE_SCRIPT[name])
                # bash -lc 안의 exec → 기록한 PID 가 곧 스크립트이고, 스크립트가 다시
                # ros2 launch / isaac python.sh 로 exec 하므로 체인 전체에서 PID 가 유효하다.
                cmd = f"exec '{script}'"
                log_path = os.path.join(log_dir, f"{name}.log")
                handle = open(log_path, "wb")
                proc = subprocess.Popen(
                    ["bash", "-lc", cmd],
                    env=dict(base_env, **stage_env[name]),
                    cwd=root,
                    stdin=subprocess.DEVNULL,
                    stdout=handle,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                handle.close()
                self._procs[name] = proc
                pids[name] = proc.pid
                cmdlines[name] = STAGE_NEEDLES[name]
                logs[name] = os.path.relpath(log_path, BASE_DIR)
                if name == "planner":
                    planner_spawn_wall = time.time()

            self.run = {
                "run_id": run_id,
                "project": project_key,
                "project_title": spec["title"],
                "mode": "gui" if not headless else "headless",
                "orders": orders,
                "order_count": len(orders),
                "label": label_from_orders(orders),
                "is_prefix": self.is_prefix(orders),
                "repeat_count": repeat_count,
                "trial_timeout_sec": timeout,
                "rviz": bool(rviz),
                "started_at_wall": time.time(),
                # 진행률 산출의 근본 규칙: 이 시각보다 오래된 결과 파일은 전부 무시한다.
                # 5초 여유는 파일시스템 시계 오차와 spawn 지연 흡수용.
                "session_start_wall": (planner_spawn_wall or time.time()) - 5.0,
                "order_backup": self.order_file(project_key) + ".dashboard_orig",
                "pids": pids,
                "cmdlines": cmdlines,
                "logs": logs,
                "status": "running",
                "adopted": False,
            }
            self._persist()
            return self.run

    def _write_order_file(self, project_key, orders):
        path = self.order_file(project_key)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        backup = path + ".dashboard_orig"
        # 조건부 백업 — 이미 있으면 절대 덮어쓰지 않는다. 그래야 중간에 죽어도 진짜
        # 원본이 대시보드 생성물로 대체되지 않는다.
        if os.path.exists(path) and not os.path.exists(backup):
            shutil.copy2(path, backup)

        stamp = time.strftime("%Y-%m-%dT%H:%M:%S")
        body = f"# auto-generated by Capstone-Dashboard {stamp}\n" + "\n".join(orders) + "\n"
        _atomic_write(path, body)

        # 되읽어 검증 — 표기 오타(Pallet_Bin_ vs PalletBin_)나 인코딩 사고를 여기서 잡는다.
        with open(path, "r", encoding="utf-8") as handle:
            got = parse_order_file(handle.read())
        if got != list(orders):
            raise RunManagerError(
                f"주문 파일 검증 실패: 기대 {orders}, 실제 {got}", "order_write_failed"
            )

    def restore_order_file(self, project_key):
        with self.lock:
            if self.run and self.run.get("status") in ("running", "finishing"):
                raise RunManagerError("실행 중에는 원복할 수 없습니다.", "run_active", 409)
            path = self.order_file(project_key)
            backup = path + ".dashboard_orig"
            if not os.path.exists(backup):
                raise RunManagerError("백업이 없습니다.", "no_backup", 404)
            shutil.copy2(backup, path)
            with open(path, "r", encoding="utf-8") as handle:
                return parse_order_file(handle.read())

    # -- 중지 ---------------------------------------------------------------
    def _run_stop_script(self, project_key, wait=True):
        root = self.root(project_key)
        env_script = self.project(project_key)["env_script"]
        script = os.path.join(root, "stop_all.sh")
        if not os.path.exists(script):
            return
        # stop_all.sh 는 env 를 소스하지 않는다 → 그대로 띄우면 `ros2 daemon stop` 이
        # 조용히 실패한다. pkill 은 어차피 되지만 데몬 재기동이 빠지면 다음 실행에서
        # 낡은 discovery 상태가 남는다.
        cmd = f"source '{os.path.join(root, env_script)}' >/dev/null 2>&1; exec '{script}'"
        proc = subprocess.Popen(
            ["bash", "-lc", cmd], cwd=root,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        if wait:
            try:
                out, _ = proc.communicate(timeout=60)
                return (out or b"").decode("utf-8", "replace")
            except subprocess.TimeoutExpired:
                proc.kill()
        return ""

    def stop(self):
        with self.lock:
            if not self.run:
                raise RunManagerError("실행 중인 것이 없습니다.", "no_run", 409)
            self._stop_requested = True
            project_key = self.run["project"]
            out = self._run_stop_script(project_key, wait=True)

            deadline = time.time() + 10
            while time.time() < deadline:
                if not any(pid_alive(self.run["pids"].get(n), STAGE_NEEDLES.get(n))
                           for n in STAGES):
                    break
                time.sleep(0.5)

            # 살아남은 것은 프로세스 그룹째 정리. stop_all.sh 의 pkill 패턴을 피해간
            # 잔재(예: bash -lc 래퍼)가 여기서 걸린다.
            for name in STAGES:
                pid = self.run["pids"].get(name)
                if pid and pid_alive(pid, STAGE_NEEDLES.get(name)):
                    try:
                        os.killpg(os.getpgid(int(pid)), signal.SIGKILL)
                    except OSError:
                        pass

            self.run["status"] = "aborted"
            self.run["stopped_at_wall"] = time.time()
            self._persist()
            return out

    def clear(self):
        with self.lock:
            if self.run and self.run.get("status") in ("running", "finishing"):
                raise RunManagerError("실행 중에는 지울 수 없습니다.", "run_active", 409)
            self.run = None
            self._procs = {}
            self._persist()

    # -- 상태 ---------------------------------------------------------------
    def stage_liveness(self):
        if not self.run:
            return {}
        out = {}
        for name in STAGES:
            pid = self.run["pids"].get(name)
            proc = self._procs.get(name)
            if proc is not None:
                # 우리 자식이면 poll() 로 좀비까지 수거된다.
                alive = proc.poll() is None
                rc = proc.returncode
            else:
                alive = pid_alive(pid, STAGE_NEEDLES.get(name)
                                  or self.run["cmdlines"].get(name))
                rc = None
            out[name] = {"pid": pid, "alive": alive, "returncode": rc}
        return out

    def set_status(self, status):
        with self.lock:
            if self.run and self.run.get("status") != status:
                self.run["status"] = status
                self._persist()

    @property
    def stop_requested(self):
        return self._stop_requested


def _pgrep(pattern):
    try:
        return subprocess.run(["pgrep", "-f", pattern],
                              stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL).returncode == 0
    except OSError:
        return False


# Isaac 은 기동 경로에 따라 프로세스 이름이 전혀 다르다.
#   run_isaac.sh          -> ~/isaacsim/kit/kit            (Kit 바이너리)
#   run_isaac_headless.sh -> ~/isaacsim/python.sh 래퍼 + ~/isaacsim/kit/python/bin/python3
#                            (Kit 을 라이브러리로 in-process 로드 → kit/kit 프로세스가 없다)
# stop_all.sh 는 `pkill -f "isaacsim/kit/kit"` 하나만 쓰므로 **헤드리스/GUI 러너를 못 죽인다**.
# 그래서 여기서 네 패턴을 모두 본다.
ISAAC_PATTERNS = (
    "isaacsim/kit/kit",
    "isaacsim/python.sh",
    "isaacsim/kit/python/bin/python3",
    "run_isaac_headless.py",
)


def _ancestors(pid):
    """자기 자신과 조상 PID 집합. 진단용 셸의 명령줄에 패턴 문자열이 들어 있어
    스스로를 죽이는 사고를 막는다(실제로 겪었다)."""
    out, seen = set(), 0
    while pid and pid != 1 and seen < 40:
        out.add(pid)
        seen += 1
        try:
            with open(f"/proc/{pid}/stat", "r") as handle:
                pid = int(handle.read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return out


def isaac_pids():
    """지금 떠 있는 Isaac 프로세스. 기동 방식(GUI/headless)과 무관하게 찾는다."""
    safe = _ancestors(os.getpid())
    found = {}
    for pattern in ISAAC_PATTERNS:
        try:
            res = subprocess.run(["pgrep", "-f", pattern],
                                 capture_output=True, text=True)
        except OSError:
            continue
        for token in res.stdout.split():
            try:
                pid = int(token)
            except ValueError:
                continue
            if pid in safe:
                continue
            line = _cmdline(pid) or ""
            # pgrep -f 는 명령줄에 패턴이 든 **아무** 프로세스나 잡는다 — 진단 셸,
            # grep, 그리고 대시보드 자신까지. 다시 읽어 확인하고 걸러낸다.
            if pattern not in line:
                continue
            if "Capstone-Dashboard" in line or "pgrep" in line or "grep " in line:
                continue
            found[pid] = line
    return found


def _descendants(pids):
    """주어진 PID 들의 자손까지 모은 집합.

    프로세스 **그룹**을 죽이지 않는 이유: 사용자가 터미널에서 직접 띄운 Isaac 은
    그 터미널의 잡 그룹에 속할 수 있어, killpg 가 남의 셸까지 끌고 갈 수 있다.
    PID 를 하나씩 죽이되 자손을 놓치지 않도록 여기서 트리를 펼친다.
    """
    children = {}
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/stat", "r") as handle:
                ppid = int(handle.read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            continue
        children.setdefault(ppid, []).append(int(entry))

    out, stack = set(), list(pids)
    while stack:
        pid = stack.pop()
        if pid in out:
            continue
        out.add(pid)
        stack.extend(children.get(pid, ()))
    return out


def kill_isaac(timeout=6.0):
    """Isaac 만 종료한다(Nav2/플래너는 그대로 둔다).

    SIGTERM 으로 먼저 정리 기회를 준 뒤(리프트 브리지가 상태 파일을 flush 한다)
    남은 것만 SIGKILL 한다. 남겨두면 다음 실행에서 GPU/sim 컨텍스트가 충돌해
    segfault 가 난다 — 확실히 죽이는 쪽이 중요하다.
    """
    before = isaac_pids()
    safe = _ancestors(os.getpid())
    targets = _descendants(before.keys()) - safe

    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass

    deadline = time.time() + timeout
    while time.time() < deadline and isaac_pids():
        time.sleep(0.4)

    for pid in _descendants(isaac_pids().keys()) - safe:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    time.sleep(0.5)
    remaining = isaac_pids()
    return {"killed": sorted(set(before) - set(remaining)),
            "remaining": sorted(remaining),
            "before": {str(k): v for k, v in before.items()}}


def _log_contains(path, needle, tail_bytes=64 * 1024):
    try:
        size = os.path.getsize(path)
        with open(path, "rb") as handle:
            handle.seek(max(0, size - tail_bytes))
            return needle.encode() in handle.read()
    except OSError:
        return False
