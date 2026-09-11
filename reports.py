"""조건별 결과 폴더 열거 + KPI HTML 서빙 + 후처리 CLI 호출.

kpi_report.html 은 인라인 CSS + 인라인 SVG 만 쓰는 self-contained 정적 파일이다
(JS 도 외부 자원도 없다). 그래서 그대로 서빙해도 되고, CSP 를 아주 좁게 걸어도
정상 콘텐츠에는 아무 영향이 없다.
"""

import glob
import json
import os
import re
import subprocess
import sys

LABEL_RE = re.compile(r"^[A-Za-z0-9_]{1,64}$")
RESULT_SUFFIX = "_Result"
TOOL_TIMEOUT = 180


def _trial_no(path):
    digits = "".join(ch for ch in os.path.basename(path) if ch.isdigit())
    return int(digits) if digits else 0


class Reports:
    def __init__(self, config):
        self.config = config

    def root(self, project):
        return os.path.expanduser(self.config["projects"][project]["root"])

    def result_dir(self, project):
        return os.path.join(self.root(project), "result")

    # ------------------------------------------------------------------
    def experiments(self, project):
        """result/<라벨>_Result 폴더 목록.

        `_` 로 시작하는 폴더는 뺀다 — _archive, _aborted_9order_G_0813_1704 처럼
        의도적으로 치워둔 것들이다.
        """
        spec = self.config["projects"][project]
        rdir = self.result_dir(project)
        out = {}
        for path in sorted(glob.glob(os.path.join(rdir, "*" + RESULT_SUFFIX))):
            name = os.path.basename(path)
            if name.startswith("_") or not os.path.isdir(path):
                continue
            label = name[: -len(RESULT_SUFFIX)]
            if not LABEL_RE.match(label):
                continue
            if spec["result_layout"] == "flat":
                trials = len(glob.glob(os.path.join(path, "trial_*.json")))
            else:
                # 네임스페이스마다 같은 회차의 파일이 하나씩 있다(한 회차에 두 로봇이
                # 모두 참여). 합계를 내면 회차 수가 2배로 부풀므로 최댓값을 쓴다.
                trials = max((len(glob.glob(os.path.join(path, ns, "trial_*.json")))
                              for ns in spec["namespaces"]), default=0)
            out[label] = {
                "label": label,
                "trials": trials,
                "sessions": len(glob.glob(os.path.join(path, "session_*"))),
                "has_kpi": os.path.exists(os.path.join(path, "kpi_report.html")),
                "has_report": os.path.exists(
                    os.path.join(rdir, f"{label}_Report", "index.html")),
                "mtime": os.path.getmtime(path),
            }
        return out

    # ------------------------------------------------------------------
    def kpi_path(self, project, label):
        """경로를 클라이언트에게서 받지 않는다.

        1) project 는 config 의 enum 키
        2) label 은 정규식 + **서버가 열거한 목록의 멤버** (sanitize 가 아니라 allowlist)
        3) realpath 가 result/ 하위인지 최종 확인 (심볼릭 링크 탈출 차단)
        """
        rdir = self.result_dir(project)
        if label == "__current__":
            path = os.path.join(rdir, "kpi_report.html")
        else:
            if not LABEL_RE.match(label or ""):
                return None
            if label not in self.experiments(project):
                return None
            path = os.path.join(rdir, f"{label}{RESULT_SUFFIX}", "kpi_report.html")
        return self._confine(path, rdir)

    def report_path(self, project, label):
        rdir = self.result_dir(project)
        if not LABEL_RE.match(label or "") or label not in self.experiments(project):
            return None
        return self._confine(os.path.join(rdir, f"{label}_Report", "index.html"), rdir)

    def compare_path(self, label, name="index.html"):
        project = self.config["tools_project"]
        rdir = self.result_dir(project)
        if not LABEL_RE.match(label or ""):
            return None
        return self._confine(os.path.join(rdir, f"compare_{label}", name), rdir)

    @staticmethod
    def _confine(path, base):
        real, base_real = os.path.realpath(path), os.path.realpath(base)
        if not real.startswith(base_real + os.sep):
            return None
        return real if os.path.isfile(real) else None

    # ------------------------------------------------------------------
    def summary_for(self, project, label):
        """조건 폴더의 회차 통계. session_*/summary.json 들을 합친다."""
        spec = self.config["projects"][project]
        rdir = self.result_dir(project)
        d = os.path.join(rdir, f"{label}{RESULT_SUFFIX}")
        if spec["result_layout"] == "flat":
            files = glob.glob(os.path.join(d, "trial_*.json"))
        else:
            files = glob.glob(os.path.join(d, spec["namespaces"][0], "trial_*.json"))
        times = []
        for path in sorted(files, key=_trial_no):
            try:
                with open(path, "r", encoding="utf-8", errors="replace") as handle:
                    data = json.load(handle)
            except (OSError, ValueError):
                continue
            # 협업/비협업의 KPI 기준을 맞춘다 — 둘 다 "첫 이동 → 작업 완료"(복귀 제외).
            value = (data.get("total_processing_time_sec")
                     or (data.get("durations") or {}).get("total_processing_time_sec"))
            if isinstance(value, (int, float)):
                times.append(float(value))
        mean = sum(times) / len(times) if times else None
        return {"label": label, "trials": len(files), "times": times, "mean_sec": mean,
                "clock": "sim_time"}

    # ------------------------------------------------------------------
    def _tool(self, script, args):
        """후처리 CLI 실행.

        이 스크립트들은 표준 라이브러리만 쓰고 ROS 가 필요 없다 — CAPSTONE_ROOT/
        amr_navigation 을 sys.path 에 넣고, One_AMR 쪽은 패키지 이름 충돌을 피해
        파일 경로로 직접 로드한다. 그래서 bash -lc 없이 그냥 python3 로 돌린다.
        """
        project = self.config["tools_project"]
        root = self.root(project)
        path = os.path.join(root, "amr_navigation", "scripts", script)
        if not os.path.exists(path):
            return {"ok": False, "error": f"스크립트 없음: {path}"}
        try:
            proc = subprocess.run(
                [sys.executable, path] + list(args),
                env=dict(os.environ, CAPSTONE_ROOT=root),
                cwd=root, capture_output=True, text=True, timeout=TOOL_TIMEOUT,
            )
        except subprocess.TimeoutExpired:
            return {"ok": False, "error": f"{TOOL_TIMEOUT}초 안에 끝나지 않았습니다."}
        except OSError as exc:
            return {"ok": False, "error": str(exc)}
        # returncode -9 는 stop_all.sh 의 `pkill -9 -f amr_navigation` 에 맞은 것이다.
        # 이 스크립트의 명령줄에 .../amr_navigation/scripts/... 가 들어 있어서 그렇다.
        if proc.returncode == -9:
            return {"ok": False, "returncode": -9,
                    "error": "중지 버튼(stop_all.sh)에 의해 종료되었습니다. 다시 실행하세요.",
                    "stdout": proc.stdout, "stderr": proc.stderr}
        return {"ok": proc.returncode == 0, "returncode": proc.returncode,
                "stdout": proc.stdout, "stderr": proc.stderr}

    def compare(self, label, solo_label=None):
        solo_root = self.root("solo")
        args = [label, "--one-amr-root", solo_root]
        if solo_label:
            args += ["--solo-label", solo_label]
        result = self._tool("compare_experiments.py", args)
        result["label"] = label
        # stdout 을 그대로 노출해야 한다 — '!! 비협업 회차 0개' 경고가 여기 찍히는데
        # 삼키면 비협업 열이 빈 채로 리포트가 정상 생성되어 알아채기 어렵다.
        return result

    def build_report(self, label):
        return self._tool("build_experiment_report.py", [label])
