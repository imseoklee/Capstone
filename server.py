"""HTTP 레이어 — 표준 라이브러리 http.server 만 쓴다.

pip 의존성을 두지 않는 이유: 두 프로젝트 모두 venv 도 requirements.txt 도 없다.
Flask 를 쓰면 이 기계의 첫 pip 패키지가 되고, ROS 를 소스한 셸들이 그 venv 를
피해다녀야 한다. 부하는 사소하다 — 클라이언트 두엇이 1 Hz 로 작은 JSON 을 가져갈 뿐.
"""

import json
import mimetypes
import os
import posixpath
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

from runner import RunManagerError, STAGES, label_from_orders, isaac_pids

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(BASE_DIR, "static")
STATIC_TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css"}

MAX_LOG_BYTES = 256 * 1024
DEFAULT_LOG_BYTES = 64 * 1024

# 리포트에는 JS 도 외부 자원도 없다 → 이 CSP 는 정상 콘텐츠에 무해하고,
# 예상 밖의 것에는 하드 스톱이 된다.
REPORT_CSP = "default-src 'none'; style-src 'unsafe-inline'; img-src data:"


class Handler(BaseHTTPRequestHandler):
    server_version = "CapstoneDashboard/1.0"
    protocol_version = "HTTP/1.1"

    # 접근 로그를 죽인다 — 1 Hz 폴링이라 터미널이 도배된다.
    def log_message(self, fmt, *args):
        pass

    # -- 응답 helpers ---------------------------------------------------
    def _send(self, code, body, ctype, extra=None):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _json(self, data, code=200):
        self._send(code, json.dumps(data, ensure_ascii=False, default=str),
                   "application/json; charset=utf-8")

    def _error(self, message, code=400, reason="error"):
        self._json({"error": message, "reason": reason}, code)

    def _body(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = 0
        if not length:
            return {}
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except ValueError:
            return {}

    # -- 라우팅 ---------------------------------------------------------
    def do_GET(self):
        self._route("GET")

    def do_POST(self):
        self._route("POST")

    def _route(self, method):
        app = self.server.app
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query)

        def arg(name, default=None):
            return (query.get(name) or [default])[0]

        try:
            if method == "GET":
                if path in ("/", "/index.html"):
                    return self._static("index.html")
                if path.startswith("/static/"):
                    return self._static(path[len("/static/"):])
                if path == "/api/config":
                    return self._json(app.api_config())
                if path == "/api/state":
                    snap = app.monitor.snapshot()
                    # 실행 슬롯과 무관하게 Isaac 유무를 싣는다 — 대시보드 밖에서 띄운
                    # 잔재도 종료 버튼으로 정리할 수 있어야 한다.
                    found = isaac_pids()
                    snap["isaac"] = {"alive": bool(found), "pids": sorted(found)}
                    return self._json(snap)
                if path == "/api/logs":
                    return self._json(app.api_logs(
                        arg("stream", "planner"), int(arg("offset", "0") or 0),
                        min(int(arg("max", str(DEFAULT_LOG_BYTES)) or DEFAULT_LOG_BYTES),
                            MAX_LOG_BYTES)))
                if path == "/api/experiments":
                    return self._json(app.api_experiments(arg("project")))
                if path == "/api/experiments/summary":
                    return self._json(app.reports.summary_for(
                        app.check_project(arg("project")), arg("label", "")))
                if path == "/report/kpi":
                    return self._report(app.reports.kpi_path(
                        app.check_project(arg("project")), arg("label", "")))
                if path == "/report/detail":
                    return self._report(app.reports.report_path(
                        app.check_project(arg("project")), arg("label", "")))
                if path == "/report/compare":
                    return self._report(app.reports.compare_path(arg("label", "")))
                if path == "/api/compare/data":
                    return self._json_file(
                        app.reports.compare_path(arg("label", ""), "comparison.json"))

            elif method == "POST":
                body = self._body()
                if path == "/api/orders/preview":
                    return self._json(app.api_preview(body))
                if path == "/api/run/start":
                    return self._json(app.api_start(body), 201)
                if path == "/api/run/stop":
                    return self._json({"stopped": True, "output": app.manager.stop()})
                if path == "/api/run/clear":
                    app.manager.clear()
                    return self._json({"cleared": True})
                if path == "/api/isaac/kill":
                    return self._json(app.api_kill_isaac())
                if path == "/api/compare":
                    return self._json(app.reports.compare(
                        body.get("label", ""), body.get("solo_label") or None))
                if path == "/api/tools/report":
                    return self._json(app.reports.build_report(body.get("label", "")))
                if path == "/api/order/restore":
                    return self._json({"orders": app.manager.restore_order_file(
                        app.check_project(body.get("project")))})

            return self._error("없는 경로입니다.", 404, "not_found")

        except RunManagerError as exc:
            return self._error(str(exc), exc.status, exc.reason)
        except (ValueError, KeyError) as exc:
            return self._error(f"잘못된 요청: {exc}", 400, "bad_request")
        except Exception:
            traceback.print_exc()
            return self._error("서버 오류 (터미널의 트레이스백 확인)", 500, "server_error")

    # -- 정적 / 리포트 ---------------------------------------------------
    def _static(self, rel):
        rel = posixpath.normpath("/" + rel).lstrip("/")
        ext = os.path.splitext(rel)[1]
        if ext not in STATIC_TYPES:
            return self._error("허용되지 않는 파일 형식입니다.", 403, "forbidden")
        path = os.path.realpath(os.path.join(STATIC_DIR, rel))
        if not path.startswith(os.path.realpath(STATIC_DIR) + os.sep) \
                or not os.path.isfile(path):
            return self._error("파일 없음", 404, "not_found")
        with open(path, "rb") as handle:
            return self._send(200, handle.read(), STATIC_TYPES[ext] + "; charset=utf-8")

    def _report(self, path):
        if not path:
            return self._send(404, "<p>아직 결과가 없습니다.</p>",
                              "text/html; charset=utf-8")
        with open(path, "rb") as handle:
            return self._send(200, handle.read(), "text/html; charset=utf-8",
                              {"Content-Security-Policy": REPORT_CSP,
                               "X-Content-Type-Options": "nosniff"})

    def _json_file(self, path):
        if not path:
            return self._error("파일 없음", 404, "not_found")
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return self._json(json.load(handle))


class App:
    """라우팅과 도메인 로직 사이의 얇은 층."""

    def __init__(self, config, manager, monitor, reports):
        self.config = config
        self.manager = manager
        self.monitor = monitor
        self.reports = reports

    def check_project(self, key):
        if key not in self.config["projects"]:
            raise RunManagerError(f"알 수 없는 버전: {key}", "bad_project")
        return key

    # ------------------------------------------------------------------
    def api_config(self):
        projects = {
            key: {"title": spec["title"], "subtitle": spec.get("subtitle", ""),
                  "namespaces": spec["namespaces"], "root": os.path.expanduser(spec["root"])}
            for key, spec in self.config["projects"].items()
        }
        return {
            "projects": projects,
            "prefix_sequence": self.config["prefix_sequence"],
            "lines": self.config["lines"],
            "order_token": self.config["order_token"],
            "display_token": self.config["display_token"],
            "kpi_blocks": self.config["kpi_blocks"],
            "defaults": self.config["defaults"],
            # GUI 버튼은 DISPLAY 가 있어야 의미가 있다. 없는데 누르게 두면 3분 뒤
            # Isaac 이 실패한다 — 미리 잠그고 이유를 보여준다.
            "display_available": bool(os.environ.get("DISPLAY")),
        }

    def api_preview(self, body):
        orders = [str(o) for o in (body.get("orders") or [])]
        project = body.get("project") or "collab"
        label = label_from_orders(orders)
        existing = self.reports.experiments(self.check_project(project)).get(label)
        return {
            "orders": orders,
            "label": label,
            "is_prefix": self.manager.is_prefix(orders),
            "existing_trials": (existing or {}).get("trials", 0),
            "trial_timeout_sec": self.manager.estimate_timeout(len(orders)),
            "file_text": "\n".join(orders),
        }

    def api_start(self, body):
        return self.manager.start(
            self.check_project(body.get("project")),
            body.get("mode", "headless"),
            body.get("orders") or [],
            body.get("repeat_count") or self.config["defaults"]["repeat_count"],
            body.get("trial_timeout_sec"),
            bool(body.get("rviz")),
        )

    def api_kill_isaac(self):
        """Isaac 만 종료한다. Nav2/플래너는 건드리지 않는다 — 그 둘은 stop_all.sh
        (중지 버튼)가 담당한다."""
        from runner import kill_isaac
        result = kill_isaac()
        run = self.manager.run
        # Isaac 이 사라지면 그 실행은 더 진행될 수 없다. 상태를 정직하게 바꿔 둔다.
        if run and run.get("status") in ("running", "finishing") and result["killed"]:
            self.manager.set_status("orphaned")
        return result

    def api_experiments(self, project):
        if project:
            return {project: self.reports.experiments(self.check_project(project))}
        return {key: self.reports.experiments(key) for key in self.config["projects"]}

    # ------------------------------------------------------------------
    def _log_path(self, stream):
        run = self.manager.run
        if stream in STAGES:
            if not run:
                return None
            return os.path.join(BASE_DIR, run["logs"][stream])
        if not run:
            return None
        spec = self.config["projects"][run["project"]]
        root = os.path.expanduser(spec["root"])
        if stream == "bridge":
            return os.path.join(root, "isaac_lift_bridge_log")
        if stream == "result_log":
            if spec["result_layout"] == "flat":
                return os.path.join(root, "result", "result_log")
            return os.path.join(root, "result", spec["namespaces"][0], "result_log")
        if stream.startswith("robot:"):
            ns = stream.split(":", 1)[1]
            if ns not in spec["namespaces"]:
                return None
            return os.path.join(root, f"{ns}_log")
        return None

    def api_logs(self, stream, offset, limit):
        """바이트 오프셋 tail.

        SSE 대신 이 방식을 쓰는 이유:
          - 밀어줄 게 없다. 로그를 만드는 건 Isaac/Nav2/플래너이고 서버는 어차피 폴링한다.
          - http.server 는 연결당 스레드다. 스트림마다 연결을 열면 shutdown 이 막힌다.
          - 재개가 공짜다 (새로고침·절전·대시보드 재시작이 전부 이어진다).
          - truncate 를 감지할 수 있다 — 플래너는 기동 시 iw_hub_ros_log 를 리셋한다.
        """
        path = self._log_path(stream)
        if not path or not os.path.exists(path):
            return {"stream": stream, "data": "", "offset": offset,
                    "next_offset": offset, "size": 0, "missing": True}
        size = os.path.getsize(path)
        truncated = False
        if offset > size:          # 파일이 리셋됐다 → 클라이언트가 패널을 비운다
            offset, truncated = 0, True
        if size - offset > limit:  # 너무 뒤처졌다 → 끝쪽으로 건너뛴다
            offset, truncated = size - limit, True
        with open(path, "rb") as handle:
            handle.seek(offset)
            chunk = handle.read(limit)
        return {"stream": stream, "data": chunk.decode("utf-8", "replace"),
                "offset": offset, "next_offset": offset + len(chunk),
                "size": size, "truncated": truncated, "missing": False}


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, addr, app):
        super().__init__(addr, Handler)
        self.app = app
