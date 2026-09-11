#!/usr/bin/env python3
"""Capstone 실험 대시보드.

    python3 ~/Capstone-Dashboard/dashboard.py
    → http://127.0.0.1:8770

협업(v4_2)과 비협업(One_AMR) 실험을 브라우저에서 기동하고 감시한다.
ROS 를 소스하지 않으므로 아무 터미널에서나 띄워도 된다.
"""

import argparse
import json
import os
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

from monitor import Monitor            # noqa: E402
from reports import Reports            # noqa: E402
from runner import RunManager          # noqa: E402
from server import App, Server         # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=os.path.join(BASE_DIR, "config.json"))
    # 기본 127.0.0.1. /api/run/start 는 사실상 임의 워크로드 실행이고 인증이 없다 —
    # 원격에서 쓰려면 0.0.0.0 이 아니라 SSH 포트포워딩을 쓸 것.
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    args = parser.parse_args(argv)

    with open(args.config, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    host = args.host or config.get("host", "127.0.0.1")
    port = args.port or int(config.get("port", 8770))

    for key, spec in config["projects"].items():
        root = os.path.expanduser(spec["root"])
        mark = "OK " if os.path.isdir(root) else "없음"
        print(f"[dashboard] {mark} {key:7s} {spec['title']:5s} {root}")

    manager = RunManager(config)
    manager.adopt()          # 대시보드가 재시작돼도 진행 중이던 실행을 다시 붙잡는다
    if manager.run:
        print(f"[dashboard] 이전 실행 복구: {manager.run['run_id']} "
              f"({manager.run['status']})")
    if not os.environ.get("DISPLAY"):
        print("[dashboard] DISPLAY 없음 → GUI 실행 버튼은 비활성화됩니다.")

    app = App(config, manager, Monitor(config, manager), Reports(config))
    server = Server((host, port), app)
    print(f"[dashboard] http://{host}:{port}  (Ctrl-C 로 종료)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[dashboard] 종료합니다. 실행 중인 실험은 그대로 둡니다 "
              "(중지하려면 대시보드에서 중지 버튼 또는 stop_all.sh).")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
