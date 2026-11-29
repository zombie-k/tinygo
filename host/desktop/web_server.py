#!/usr/bin/env python3
"""
host/desktop/web_server.py — 可选本地 Web 仪表盘后端（零外部依赖，复用 ground_station.py）

与 Python 原生上位机 dashboard_py.py 共享同一套 GroundStation 引擎：
  - GET  /            托管单文件深色 Web 仪表盘 host/desktop/web_ui.html
  - GET  /api/state   返回完整遥测、历史曲线、日志与自动调参状态 JSON
  - GET  /api/events  SSE 实时推送（10Hz）
  - POST /api/cmd     执行连接、Link+Arm、急停、驾驶、舵机、PID、Auto-Tune 等动作
  - GET  /api/export/go   返回可粘贴到 config.go 的 SpeedConfig 代码块

用法：
  python3 host/desktop/web_server.py --demo --port 8088
  python3 host/desktop/web_server.py --serial /dev/rfcomm0 --baud 115200 --port 8088
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Dict

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground_station import GroundStation  # noqa: E402

UI_HTML_PATH = Path(__file__).resolve().parent / "web_ui.html"


def make_handler(gs: GroundStation):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args) -> None:
            return

        def _send_json(self, obj: Dict, status: int = 200) -> None:
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self) -> None:
            self.send_response(HTTPStatus.NO_CONTENT)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                if UI_HTML_PATH.exists():
                    data = UI_HTML_PATH.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                self.send_error(404, "web_ui.html not found")
                return

            if self.path == "/api/state":
                self._send_json(gs.snapshot())
                return

            if self.path == "/api/export/go":
                self._send_json({"ok": True, "code": gs.build_go_config_snippet()})
                return

            if self.path == "/api/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        payload = json.dumps(gs.snapshot(), ensure_ascii=False)
                        self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                        self.wfile.flush()
                        time.sleep(0.1)
                except Exception:
                    return

            self.send_error(404)

        def do_POST(self) -> None:
            if self.path != "/api/cmd":
                self.send_error(404)
                return
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                req = json.loads(raw.decode("utf-8"))
                action = req.get("action", "")
                if action == "connect_demo":
                    gs.connect_demo()
                elif action == "connect_serial":
                    gs.connect_serial(str(req["port"]), int(req.get("baud", 115200)))
                elif action == "disconnect":
                    gs.disconnect()
                elif action == "link_arm":
                    gs.enter_link_and_arm()
                elif action == "stop":
                    gs.emergency_stop()
                elif action == "mode":
                    gs.set_mode(int(req["mode"]))
                elif action == "ready":
                    gs.set_ready(bool(req["armed"]))
                elif action == "drive":
                    gs.set_drive_target(int(req["throttle"]), int(req["turn"]))
                elif action == "level":
                    gs.set_level(int(req["level"]))
                elif action == "steer":
                    gs.set_steering_angle(int(req["angle"]))
                elif action == "sonar":
                    gs.set_sonar_angle(int(req["angle"]))
                elif action == "line_pid":
                    gs.set_line_pid(int(req["kp"]), int(req["ki"]), int(req["kd"]))
                elif action == "heading_pi":
                    gs.set_heading_pi(int(req["kp"]), int(req["ki"]), int(req.get("deadband", 100)))
                elif action == "speed_pid":
                    gs.set_speed_pid(int(req["kp"]), int(req["ki"]), int(req["kd"]))
                elif action == "max_pulses":
                    gs.set_max_pulses(int(req["left"]), int(req["right"]))
                elif action == "closed_loop":
                    gs.set_closed_loop(bool(req["enabled"]))
                elif action == "reset_yaw":
                    gs.reset_yaw()
                elif action == "ping":
                    gs.ping()
                elif action == "autotune":
                    gs.start_autotune()
                elif action == "apply_autotune":
                    gs.apply_autotune_to_firmware()
                else:
                    self._send_json({"ok": False, "error": f"unknown action: {action}"}, 400)
                    return
                self._send_json({"ok": True})
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)}, 400)

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description="TinyGo STM32 可选本地 Web 上位机服务")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8088)
    ap.add_argument("--demo", action="store_true", help="启动即进入离线 Demo 模式")
    ap.add_argument("--serial", default="", help="启动即连接串口（如 /dev/rfcomm0）")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    gs = GroundStation()
    if args.serial:
        gs.connect_serial(args.serial, args.baud)
    elif args.demo:
        gs.connect_demo()

    srv = ThreadingHTTPServer((args.host, args.port), make_handler(gs))
    print(f"TinyGo Web Ground Station running at http://{args.host}:{args.port}/")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        gs.close()


if __name__ == "__main__":
    main()
