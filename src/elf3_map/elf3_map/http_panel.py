"""仅在本机监听的操作端，网页和 ROS 通过有界邮箱通信。"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread, Lock
import json


class Panel:
    def __init__(self, html, port):
        self.state = {}
        self.lock = Lock()
        self.actions = []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(h):
                if not h.local():
                    h.send_error(403)
                    return
                if h.path == "/":
                    data, mime = html, "text/html; charset=utf-8"
                elif h.path == "/state":
                    with self.lock:
                        data = json.dumps(
                            self.state, ensure_ascii=False, allow_nan=False
                        ).encode()
                    mime = "application/json; charset=utf-8"
                else:
                    h.send_error(404)
                    return
                h.send_response(200)
                h.send_header("Content-Type", mime)
                h.send_header("Content-Length", str(len(data)))
                h.send_header("Cache-Control", "no-store")
                h.end_headers()
                h.wfile.write(data)

            def local(h):
                return h.headers.get("Host") in {
                    f"127.0.0.1:{h.server.server_port}",
                    f"localhost:{h.server.server_port}",
                }

            def do_POST(h):
                action = h.path.removeprefix("/actions/")
                if (
                    not h.local()
                    or h.headers.get("Origin") != "http://" + h.headers["Host"]
                    or h.headers.get("X-Elf3-Panel") != "1"
                ):
                    h.send_error(403)
                    return
                if action not in ("manual", "estop", "reset", "resume", "save"):
                    h.send_error(404)
                    return
                with self.lock:
                    if len(self.actions) >= 16 and action not in ("estop", "manual"):
                        h.send_error(429)
                        return
                    # 同一轮收到的停止请求优先，避免被同批恢复请求覆盖。
                    if action in ("estop", "manual"):
                        self.actions = [
                            a for a in self.actions if a in ("estop", "manual")
                        ]
                    if action not in self.actions:
                        self.actions.append(action)
                h.send_response(202)
                h.end_headers()

            def log_message(h, fmt, *args):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        Thread(target=self.server.serve_forever, daemon=True).start()

    def consume(self):
        with self.lock:
            actions, self.actions = self.actions, []
        if "estop" in actions:
            return ["estop"]
        if "manual" in actions:
            return ["manual"]
        return actions

    def close(self):
        self.server.shutdown()
        self.server.server_close()
