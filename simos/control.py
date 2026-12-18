"""控制端只能投递一条请求。处理线程没有仿真模型、关节或设备的引用。"""

from concurrent.futures import Future
from contextlib import contextmanager
import json
import socketserver
from threading import Thread, Event, Lock


class Inbox:
    def __init__(self):
        self.arrived = Event()
        self._lock = Lock()
        self._open = False
        self._request = None

    def open(self):
        with self._lock:
            self._open = True
            self.arrived.clear()

    def submit(self, message):
        future = Future()
        with self._lock:
            if not self._open or self._request is not None:
                future.set_result(
                    {"id": message["id"], "ok": False, "error": "接收脚本已停止或忙碌"}
                )
            else:
                self._request = (message, future)
                self.arrived.set()
        return future

    def recv(self):
        with self._lock:
            if self._request is None:
                return None
            return self._request[0]

    def finish(self, error=None):
        with self._lock:
            self._open = False
            if self._request is not None:
                message, future = self._request
                response = {"id": message["id"], "ok": error is None}
                if error is not None:
                    response["error"] = error
                self._request = None
                future.set_result(response)


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            for line in self.rfile:
                msg = None
                try:
                    msg = json.loads(line.decode("utf-8"))
                    if (
                        not isinstance(msg, dict)
                        or "id" not in msg
                        or not isinstance(msg.get("cmd"), str)
                    ):
                        raise ValueError("控制请求需要 id 和 cmd")
                    json.dumps(msg, allow_nan=False)
                    response = self.server.inbox.submit(msg).result()
                except (ValueError, RecursionError) as exc:
                    response = {
                        "id": msg.get("id") if isinstance(msg, dict) else None,
                        "ok": False,
                        "error": str(exc),
                    }
                self.wfile.write((json.dumps(response) + "\n").encode("utf-8"))
        except ConnectionError:
            return


@contextmanager
def listen(inbox, port=9001):
    with socketserver.ThreadingTCPServer(("127.0.0.1", port), _Handler) as server:
        server.inbox = inbox
        server.daemon_threads = True
        worker = Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        worker.start()
        try:
            yield server.server_address
        finally:
            server.shutdown()
            inbox.finish("控制服务已关闭")
            worker.join()
