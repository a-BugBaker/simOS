"""只读 FK/IK 评测端口。独立于控制脚本和 MuJoCo，按 UTF-8 换行分帧。"""

import json
import socketserver

from .kinematics import fk, ik


def _numbers(values):
    if not isinstance(values, list) or any(type(x) not in (int, float) for x in values):
        raise ValueError("需要 JSON 数字数组")
    return values


def _solve(target):
    if not isinstance(target, dict) or "id" not in target:
        raise ValueError("每个 targets 元素必须包含 id")
    _numbers(target["p"])
    if not isinstance(target["R"], list):
        raise ValueError("R 必须为 3×3 矩阵")
    for row in target["R"]:
        _numbers(row)
    q = ik(target)
    if q is None:
        return {"id": target["id"], "ok": False}
    return {"id": target["id"], "ok": True, "q": q}


def _results(request):
    cmd = request["cmd"]
    if cmd == "fk":
        if not isinstance(request["qs"], list):
            raise ValueError("qs 必须为数组")
        return [{"id": i, **fk(_numbers(q))} for i, q in enumerate(request["qs"])]
    if cmd == "ik":
        if not isinstance(request["targets"], list):
            raise ValueError("targets 必须为数组")
        return [_solve(target) for target in request["targets"]]
    raise ValueError("未知命令，仅支持 fk 和 ik")


def reply_line(line: bytes) -> bytes:
    request_id = None
    try:
        request = json.loads(line.decode("utf-8"))
        if not isinstance(request, dict) or "id" not in request:
            raise ValueError("请求必须是带 id 的 JSON 对象")
        json.dumps(request["id"], allow_nan=False)
        request_id = request["id"]
        result = {"id": request_id, "results": _results(request)}
        response = json.dumps(result, allow_nan=False, separators=(",", ":"))
    except (KeyError, ValueError, TypeError, OverflowError, RecursionError) as exc:
        message = f"缺少字段 {exc}" if isinstance(exc, KeyError) else str(exc)
        response = json.dumps({"id": request_id, "error": message})
    return (response + "\n").encode("utf-8")


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            for line in self.rfile:
                self.wfile.write(reply_line(line))
        except ConnectionError:
            return


class EvaluationServer(socketserver.ThreadingTCPServer):
    daemon_threads = True

    def __init__(self, address):
        super().__init__(address, _Handler)


def serve(port=9000):
    with EvaluationServer(("127.0.0.1", port)) as server:
        host, bound_port = server.server_address
        print(
            f"FK/IK TCP  {host}:{bound_port}  UTF-8 JSON Lines  Ctrl+C 退出", flush=True
        )
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
