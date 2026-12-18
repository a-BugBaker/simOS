"""FR-05。走实际 TCP 字节流，覆盖分帧、批量和同连接异常恢复。"""

import json
import socket
from threading import Thread

import numpy as np
import pytest

from simos.kinematics import HOME_Q, fk
from simos.protocol import EvaluationServer


@pytest.fixture
def connection():
    with EvaluationServer(("127.0.0.1", 0)) as server:
        thread = Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        try:
            with socket.create_connection(server.server_address, timeout=3) as sock:
                with sock.makefile("rb") as reader:
                    yield sock, reader
        finally:
            server.shutdown()
            thread.join(timeout=2)


def line(obj):
    return (json.dumps(obj, ensure_ascii=False) + "\n").encode("utf-8")


def test_split_and_batched_messages(connection):
    sock, reader = connection
    angles = [HOME_Q.tolist(), [0, 0, 0, 0, 0, 0]]
    request = line({"id": "测试α", "cmd": "fk", "qs": angles})
    point = request.index("测".encode()) + 1
    sock.sendall(request[:point])
    targets = [
        {"id": 7, "p": [772.7602, 100, 931.3521], "R": np.diag([1, -1, -1]).tolist()},
        {"id": "远", **fk(HOME_Q)["tool"], "p": [3000, 0, 0]},
        {"id": -2, **fk(angles[1])["tool"]},
    ]
    sock.sendall(request[point:] + line({"id": 2, "cmd": "ik", "targets": targets}))
    assert json.loads(reader.readline()) == {
        "id": "测试α",
        "results": [{"id": i, **fk(q)} for i, q in enumerate(angles)],
    }
    response = json.loads(reader.readline())
    assert response["id"] == 2
    first, second, third = response["results"]
    assert first["id"] == 7 and first["ok"] is True
    np.testing.assert_allclose(first["q"], HOME_Q, atol=1e-4)
    assert second == {"id": "远", "ok": False}
    assert third["id"] == -2 and third["ok"] is True
    np.testing.assert_allclose(fk(third["q"])["tool"]["p"], targets[2]["p"], atol=1e-6)


def test_invalid_then_recover(connection):
    sock, reader = connection
    invalid = [
        (None, b"broken\n"),
        (None, b"\xff\n"),
        (None, b"[]\n"),
        (1, line({"id": 1, "cmd": "movej"})),
        (2, line({"id": 2, "cmd": "fk", "qs": [[0]]})),
        (3, line({"id": 3, "cmd": "fk", "qs": [["0", 0, 0, 0, 0, 0]]})),
        (4, line({"id": 4, "cmd": "ik", "targets": [{"id": 42}]})),
        (
            5,
            line(
                {
                    "id": 5,
                    "cmd": "ik",
                    "targets": [{"id": 0, "p": [0, 0, 0], "R": [[0] * 3] * 3}],
                }
            ),
        ),
        (6, line({"id": 6, "cmd": "fk", "qs": [[0, 0, 0, 0, 0, 171]]})),
    ]
    for req_id, wire in invalid:
        sock.sendall(wire)
        err = json.loads(reader.readline())
        assert err["id"] == req_id and err["error"]
    sock.sendall(line({"id": "恢复", "cmd": "fk", "qs": [HOME_Q.tolist()]}))
    assert json.loads(reader.readline()) == {
        "id": "恢复",
        "results": [{"id": 0, **fk(HOME_Q)}],
    }
