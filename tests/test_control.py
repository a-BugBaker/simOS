"""FR-07。通过真实回环 TCP 将相同指令交给运行和停止的脚本。"""

import json
from pathlib import Path
import socket

import numpy as np
import pytest

from simos.cell import Cell
from simos.cases import load_case
from simos.control import listen
from simos.runtime import Script

CASE = load_case(Path(__file__).resolve().parents[1] / "examples/demo.json")
MOVE = {"id": "J1", "cmd": "movej", "q": [25, -90, -10, 0, 100, 0]}


def wire(obj):
    return (json.dumps(obj) + "\n").encode()


def test_same_tcp_command_with_and_without_receiver():
    cell = Cell(CASE)
    script = Script(cell)
    original = cell.q
    with (
        listen(script.inbox, 0) as address,
        socket.create_connection(address, timeout=3) as sock,
        sock.makefile("rb") as reader,
    ):
        script.start()
        script.stop()
        sock.sendall(wire(MOVE))
        assert json.loads(reader.readline())["ok"] is False
        for _ in range(5):
            script.tick()
        np.testing.assert_array_equal(cell.q, original)
        script.start()
        script.tick()
        np.testing.assert_array_equal(cell.q, original)
        sock.sendall(wire(MOVE))
        assert script.inbox.arrived.wait(2)
        np.testing.assert_array_equal(cell.q, original)
        for _ in range(100):
            script.tick()
        assert json.loads(reader.readline()) == {"id": "J1", "ok": True}
        np.testing.assert_allclose(cell.q, MOVE["q"])


@pytest.mark.parametrize(
    "request_body",
    [
        dict(MOVE, q=[500, 0, 0, 0, 0, 0]),
        dict(MOVE, cmd="tick"),
        dict(MOVE, cmd="unknown"),
    ],
)
def test_bad_request_does_not_move(request_body):
    cell = Cell(CASE)
    original = cell.q
    script = Script(cell)
    script.start()
    response = script.inbox.submit(request_body)
    for _ in range(5):
        script.tick()
    assert response.result(timeout=1)["error"]
    np.testing.assert_array_equal(cell.q, original)


def test_stop_interrupts_motion_and_does_not_replay():
    cell = Cell(CASE)
    script = Script(cell)
    script.start()
    response = script.inbox.submit(MOVE)
    for _ in range(5):
        script.tick()
    assert 0 < cell.q[0] < 25
    script.stop()
    assert response.result(timeout=1)["ok"] is False
    frozen = cell.q
    script.start()
    for _ in range(50):
        script.tick()
    np.testing.assert_array_equal(cell.q, frozen)


def test_no_arbitrary_execution():
    script = Script(Cell(CASE), source="msg = recv()\n__import__('os')")
    script.start()
    response = script.inbox.submit(MOVE)
    script.tick()
    assert not response.result(timeout=1)["ok"]
    assert "2" in script.error


def test_stop_while_carrying_keeps_attachment():
    from simos.job import case_request

    cell = Cell(CASE)
    script = Script(cell)
    script.start()
    response = script.inbox.submit(case_request(CASE))
    for _ in range(300):
        script.tick()
        if cell.devices.held is not None:
            break
    assert cell.devices.held is not None
    script.stop()
    assert not response.result(timeout=1)["ok"]
    assert script.error and not cell.devices.do_get(0)
    assert cell.devices.do_get(1) and cell.devices.di_get(1)
    assert not cell.success
