"""FR-07～11。上位机经 TCP 给内置脚本下发任务，独立核对每一帧。"""

from dataclasses import replace
from pathlib import Path
import numpy as np
import pytest

from simos.cases import load_case
from simos.cell import Cell
from simos.job import case_request, run_job

CASE = load_case(Path(__file__).resolve().parents[1] / "examples/demo.json")


def test_tcp_three_parts_actual_motion():
    cell = Cell(CASE)
    lifted = set()
    picked = []
    released = {}
    last_travel = 0
    last_held = None
    runs = 0
    moving = False

    def inspect(current):
        nonlocal last_travel, last_held, runs, moving
        d = current.devices
        delta = d.travel - last_travel
        if delta:
            assert d.do_get(0) and not d.di_get(2)
            if not moving:
                runs += 1
        moving = delta > 0
        last_travel = d.travel
        assert sum(part.state == "held" for part in d.parts) <= 1
        assert d.di_get(1) == (d.held is not None)
        for i, part in enumerate(d.parts):
            p, R = current.body_pose(i)
            if current.time < part.spec.t:
                assert p[2] < -1000 and part.state == "pending"
            else:
                assert part.state != "pending"
            if part.state == "held":
                assert d.do_get(1) and not d.do_get(0) and d.di_get(2) and delta == 0
                if last_held != i:
                    picked.append(i)
                    assert current.time >= part.spec.t
                    np.testing.assert_allclose(p, part.spec.pose["p"], atol=1e-6)
                if p[2] - part.spec.pose["p"][2] > 80:
                    lifted.add(i)
            if part.state == "released" and p[2] > -1000:
                if i not in released:
                    released[i] = current.time
                np.testing.assert_allclose(p, CASE.place["p"], atol=1e-6)
                np.testing.assert_allclose(R, CASE.place["R"], atol=1e-7)
        last_held = next(
            (i for i, part in enumerate(d.parts) if part.state == "held"), None
        )

    reply = run_job(cell, port=0, observe=inspect)
    assert reply["ok"], reply
    assert cell.success and picked == [0, 1, 2] and runs == 3
    assert lifted == {0, 1, 2} and len(released) == 3
    assert len(cell.results) == 3
    for i, item in enumerate(cell.results):
        assert item["verified"] >= released[i] + 0.2
    assert cell.devices.held is None and not any(cell.devices.do)


@pytest.mark.parametrize(
    "fault,expected",
    [
        ("pick", "反馈超时"),
        ("place", "放置偏差"),
        ("skip", "未全部通过"),
        ("far", "不可达"),
    ],
)
def test_bad_control_message_cannot_pass(fault, expected):
    cell = Cell(CASE)
    command = case_request(CASE)
    if fault == "pick":
        command["planes"][0]["pick"]["p"][0] += 10
    elif fault == "place":
        command["place"]["p"][0] += 10
    elif fault == "skip":
        command["planes"] = []
    else:
        command["planes"][0]["above"]["p"][0] = 3000
    reply = run_job(cell, port=0, message=command)
    assert not reply["ok"] and expected in reply["error"], reply
    assert not cell.success and not cell.results
    assert not cell.devices.do_get(0)


def test_delayed_and_tied_times():
    case = replace(CASE, planes=tuple(replace(p, t=1.25) for p in CASE.planes[:2]))
    cell = Cell(case)
    assert run_job(cell, port=0)["ok"]
    assert [r["id"] for r in cell.results] == [0, 1]
    assert cell.results[0]["picked"] >= 1.25


def test_partial_batch_is_not_success():
    cell = Cell(CASE)
    command = case_request(CASE)
    command["planes"] = command["planes"][:1]
    reply = run_job(cell, port=0, message=command)
    assert len(cell.results) == 1
    assert not reply["ok"] and not cell.success


def test_failed_grab_disables_empty_cup():
    cell = Cell(CASE)
    command = case_request(CASE)
    command["planes"][0]["pick"]["p"][0] += 10
    response = run_job(cell, port=0, message=command)
    assert not response["ok"]
    assert not any(cell.devices.do)
