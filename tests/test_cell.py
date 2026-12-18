"""FR-09/10。检查 MuJoCo 工件实际位置，禁止用脚本结束信号判定通过。"""

from pathlib import Path
import numpy as np
import pytest

from simos.cases import load_case
from simos.cell import Cell
from simos.kinematics import ik

CASE = load_case(Path(__file__).resolve().parents[1] / "examples/demo.json")


def attached():
    cell = Cell(CASE)
    io = cell.devices
    io.do_set(0, 1)
    for _ in range(100):
        cell.tick()
    io.do_set(0, 0)
    target = CASE.planes[0].pose
    cell.tick(ik(target))
    io.do_set(1, 1)
    cell.tick()
    assert io.di_get(1)
    return cell


def test_body_moves_and_release_requires_retreat():
    cell = attached()
    d = cell.devices
    p0 = cell.body_pose(0)[0]
    np.testing.assert_allclose(p0, CASE.planes[0].pose["p"], atol=1e-8)
    goal = CASE.place
    up = {**goal, "p": [-600, 300, 100]}
    cell.tick(ik(up))
    assert cell.body_pose(0)[0][2] > p0[2] + 90
    cell.tick(ik(goal))
    d.do_set(1, 0)
    for _ in range(25):
        cell.tick()
    assert not cell.results  # 放开但工具未退回
    for _ in range(10):
        cell.tick(ik(up))
    assert not cell.results  # 工具已离开但稳定时间不足
    for _ in range(12):
        cell.tick()
    assert [r["id"] for r in cell.results] == [0]
    assert not cell.success  # 一件不能证明三件完成
    np.testing.assert_allclose(cell.body_pose(0)[0], goal["p"], atol=1e-7)
    cell.reset()
    assert not cell.results and not cell.devices.held and cell.time == 0
    assert cell.body_pose(1)[0][2] < -1000


def test_wrong_drop_never_counts():
    cell = attached()
    cell.tick(ik({**CASE.place, "p": [-600, 300, 100]}))
    cell.tick(ik({**CASE.place, "p": [-590, 300, 0]}))
    cell.devices.do_set(1, 0)
    with pytest.raises(ValueError, match="放置偏差"):
        cell.tick()
    assert not cell.success and not cell.results


def test_without_lift_never_counts():
    cell = attached()
    cell.tick(ik(CASE.place))
    cell.devices.do_set(1, 0)
    with pytest.raises(ValueError, match="抬升"):
        cell.tick()
    assert not cell.success and not cell.results
