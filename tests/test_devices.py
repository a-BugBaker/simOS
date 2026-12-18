"""FR-08/09。改变单个信号或位姿，确认设备不接受错误抓取。"""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from simos.cases import load_case
from simos.devices import Devices

CASE = load_case(Path(__file__).resolve().parents[1] / "examples/demo.json")
PART = CASE.planes[0]
P = np.array(PART.pose["p"], float)
R = np.array(PART.pose["R"])


def ready():
    d = Devices(CASE)
    d.do_set(0, 1)
    for step in range(1, 101):
        d.step(step / 100, P, R)
    assert d.di_get(0) and not d.di_get(2)
    np.testing.assert_allclose(d.parts[0].p, P)
    return d


def test_sensor_requires_travel_and_full_stop():
    d = Devices(replace(CASE, planes=(replace(PART, t=1.5),)))
    d.do_set(0, 1)
    d.do_set(1, 1)
    d.step(1.49, P, R)
    assert d.parts[0].state == "pending" and not d.di_get(0) and not d.di_get(1)
    d.step(1.5, P, R)
    assert d.parts[0].state == "belt" and d.parts[0].p[1] < P[1]
    assert not d.di_get(0) and not d.di_get(1)
    d = ready()
    d.do_set(1, 1)
    d.step(1.01, P, R)
    assert not d.di_get(1) and d.held is None
    d.do_set(0, 0)
    d.step(1.02, P, R)
    assert d.di_get(2) and not d.di_get(1)  # 提前开吸不能自动补抓


@pytest.mark.parametrize(
    "dx,angle,ok", [(0, 0, True), (1, 1, True), (10, 0, False), (0, 3, False)]
)
def test_attachment_and_actual_release(dx, angle, ok):
    d = ready()
    d.do_set(0, 0)
    tool = P + [dx, 0, 0]
    rot = R @ Rotation.from_euler("z", angle, degrees=True).as_matrix()
    d.step(1.01, tool, rot)
    d.do_set(1, 1)
    d.step(1.02, tool, rot)
    assert d.di_get(1) == ok
    assert (d.held is not None) == ok
    part = d.parts[0]
    np.testing.assert_allclose(part.p, P, atol=1e-9)
    d.step(1.03, tool + [0, 0, 100], rot)
    np.testing.assert_allclose(part.p, P + [0, 0, 100 * int(ok)], atol=1e-9)
    if ok:
        d.do_set(1, 0)
        d.step(1.04, tool + [20, 0, 100], rot)
        d.step(1.05, tool + [20, 0, 200], rot)
        assert d.held is None and not d.di_get(1)
        np.testing.assert_allclose(part.p, P + [20, 0, 100], atol=1e-9)
        np.testing.assert_allclose(part.R, R, atol=1e-9)


def test_no_belt_no_pick_and_io_boundaries():
    d = Devices(CASE)
    d.do_set(1, 1)
    d.step(1.0, P, R)
    assert not d.di_get(0) and not d.di_get(1)
    assert d.di_get(2) and d.do_get(1)
    assert len(d.di) == len(d.do) == 8
    for i in (-1, 8):
        with pytest.raises(ValueError):
            d.do_set(i, 1)
        with pytest.raises(ValueError):
            d.di_get(i)
