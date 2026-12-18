"""FR-06。将插补序列逐步送到与窗口相同的 MuJoCo 核心。"""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from simos.kinematics import HOME_Q, LIMITS, fk
from simos.motion import movej, movel
from simos.simulation import DT, RobotSimulation


def test_joint_interpolation_duration_and_limits():
    target = HOME_Q + [45, 10, -5, 15, -10, 30]
    sim = RobotSimulation()
    for speed, seconds in ((90, 0.5), (45, 1.0)):
        sim.reset()
        last = HOME_Q
        for q in movej(HOME_Q, target, joint=speed):
            assert np.max(np.abs(q - last)) <= speed * DT + 1e-10
            sim.tick(q)
            last = q
        assert sim.data.time == pytest.approx(seconds)
        np.testing.assert_allclose(np.rad2deg(sim.data.qpos), target)
        np.testing.assert_allclose(
            sim.data.site("tool").xpos * 1000, fk(target)["tool"]["p"], atol=1e-8
        )
    assert not list(movej(target, target))
    with pytest.raises(ValueError, match="J6"):
        next(movej(HOME_Q, [0, 0, 0, 0, 0, 171]))


@pytest.mark.parametrize("v,w,seconds", [(100, 60, 1), (50, 60, 2), (200, 15, 2)])
def test_line_and_slerp(v, w, seconds):
    sim = RobotSimulation()
    start = fk(HOME_Q)["tool"]
    r0 = Rotation.from_matrix(start["R"])
    delta = [0.0, 0.0, -100.0]
    goal = {
        "p": np.add(start["p"], delta),
        "R": (r0 * Rotation.from_euler("z", 30, degrees=True)).as_matrix(),
    }
    last = HOME_Q
    for i, q in enumerate(movel(HOME_Q, goal, cartesian=v, angular=w), 1):
        assert np.max(np.abs(q - last)) <= 90 * DT + 1e-8
        last = q
        sim.tick(q)
        t = i * DT / seconds
        site = sim.data.site("tool")
        np.testing.assert_allclose(
            site.xpos * 1000, start["p"] + np.multiply(delta, t), atol=1e-6, rtol=0
        )
        expected = r0 * Rotation.from_euler("z", t * 30, degrees=True)
        np.testing.assert_allclose(
            site.xmat.reshape(3, 3), expected.as_matrix(), atol=1e-9, rtol=0
        )
    assert sim.data.time == pytest.approx(seconds)


def test_joint_rate_limited_rotation_and_no_op():
    target = fk(HOME_Q + [0, 0, 0, 0, 0, 30])["tool"]
    path = np.array([HOME_Q, *movel(HOME_Q, target, angular=120, joint=25)])
    assert np.max(np.abs(np.diff(path, axis=0))) <= 25 * DT + 1e-8
    np.testing.assert_allclose(path[-1], HOME_Q + [0, 0, 0, 0, 0, 30], atol=1e-8)
    assert not list(movel(HOME_Q, fk(HOME_Q)["tool"]))


def test_infeasible_path_stops_at_last_valid_state():
    sim = RobotSimulation()
    goal = {**fk(HOME_Q)["tool"], "p": [3000, 0, 0]}
    with pytest.raises(ValueError, match="不可达|不连续"):
        for q in movel(HOME_Q, goal):
            sim.tick(q)
    assert sim.data.time > 0
    q = np.rad2deg(sim.data.qpos)
    assert np.all((q >= LIMITS[:, 0]) & (q <= LIMITS[:, 1]))
    assert sim.data.site("tool").xpos[0] < 2


def test_invalid_speed():
    for bad in (0, -10, np.nan, np.inf):
        with pytest.raises(ValueError):
            next(movej(HOME_Q, HOME_Q, joint=bad))
        with pytest.raises(ValueError):
            next(movel(HOME_Q, fk(HOME_Q)["tool"], cartesian=bad))
