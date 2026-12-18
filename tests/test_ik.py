"""FR-04。测试比较工具位姿，允许对应不同的等价关节解。"""

from itertools import product
from math import atan2, degrees

import numpy as np
import pytest

from simos.kinematics import HOME_Q, LIMITS, fk, ik
from simos.simulation import RobotSimulation


def check_solution(pose, seed=None):
    q = ik(pose, seed=seed)
    assert q is not None, pose
    assert np.all((LIMITS[:, 0] <= q) & (q <= LIMITS[:, 1]))
    actual = fk(q)["tool"]
    np.testing.assert_allclose(actual["p"], pose["p"], atol=1e-5, rtol=0)
    np.testing.assert_allclose(actual["R"], pose["R"], atol=1e-8, rtol=0)
    return q


def test_random_mujoco_targets():
    sim = RobotSimulation()
    rng = np.random.default_rng(2026)
    for q in rng.uniform(*LIMITS.T, size=(100, 6)):
        sim.tick(q)
        tool = sim.data.site("tool")
        check_solution({"p": tool.xpos * 1000, "R": tool.xmat.reshape(3, 3)})


def test_all_limit_corners_and_seeded_solutions():
    for q in product(*LIMITS):
        pose = fk(q)["tool"]
        check_solution(pose)
        np.testing.assert_allclose(check_solution(pose, seed=q), q, atol=1e-7)


@pytest.mark.parametrize(
    "q",
    [
        [0, 0, 0, 0, 0, 0],
        [20, -60, -30, 170, 0, 160],
        [-20, -45, 10, -165, 0, -168],
        [25, -80, 14, -65, 0.00001, 83],
        [60, -40, -degrees(atan2(650, 100)), 5, 40, 80],
        [40, -90, -degrees(atan2(650, 100)), 175, 0, -158],
    ],
)
def test_singularities(q):
    pose = fk(q)["tool"]
    check_solution(pose)
    np.testing.assert_allclose(check_solution(pose, seed=q), q, atol=1e-5)


def test_home_and_unreachable():
    pose = {"p": [772.7602, 100, 931.3521], "R": np.diag([1, -1, -1])}
    np.testing.assert_allclose(check_solution(pose), HOME_Q, atol=1e-4)
    for pos in ([3000, 0, 0], [150, 0, 0], [150, 100, 20]):
        assert ik({**pose, "p": pos}) is None


def test_invalid_rotation_is_not_unreachable():
    with pytest.raises(ValueError):
        ik({"p": [0, 0, 0], "R": np.diag([1, 1, -1])})


def test_rounded_rotation_at_wrist_singularity():
    raw = fk([47, -6, 33, -16, 0, -28])["tool"]
    pose = {key: np.round(v, 4) for key, v in raw.items()}
    q = ik(pose)
    assert q is not None
    actual = fk(q)["tool"]
    assert np.linalg.norm(actual["p"] - pose["p"]) < 0.1
    assert np.linalg.norm(actual["R"] - pose["R"]) < 2e-4


def test_geometry_reachable_but_joints_out_of_range():
    # 机械臂完全伸展，正肩支要求 J1=180°，反肩支要求 J2=180°。
    reach = 700 + np.hypot(100, 650)
    assert ik({"p": [150 - reach, -100, 20], "R": np.diag([1, -1, -1])}) is None


@pytest.mark.parametrize(
    "q",
    [
        [94.05233469, 75.69409717, 98.66413512, 130.88749473, 0, -57.07054432],
        [-157.7229017, 116.15939997, -135.30864102, 16.66895933, 0, 11.70484449],
        [-70.5568097, 18.6636329, -81.3817921, 134.478204, 1e-7, 107.697526],
    ],
)
def test_rounded_rotations_near_workspace_boundary(q):
    pose = {k: np.round(v, 4) for k, v in fk(q)["tool"].items()}
    result = ik(pose)
    assert result is not None
    actual = fk(result)["tool"]
    assert np.linalg.norm(actual["p"] - pose["p"]) < 0.1
    assert np.linalg.norm(actual["R"] - pose["R"]) < 2e-4


def test_exact_out_of_reach_is_not_projected():
    # 精确旋转没有舍入不确定度，腕心超出最大臂展 0.01 mm 也不可达。
    x = 150 + 700 + np.hypot(100, 650) + 0.01
    assert ik({"p": [x, 100, 20], "R": np.diag([1, -1, -1])}) is None
