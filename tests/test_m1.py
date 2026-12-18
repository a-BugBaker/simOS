"""M1. 校验原题、纯 FK、MuJoCo 运动与故障时的状态。"""

import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
import pytest

from simos.demo import cycle
from simos.kinematics import fk
from simos.simulation import RobotSimulation


FILE = Path(__file__).resolve().parents[1] / "Task" / "robot_spec.json"
SPEC = json.loads(FILE.read_bytes())
HOME = np.array(SPEC["home_q"])
LOW, HIGH = np.array(SPEC["joint_limits"]).T


def test_original_spec_and_model():
    assert hashlib.sha256(FILE.read_bytes()).hexdigest() == (
        "54400828c1e5042e3ec89ac7003c27c3831614b460085d8b2266b599738bb268"
    )
    sim = RobotSimulation()
    assert sim.model.njnt == sim.model.nq == 6
    assert np.all(sim.model.jnt_type == mujoco.mjtJoint.mjJNT_HINGE)
    assert np.all(sim.model.jnt_limited)
    np.testing.assert_allclose(np.rad2deg(sim.model.jnt_range), SPEC["joint_limits"])
    np.testing.assert_allclose(np.rad2deg(sim.data.qpos), HOME)
    assert sim.model.opt.timestep == 0.01


def test_readme_home():
    result = fk(HOME)
    for name, z in (("flange", 1231.3521), ("tool", 931.3521)):
        np.testing.assert_allclose(
            result[name]["p"], [772.7602, 100, z], atol=5e-5, rtol=0
        )
        np.testing.assert_allclose(result[name]["R"], np.diag([1, -1, -1]), atol=1e-12)
    json.dumps(result, allow_nan=False)


def test_fk_matches_mujoco_sites():
    sim = RobotSimulation()
    random_q = np.random.default_rng(42).uniform(LOW, HIGH, (32, 6))
    for q in (HOME, LOW, HIGH, np.zeros(6), *random_q):
        sim.tick(q)
        result = fk(q)
        for name in ("flange", "tool"):
            site = sim.data.site(name)
            np.testing.assert_allclose(
                site.xpos * 1000, result[name]["p"], atol=1e-8, rtol=0
            )
            np.testing.assert_allclose(
                site.xmat.reshape(3, 3), result[name]["R"], atol=1e-12
            )
        flange, tool = sim.data.site("flange"), sim.data.site("tool")
        np.testing.assert_allclose(tool.xmat, flange.xmat, atol=1e-12)
        offset = flange.xmat.reshape(3, 3).T @ (tool.xpos - flange.xpos)
        np.testing.assert_allclose(offset, [0, 0, 0.3], atol=1e-12)


def test_reject_bad_commands_without_moving():
    sim = RobotSimulation()
    sim.tick(np.zeros(6))
    invalid = [[0] * 5, [np.nan] * 6, [np.inf] * 6]
    for i in range(6):
        for value in (LOW[i] - 0.01, HIGH[i] + 0.01):
            q = HOME.copy()
            q[i] = value
            invalid.append(q)
    for q in invalid:
        with pytest.raises(ValueError):
            sim.tick(q)
        with pytest.raises(ValueError):
            fk(q)
        np.testing.assert_array_equal(sim.data.qpos, np.zeros(6))
        assert sim.data.time == 0.01
    sim.reset()
    np.testing.assert_allclose(np.rad2deg(sim.data.qpos), HOME)
    assert sim.data.time == 0


def test_round_trip():
    sim = RobotSimulation()
    joints = [np.rad2deg(sim.data.qpos)]
    start = sim.data.site("tool").xpos.copy()
    excursion = 0.0
    for q in cycle():
        sim.tick(q)
        joints.append(np.rad2deg(sim.data.qpos))
        excursion = max(excursion, np.linalg.norm(sim.data.site("tool").xpos - start))
    joints = np.array(joints)
    assert sim.data.time == pytest.approx(4.0)
    assert len(joints) == 401
    assert np.all((joints >= LOW) & (joints <= HIGH))
    assert np.all(np.ptp(joints, axis=0) > 5)
    assert np.abs(np.diff(joints, axis=0)).max() < 1.0
    assert excursion > 0.3
    np.testing.assert_allclose(joints[-1], HOME, atol=1e-10)
    np.testing.assert_allclose(sim.data.site("tool").xpos, start, atol=1e-12)
