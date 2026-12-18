"""窗口和无窗共享 M1 模型校验与 M2 插补演示。"""

from itertools import islice
from math import cos, pi
from time import perf_counter, sleep

import numpy as np

from .kinematics import HOME_Q, fk, ik
from .simulation import DT, RobotSimulation


TURN_Q = np.array([35, -51, -18, -32, 68, -54])
STEPS = round(4.0 / DT)


def cycle():
    """半余弦往返，起点已由 reset 设置。"""
    for step in range(1, STEPS + 1):
        weight = (1.0 - cos(2.0 * pi * step / STEPS)) / 2.0
        yield HOME_Q + weight * (TURN_Q - HOME_Q)


def _verify(sim, q):
    """比较独立的 MJCF 和 Craig FK 结果，位置单位 mm，姿态单位度。"""
    pos_err = angle_err = 0.0
    for name, expected in fk(q).items():
        site = sim.data.site(name)
        pos_err = max(pos_err, np.linalg.norm(site.xpos * 1000 - expected["p"]))
        delta = site.xmat.reshape(3, 3).T @ expected["R"]
        angle = np.rad2deg(np.arccos(np.clip((np.trace(delta) - 1) / 2, -1, 1)))
        angle_err = max(angle_err, angle)
    if pos_err > 0.1 or angle_err > 0.05:
        raise RuntimeError(
            f"FK 校验失败，位置误差 {pos_err:g} mm，姿态误差 {angle_err:g}°"
        )
    return pos_err, angle_err


def _report(sim, label):
    p = sim.data.site("tool").xpos * 1000
    print(f"{sim.data.time:6.2f} s  {label}  工具中心 (mm)  {p.round(4)}", flush=True)


def _segments(sim, motion):
    if not motion:
        path = cycle()
        yield "折返", islice(path, STEPS // 2)
        yield "返回 Home", path
        return

    from scipy.spatial.transform import Rotation
    from .motion import movej, movel

    # 在第一个示例抓取点上方接近，直线下降时同时绕基座 Z 轴旋转 30°。
    above = {"p": [900, 0, 300], "R": np.diag([1, -1, -1])}
    goal = {
        "p": [900, 0, 0],
        "R": Rotation.from_euler("ZYX", [30, 0, 180], degrees=True).as_matrix(),
    }
    approach = ik(above)
    if approach is None:
        raise ValueError("演示接近点不可达")
    yield "movej 接近", movej(HOME_Q, approach)
    yield "movel 下降", movel(np.rad2deg(sim.data.qpos), goal)
    yield "movel 抬升", movel(np.rad2deg(sim.data.qpos), above)
    yield "movej 返回 Home", movej(np.rad2deg(sim.data.qpos), HOME_Q)


def run_cycle(sim, viewer=None, *, motion=False):
    _report(sim, "Home")
    max_pos, max_angle = _verify(sim, HOME_Q)
    steps = 0
    for label, path in _segments(sim, motion):
        start = perf_counter()
        for step, q in enumerate(path, start=1):
            if viewer is not None and not viewer.is_running():
                return False
            sim.tick(q)
            steps += 1
            pos_err, angle_err = _verify(sim, q)
            max_pos, max_angle = max(max_pos, pos_err), max(max_angle, angle_err)
            if viewer is not None:
                sleep(max(0.0, start + DT * step - perf_counter()))
                viewer.sync()
        _report(sim, label)
    print(
        f"{steps} 步  法兰与工具最大误差  {max_pos:.3g} mm / {max_angle:.3g}°",
        flush=True,
    )
    return True


def run(headless=False, once=False, motion=False):
    sim = RobotSimulation()
    if headless:
        run_cycle(sim, motion=motion)
        return

    import mujoco.viewer

    with mujoco.viewer.launch_passive(
        sim.model, sim.data, show_left_ui=False, show_right_ui=False
    ) as viewer:
        viewer.sync()
        while viewer.is_running():
            if not run_cycle(sim, viewer, motion=motion) or once:
                break
