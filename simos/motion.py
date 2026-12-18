"""固定步长的运动指令。仅生成下一步关节目标，调用方控制 tick 和停止。"""

from math import ceil, degrees, isfinite

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import checked_pose, checked_q, fk, ik
from .simulation import DT


def _check_speeds(*speeds):
    if not all(isfinite(s) and s > 0 for s in speeds):
        raise ValueError("速度必须为有限正数")


def _steps(duration):
    # 避免整步时长因浮点舍入多出一帧。
    return max(1, ceil(duration / DT - 1e-10))


def movej(start_q, target_q, *, joint=90.0):
    """各轴同时到达，最快关节不超过 joint 度/秒。"""
    _check_speeds(joint)
    start = checked_q(start_q).copy()
    target = checked_q(target_q).copy()
    delta = target - start
    if not np.any(delta):
        return
    count = _steps(np.max(np.abs(delta)) / joint)
    for i in range(1, count):
        yield start + delta * (i / count)
    yield target


def movel(start_q, pose, *, cartesian=200.0, angular=120.0, joint=90.0):
    """工具中心直线运动。沿最短旋转弧 SLERP，超出关节速度时细分路径。"""
    _check_speeds(cartesian, angular, joint)
    previous = checked_q(start_q).copy()
    start = fk(previous)["tool"]
    p0 = np.asarray(start["p"])
    p1, R1 = checked_pose(pose)
    direction = p1 - p0
    rotation = Rotation.from_matrix(start["R"])
    arc = (rotation.inv() * Rotation.from_matrix(R1)).as_rotvec()
    distance, angle = np.linalg.norm(direction), degrees(np.linalg.norm(arc))
    if distance < 1e-10 and angle < 1e-10:
        return
    count = _steps(max(distance / cartesian, angle / angular))
    progress = 0.0
    while progress < 1.0:
        end = progress + 1 / count
        if end > 1 - 1e-12:
            end = 1.0
        # 缩小笛卡尔步幅以限制关节角差，不跨越限位跳到另一组解。
        for _ in range(24):
            p = p0 + end * direction
            R = (rotation * Rotation.from_rotvec(end * arc)).as_matrix()
            solution = ik({"p": p, "R": R}, seed=previous)
            if solution is None:
                raise ValueError(
                    f"直线路径在 {end:.3%} 不可达，工具目标 {p.tolist()} mm"
                )
            q = np.asarray(solution)
            if np.max(np.abs(q - previous)) <= joint * DT + 1e-9:
                break
            end = (progress + end) * 0.5
        else:
            raise ValueError(f"直线路径在 {progress:.3%} 关节解不连续，拒绝跳变")
        previous, progress = q, end
        yield q
