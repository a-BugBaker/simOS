"""Craig 改进 DH 正解及本题球腕六轴的解析逆解。单位为度、毫米。"""

import json
from math import acos, atan2, cos, degrees, hypot, radians, sin, sqrt
from pathlib import Path

import numpy as np


SPEC_PATH = Path(__file__).resolve().parents[1] / "Task" / "robot_spec.json"
_spec = json.loads(SPEC_PATH.read_bytes())
DH = _spec["dh"]
HOME_Q = np.array(_spec["home_q"], dtype=float)
LIMITS = np.array(_spec["joint_limits"], dtype=float)
HOME_Q.flags.writeable = LIMITS.flags.writeable = False
TOOL_MM = 300.0
_OFFSETS = np.array([row["theta_off"] for row in DH])


def checked_q(q) -> np.ndarray:
    angles = np.asarray(q, dtype=float)
    if angles.shape != (6,) or not np.isfinite(angles).all():
        raise ValueError("需要 6 个有限关节角，单位为度")
    invalid = np.flatnonzero((angles < LIMITS[:, 0]) | (angles > LIMITS[:, 1]))
    if invalid.size:
        i = invalid[0]
        raise ValueError(
            f"J{i + 1} 越限，输入 {angles[i]:g}°，允许 {LIMITS[i].tolist()}°"
        )
    return angles


def fk(q) -> dict:
    """从基座到法兰逐行右乘 Rx(alpha) Tx(a) Rz(theta) Tz(d)。"""
    transform = np.eye(4)
    for row, angle in zip(DH, checked_q(q), strict=True):
        theta = radians(angle + row["theta_off"])
        alpha = radians(row["alpha"])
        ct, st = cos(theta), sin(theta)
        ca, sa = cos(alpha), sin(alpha)
        transform = transform @ np.array(
            [
                [ct, -st, 0, row["a"]],
                [st * ca, ct * ca, -sa, -row["d"] * sa],
                [st * sa, ct * sa, ca, row["d"] * ca],
                [0, 0, 0, 1],
            ]
        )
    p, rotation = transform[:3, 3], transform[:3, :3]
    tool = p + TOOL_MM * rotation[:, 2]
    return {
        "flange": {"p": p.tolist(), "R": rotation.tolist()},
        "tool": {"p": tool.tolist(), "R": rotation.tolist()},
    }


def checked_pose(pose) -> tuple[np.ndarray, np.ndarray]:
    """校验右手旋转，容许输入矩阵的小数舍入误差。"""
    if not isinstance(pose, dict) or not {"p", "R"} <= pose.keys():
        raise ValueError("工具位姿需要 p 和 R")
    p, R = np.asarray(pose["p"], dtype=float), np.asarray(pose["R"], dtype=float)
    if (
        p.shape != (3,)
        or R.shape != (3, 3)
        or not np.isfinite(p).all()
        or not np.isfinite(R).all()
    ):
        raise ValueError("p 需要 3 个有限数，R 需要 3×3 有限数")
    if np.max(np.abs(R)) > 1.001:
        raise ValueError("旋转矩阵元素越界")
    error = np.max(np.abs(R.T @ R - np.eye(3)))
    if error > 2e-4 or np.linalg.det(R) <= 0:
        raise ValueError("R 必须为右手正交旋转矩阵")
    if error > 1e-12:
        # 优先保留工具 Z 方向，消除四舍五入后在腕奇异点放大的非正交误差。
        z = R[:, 2] / np.linalg.norm(R[:, 2])
        y = np.cross(z, R[:, 0])
        y /= np.linalg.norm(y)
        R = np.column_stack((np.cross(y, z), y, z))
    return p, R


def _arm_angles(wrist, tolerance):
    """消去第二轴侧偏，肩部前后两解分别化为平面二连杆问题。"""
    x, y, z = wrist
    x = float(x - DH[0]["a"])
    down = float(DH[0]["d"] - z)
    side, upper = DH[1]["d"], DH[2]["a"]
    fore = hypot(DH[3]["a"], DH[3]["d"])
    beta = atan2(DH[3]["d"], DH[3]["a"])
    radius = hypot(x, y)
    if (
        radius < side - tolerance
        or hypot(radius, down) > hypot(upper + fore, side) + tolerance
    ):
        return
    radial = sqrt(max(0.0, radius**2 - side**2)) if radius > side + 1e-10 else 0.0
    if (
        not abs(upper - fore) - tolerance
        <= hypot(radial, down)
        <= upper + fore + tolerance
    ):
        return
    cosine = (radial**2 + down**2 - upper**2 - fore**2) / (2 * upper * fore)
    gamma = acos(1.0 if cosine > 1 - 1e-14 else max(-1.0, cosine))
    for r in (radial, -radial):
        q1 = atan2(y, x) - atan2(side, r)
        for elbow in (gamma, -gamma):
            q2 = atan2(down, r) - atan2(fore * sin(elbow), upper + fore * cos(elbow))
            yield q1, q2, elbow - beta


def _wrist_angles(W, seed):
    """W = Rz(q4) Ry(-q5) Rz(q6)，返回腕部机械角（度）。"""
    sine = hypot(W[0, 2], W[1, 2])
    if sine > 1e-9:
        for sign in (1, -1):
            yield (
                degrees(atan2(-sign * W[1, 2], -sign * W[0, 2])),
                degrees(atan2(sign * sine, W[2, 2])),
                degrees(atan2(-sign * W[2, 1], sign * W[2, 0])),
            )
    elif W[2, 2] > 0:
        # 第五轴只能在 0° 奇异。将参考角投影到 q4 + q6 = total 的合法线段。
        phase = degrees(atan2(W[1, 0], W[0, 0]))
        for total in (phase - 360, phase, phase + 360):
            lo = max(LIMITS[3, 0], total - LIMITS[5, 1])
            hi = min(LIMITS[3, 1], total - LIMITS[5, 0])
            if lo <= hi:
                q4 = min(hi, max(lo, (total + seed[3] - seed[5]) * 0.5))
                yield q4, 0.0, total - q4


def ik(pose, seed=None) -> list[float] | None:
    """解析求工具位姿的限位内最近解。不可达返回 None，格式错误抛 ValueError。"""
    p, R = checked_pose(pose)
    reference = HOME_Q if seed is None else checked_q(seed)
    wrist = p - (TOOL_MM + DH[5]["d"]) * R[:, 2]
    candidates = []
    # 仅在输入旋转需正交化时考虑四位小数舍入对 430 mm 腕心偏移的影响。
    tolerance = 1e-9 if np.array_equal(R, pose["R"]) else 0.05
    for q1, q2, q3 in _arm_angles(wrist, tolerance):
        c1, s1 = cos(q1), sin(q1)
        c23, s23 = cos(q2 + q3), sin(q2 + q3)
        # 第四轴零角时的坐标系，包含 MDH 第四行的 Rx(-90°)。
        basis = np.array(
            [
                [c1 * c23, s1, -c1 * s23],
                [s1 * c23, -c1, -s1 * s23],
                [-s23, 0, -c23],
            ]
        )
        arm = [degrees(q1), degrees(q2), degrees(q3)]
        for angles in _wrist_angles(basis.T @ R, reference):
            q = (np.array([*arm, *angles]) - _OFFSETS + 180) % 360 - 180
            # 只有 J4 同时允许 ±180°，在两个等价端点中选靠近参考角的一侧。
            if abs(abs(q[3]) - 180) < 1e-8:
                q[3] = 180.0 if reference[3] > 0 else -180.0
            lo, hi = LIMITS.T
            if np.any(q < lo - 1e-7) or np.any(q > hi + 1e-7):
                continue
            q = np.clip(q, lo, hi)  # 仅消除限位处的浮点舍入
            candidates.append(q)

    for q in sorted(candidates, key=lambda q: np.linalg.norm(q - reference)):
        actual = fk(q)["tool"]
        if np.linalg.norm(actual["p"] - p) <= 0.1 and np.linalg.norm(
            actual["R"] - R
        ) <= sqrt(2) * radians(0.05):
            return q.tolist()
    return None
