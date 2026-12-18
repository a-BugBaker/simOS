"""输送带、理想吸盘和 8 路数字输入输出。所有位置用毫米。"""

from dataclasses import dataclass, field
from math import acos, degrees

import numpy as np

from .cases import Plane
from .simulation import DT

BELT_SPEED = 300.0
POSITION_TOL = 2.0
ANGLE_TOL = 2.0


def errors(p, R, target):
    relative = R.T @ target["R"]
    return float(np.linalg.norm(p - target["p"])), degrees(
        acos(np.clip((np.trace(relative) - 1) / 2, -1, 1))
    )


@dataclass
class Part:
    spec: Plane
    state: str = "pending"
    stop: float = 0.0
    p: np.ndarray = field(init=False)
    R: np.ndarray = field(init=False)
    picked: float | None = None
    released: float | None = None

    def __post_init__(self):
        self.p = np.array(self.spec.pose["p"], dtype=float)
        self.R = np.array(self.spec.pose["R"], dtype=float)


def _channel(n):
    if type(n) is not int or not 0 <= n < 8:
        raise ValueError("IO 通道须为 0～7 的整数")
    return n


class Devices:
    def __init__(self, case):
        self.parts = [Part(item) for item in case.planes]
        self.do = [False] * 8
        self.di = [False] * 8
        self.overrides = {}
        self.di[2] = True
        self.travel = 0.0
        self.held = None
        self._vacuum = False
        self._spawn(0.0)

    def do_get(self, n):
        return self.do[_channel(n)]

    def do_set(self, n, v):
        if v not in (0, 1):
            raise ValueError("DO 只接受 0 或 1")
        self.do[_channel(n)] = bool(v)

    def di_get(self, n):
        return self.overrides.get(n, self.di[_channel(n)])

    def di_set(self, n, value):
        """调试读值独立于真实传感器，不参与设备的实际吸附判定。"""
        self.overrides[_channel(n)] = bool(value)

    def _spawn(self, time):
        # 共用一条沿 +Y 方向的带。按累计行程预留排队间距，停带时后件也静止。
        last = None
        for part in self.parts:
            if part.state == "pending" and part.spec.t <= time:
                part.stop = self.travel + 300
                if last is not None:
                    spacing = part.p[1] - last.spec.pose["p"][1] + 500
                    part.stop = max(part.stop, last.stop + max(300, spacing))
                part.p[1] -= part.stop - self.travel
                part.state = "belt"
            if part.state == "belt":
                last = part

    def step(self, time, tool_p, tool_R):
        self._spawn(time)
        head = next((part for part in self.parts if part.state == "belt"), None)
        if self.do[0] and self.held is None:
            self.travel += BELT_SPEED * DT
            if head is not None:
                self.travel = min(self.travel, head.stop)
            for part in self.parts:
                if part.state == "belt":
                    part.p[1] = part.spec.pose["p"][1] + self.travel - part.stop
        self.di[2] = not self.do[0]
        arrived = head is not None and self.travel >= head.stop
        if self.held is not None:
            part = self.held
            part.p = tool_p + tool_R @ self._offset
            part.R = tool_R @ self._relative
            if not self.do[1]:
                # 保留实际释放位姿，不使用预设的放置目标。
                part.state = "released"
                part.released = time
                self.held = None
        elif self.do[1] and not self._vacuum and arrived and self.di[2]:
            dist, angle = errors(tool_p, tool_R, {"p": head.p, "R": head.R})
            if dist <= POSITION_TOL + 1e-9 and angle <= ANGLE_TOL + 1e-9:
                self._offset = tool_R.T @ (head.p - tool_p)
                self._relative = tool_R.T @ head.R
                head.state = "held"
                head.picked = time
                self.held = head
                arrived = False
        self._vacuum = self.do[1]
        self.di[0] = arrived
        self.di[1] = self.held is not None
