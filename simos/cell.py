"""带工件的 MuJoCo 工作站。按实际物体状态独立验收，不依赖脚本返回值。"""

import mujoco
import numpy as np

from .devices import Devices, errors, POSITION_TOL, ANGLE_TOL
from .simulation import RobotSimulation, DT


class Cell:
    def __init__(self, case):
        self.case = case
        self.sim = RobotSimulation(case)
        self.reset()

    @property
    def q(self):
        return np.rad2deg(self.sim.data.qpos)

    @property
    def time(self):
        return self.steps * DT

    @property
    def success(self):
        return len(self.results) == len(self.case.planes) and self.devices.held is None

    def reset(self):
        self.sim.reset()
        self.devices = Devices(self.case)
        self.steps = 0
        self.results = []
        self._lift = 0
        self._stable_since = None
        self._sync_parts()

    def body_pose(self, index):
        body = self.sim.data.body(f"plane_{index}")
        return body.xpos * 1000, body.xmat.reshape(3, 3).copy()

    def _sync_parts(self):
        data = self.sim.data
        for i, part in enumerate(self.devices.parts):
            if part.state == "pending" or i < len(self.results) - 1:
                data.mocap_pos[i] = [0, 0, -4]
                continue
            data.mocap_pos[i] = part.p / 1000
            mujoco.mju_mat2Quat(
                data.mocap_quat[i], np.ascontiguousarray(part.R).reshape(-1)
            )
        mujoco.mj_forward(self.sim.model, data)

    def tick(self, q=None):
        self.sim.tick(q)
        self.steps += 1
        tool = self.sim.data.site("tool")
        self.devices.step(self.time, tool.xpos * 1000, tool.xmat.reshape(3, 3))
        self._sync_parts()
        if not self.success:
            self._verify(tool.xpos * 1000)

    def _verify(self, tool_p):
        i = len(self.results)
        part = self.devices.parts[i]
        if part.state not in ("held", "released"):
            return
        p, R = self.body_pose(i)
        if part.state == "held":
            if part.picked < part.spec.t or self.devices.do_get(0):
                raise ValueError(f"工件 {part.spec.id} 提前抓取或未停带")
            self._lift = max(self._lift, p[2] - part.spec.pose["p"][2])
            return
        if self._lift < 20:
            raise ValueError(f"工件 {part.spec.id} 未实际抬升 20 mm")
        dist, angle = errors(p, R, self.case.place)
        if dist > POSITION_TOL + 1e-9 or angle > ANGLE_TOL + 1e-9:
            raise ValueError(
                f"工件 {part.spec.id} 放置偏差 {dist:.3f} mm / {angle:.3f}°"
            )
        if self.devices.di_get(1) or np.linalg.norm(p - tool_p) < 50:
            self._stable_since = None
            return
        if self._stable_since is None:
            self._stable_since = self.steps
            self._released_pose = {"p": p, "R": R}
        drift, rotation = errors(p, R, self._released_pose)
        if drift > 1e-5 or rotation > 1e-5:
            raise ValueError(f"工件 {part.spec.id} 释放后移动")
        if (self.steps - self._stable_since) * DT >= 0.2:
            self.results.append(
                dict(
                    id=part.spec.id,
                    picked=part.picked,
                    released=part.released,
                    verified=self.time,
                    lift_mm=float(self._lift),
                    position_mm=dist,
                    angle_deg=angle,
                )
            )
            self._lift = 0
            self._stable_since = None
