"""从规格生成 MuJoCo 模型。仅此处将关节角和坐标转换为仿真单位。"""

from math import cos, radians, sin
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

from .kinematics import DH, HOME_Q, LIMITS, TOOL_MM, checked_q


DT = 0.01

_SCENE = """
<mujoco model="simOS">
  <compiler angle="degree" eulerseq="xyz"/>
  <statistic center=".54 .15 .72" extent="1.63"/>
  <visual>
    <global azimuth="116" elevation="-24" fovy="41" offwidth="1280" offheight="800"/>
    <rgba haze=".19 .25 .32 1"/>
    <headlight ambient=".42 .43 .46" diffuse=".48 .48 .48" specular=".35 .35 .35"/>
    <quality shadowsize="2048" numslices="48"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1=".08 .13 .21" rgb2=".34 .43 .52"
             width="256" height="1536"/>
    <texture type="2d" name="grid" builtin="checker" mark="edge"
             rgb1=".22 .27 .33" rgb2=".21 .26 .32" markrgb=".31 .36 .42" width="256" height="256"/>
    <material name="floor" texture="grid" texuniform="true" texrepeat="1 1" specular=".08"/>
    <material name="arm" rgba="1 .43 .045 1" specular=".42" shininess=".45"/>
    <material name="ink" rgba=".095 .125 .16 1" specular=".36" shininess=".5"/>
    <material name="steel" rgba=".65 .73 .79 1" specular=".7" shininess=".55"/>
    <material name="seal" rgba=".02 .74 .7 1" specular=".22"/>
  </asset>
  <default>
    <geom type="cylinder" contype="0" conaffinity="0" material="arm"/>
    <joint type="hinge" axis="0 0 1" limited="true"/>
  </default>
  <worldbody>
    <light pos="1 -1 3" dir="-.3 .4 -1" directional="true" diffuse=".58 .55 .5"/>
    <geom type="plane" size="0 0 .1" material="floor"/>
  </worldbody>
</mujoco>
"""


def _drum(body, z0, z1, radius, material="arm"):
    """沿关节局部 Z 轴绘制一段轴套。几何外观不参与运动学求解。"""
    ET.SubElement(
        body, "geom", size=str(radius), material=material, fromto=f"0 0 {z0} 0 0 {z1}"
    )


def _visuals(world, links):
    base, shoulder, elbow, forearm, wrist, flange = links
    pedestal = ET.SubElement(world, "body", pos=f"{DH[0]['a'] / 1000} 0 0")
    _drum(pedestal, 0, 0.055, 0.215, "ink")
    _drum(pedestal, 0.055, 0.09, 0.18, "steel")
    _drum(pedestal, 0.09, 0.28, 0.15)
    _drum(pedestal, 0.28, 0.32, 0.155, "ink")
    _drum(base, -0.13, -0.025, 0.15)
    _drum(shoulder, -0.235, 0.09, 0.13)
    _drum(shoulder, -0.25, -0.235, 0.1, "ink")
    _drum(shoulder, -0.26, -0.25, 0.06, "steel")
    length = DH[2]["a"] / 1000
    ET.SubElement(
        shoulder,
        "geom",
        type="box",
        size=f"{length / 2} .09 .072",
        pos=f"{length / 2} 0 0",
    )
    ET.SubElement(
        shoulder,
        "geom",
        type="box",
        size=f"{length * 0.23} .027 .006",
        pos=f"{length / 2} 0 -.073",
        material="ink",
    )
    _drum(elbow, -0.11, 0.105, 0.107)
    _drum(elbow, -0.125, -0.11, 0.088, "ink")
    _drum(elbow, -0.135, -0.125, 0.052, "steel")
    ET.SubElement(
        elbow,
        "geom",
        type="capsule",
        size=".09",
        fromto=f"0 0 0 {DH[3]['a'] / 1000} 0 0",
    )
    reach = DH[3]["d"] / 1000
    _drum(forearm, -reach, -0.37, 0.087)
    _drum(forearm, -0.37, -0.33, 0.09, "ink")
    _drum(forearm, -0.33, -0.29, 0.079, "steel")
    _drum(forearm, -0.29, -0.025, 0.068)
    _drum(wrist, -0.083, 0.083, 0.079)
    _drum(wrist, -0.09, -0.083, 0.055, "ink")
    _drum(wrist, -0.094, -0.09, 0.032, "steel")
    _drum(flange, -DH[5]["d"] / 1000, -0.026, 0.054, "ink")
    _drum(flange, -0.026, 0, 0.062, "steel")
    _drum(flange, 0, 0.054, 0.042, "ink")
    _drum(flange, 0.054, 0.068, 0.043, "seal")
    tip = TOOL_MM / 1000
    _drum(flange, 0.068, tip - 0.05, 0.019, "steel")
    _drum(flange, tip - 0.05, tip - 0.026, 0.035, "ink")
    _drum(flange, tip - 0.026, tip - 0.009, 0.05, "ink")
    _drum(flange, tip - 0.009, tip, 0.057, "seal")
    # 非轴对称的接头让第六轴自转也能被观察。
    ET.SubElement(
        flange, "geom", size=".012", fromto="0 0 .025 0 .068 .025", material="seal"
    )


def _workcell(root, world, case):
    root.find("statistic").set("center", ".12 -.12 .52")
    root.find("statistic").set("extent", "2.12")
    root.find("visual/global").set("azimuth", "84")
    root.find("visual/global").set("elevation", "-32")
    world.find("geom").set("pos", "0 0 -.21")
    _drum(ET.SubElement(world, "body", pos=".15 0 0"), -0.21, 0, 0.23, "ink")

    def box(parent, pos, size, color):
        return ET.SubElement(parent, "geom", type="box", pos=pos, size=size, rgba=color)

    box(world, ".88 -.32 -.13", ".49 .95 .055", ".15 .21 .26 1")
    for x in (0.375, 1.385):
        box(world, f"{x} -.32 -.13", ".019 .98 .074", ".48 .59 .68 1")
    for y in np.arange(-1.24, 0.62, 0.12):
        box(world, f".88 {y} -.074", ".488 .003 .001", ".29 .36 .42 1")

    def quat(R):
        q = np.empty(4)
        mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).reshape(-1))
        return q

    place = ET.SubElement(
        world,
        "body",
        pos=" ".join(map(str, np.asarray(case.place["p"]) / 1000)),
        quat=" ".join(map(str, quat(case.place["R"]))),
    )
    box(place, "0 0 .058", ".28 .25 .05", ".12 .28 .32 1")
    box(place, "0 0 .006", ".268 .238 .002", ".05 .75 .68 .45")
    colors = (".15 .68 .9 1", ".92 .39 .23 1", ".56 .45 .93 1")
    for i, part in enumerate(case.planes):
        body = ET.SubElement(
            world, "body", name=f"plane_{i}", mocap="true", pos="0 0 -4"
        )
        a, b = part.length / 2000, part.width / 2000
        box(body, "0 0 0", f"{a} {b} .004", colors[i % 3])
        box(body, f"{a - 0.028} 0 -.004", f".009 {b * 0.82} .001", ".96 .98 1 1")


def build_model(case=None) -> mujoco.MjModel:
    root = ET.fromstring(_SCENE)
    ET.SubElement(root, "option", timestep=str(DT))
    parent = world = root.find("worldbody")
    links = []
    for i, (row, limits) in enumerate(zip(DH, LIMITS, strict=True), start=1):
        # MDH 的 d 方向与局部关节轴重合，可先沿它平移，再绕它旋转。
        alpha, d = radians(row["alpha"]), row["d"] / 1000
        parent = ET.SubElement(
            parent,
            "body",
            name=f"link{i}",
            pos=f"{row['a'] / 1000} {-d * sin(alpha)} {d * cos(alpha)}",
            euler=f"{row['alpha']} 0 {row['theta_off']}",
        )
        ET.SubElement(parent, "joint", name=f"J{i}", range=f"{limits[0]} {limits[1]}")
        links.append(parent)
    for name, offset in (("flange", 0), ("tool", TOOL_MM)):
        ET.SubElement(
            parent,
            "site",
            name=name,
            pos=f"0 0 {offset / 1000}",
            size=".003",
            rgba="0 0 0 0",
        )
    _visuals(world, links)
    if case is not None:
        _workcell(root, world, case)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class RobotSimulation:
    def __init__(self, case=None):
        self.model = build_model(case)
        self.data = mujoco.MjData(self.model)
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = np.deg2rad(HOME_Q)
        mujoco.mj_forward(self.model, self.data)

    def tick(self, q=None):
        target = self.data.qpos if q is None else np.deg2rad(checked_q(q))
        self.data.qvel[:] = (target - self.data.qpos) / DT
        self.data.qpos[:] = target
        self.data.time += DT
        mujoco.mj_forward(self.model, self.data)
