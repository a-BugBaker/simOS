"""交互工作站。界面和脚本通过同一条控制 TCP 通路驱动机器人。"""

import json
import os
import socket
from pathlib import Path
from scipy.spatial.transform import Rotation

from .cases import load_case
from .cell import Cell
from .control import Inbox, listen
from .runtime import CONTROLLER, Script
from .job import case_request

DEFAULT_CASE = Path(__file__).resolve().parents[1] / "examples" / "demo.json"
EXAMPLE = """# 循环两次，观察 DO3 与第 1 轴
origin = [0, -90, -10, 0, 100, 0]
for i in range(2):
    do_set(3, 1)
    movej([15, -80, -10, 0, 90, 0])
    sleep(300)
    do_set(3, 0)
    movej(origin)
"""


class Programs:
    main = "自动抓放"
    example = "运动与 IO 示例"

    def __init__(self, path=None):
        self.path = (
            path
            or Path(os.getenv("LOCALAPPDATA", Path.home())) / "simOS" / "programs.json"
        )
        self.templates = {self.main: CONTROLLER, self.example: EXAMPLE}
        self.custom = (
            json.loads(self.path.read_text(encoding="utf8"))
            if self.path.exists()
            else {}
        )

    @property
    def sources(self):
        return {**self.templates, **self.custom}

    def _write(self, name, updated):
        if not name.strip() or name in self.templates:
            raise ValueError("请输入自定义程序名称，内置程序请另存")
        self.path.parent.mkdir(exist_ok=True, parents=True)
        temp = self.path.with_suffix(".tmp")
        temp.write_text(
            json.dumps(updated, ensure_ascii=False, indent=2), encoding="utf8"
        )
        temp.replace(self.path)
        self.custom = updated

    def save(self, name, source):
        self._write(name, {**self.custom, name: source})

    def delete(self, name):
        self._write(name, {k: v for k, v in self.custom.items() if k != name})


class Station:
    def __init__(self, port=9001):
        self.cell = Cell(load_case(DEFAULT_CASE))
        self.inbox = Inbox()
        self.script = None
        self.sock = None
        self.listener = listen(self.inbox, port)
        self.address = self.listener.__enter__()

    @property
    def busy(self):
        return self.script is not None and self.script.running

    def _idle(self):
        if self.busy:
            raise ValueError("运行或单步期间请先停止程序")

    def load(self, path):
        self._idle()
        self.cell = Cell(load_case(path))
        self.script = None

    def reset(self):
        self.stop()
        self.cell.reset()
        self.script = None

    def run(self, source, *, single=False, auto=False, command=None):
        self._idle()
        if not source.strip():
            raise ValueError("请先输入程序")
        if command is None:
            command = case_request(self.cell.case)
            if not auto:
                command["cmd"] = "program"
        script = Script(self.cell, source, self.inbox)
        script.start(single=single)
        self.script = script
        try:
            if auto:
                self.cell.reset()
            self.cell.devices.overrides.clear()
            self.sock = socket.create_connection(self.address, timeout=2)
            self.sock.sendall(
                (json.dumps(command, allow_nan=False) + "\n").encode("utf8")
            )
            if not self.inbox.arrived.wait(2):
                raise ValueError("控制端未接收消息")
        except Exception:
            self.stop()
            raise

    def _disconnect(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def tick(self):
        if self.busy:
            self.script.tick()
            if not self.busy:
                self._disconnect()
        elif self.cell.devices.do_get(0) and not self.cell.devices.di[0]:
            self.cell.tick()

    def stop(self):
        if self.busy:
            self.script.stop()
        self._disconnect()
        self.cell.devices.do_set(0, 0)

    def write_io(self, kind, index, value):
        self._idle()
        io = self.cell.devices
        if kind == "di":
            io.di_set(index, value)
        elif kind == "do":
            io.do_set(index, value)
            self.cell.tick()
        else:
            raise ValueError("未知 IO 类型")

    def jog(self, axis, amount):
        self._idle()
        if axis in ("J1", "J2", "J3", "J4", "J5", "J6"):
            q = self.cell.q
            q[int(axis[1]) - 1] += amount
            command = {"id": "jog", "cmd": "movej", "q": q.tolist()}
        else:
            site = self.cell.sim.data.site("tool")
            p = site.xpos * 1000
            R = site.xmat.reshape(3, 3)
            if axis in ("X", "Y", "Z"):
                p["XYZ".index(axis)] += amount
            elif axis in ("Rx", "Ry", "Rz"):
                R = Rotation.from_euler(axis[1], amount, degrees=True).as_matrix() @ R
            else:
                raise ValueError("未知点动轴")
            command = {
                "id": "jog",
                "cmd": "movel",
                "pose": {"p": p.tolist(), "R": R.tolist()},
            }
        self.run(CONTROLLER, command=command)

    def close(self):
        self.stop()
        self.listener.__exit__(None, None, None)
