"""上位机发送预设位姿，工作站线程逐步执行内置脚本。"""

from contextlib import ExitStack
from copy import deepcopy
import json
import socket
from time import perf_counter, sleep

import numpy as np

from .cell import Cell
from .control import listen
from .runtime import Script


def _above(pose):
    point = np.asarray(pose["p"]) - 100 * np.asarray(pose["R"])[:, 2]
    return {"p": point.tolist(), "R": pose["R"]}


def case_request(case):
    return deepcopy(
        {
            "id": case.id,
            "cmd": "pick_place",
            "planes": [
                {"id": part.id, "above": _above(part.pose), "pick": part.pose}
                for part in case.planes
            ],
            "place": case.place,
            "above_place": _above(case.place),
        }
    )


def run_job(
    cell, *, port=9001, message=None, observe=None, viewer=None, external=False
):
    script = Script(cell)
    script.start()
    with ExitStack() as stack:
        address = stack.enter_context(listen(script.inbox, port))
        if external:
            print(f"控制 TCP {address[0]}:{address[1]} 等待一条脚本请求", flush=True)
            while not script.inbox.arrived.wait(0.02):
                if viewer is not None:
                    if not viewer.is_running():
                        raise ValueError("窗口已关闭")
                    viewer.sync()
        else:
            sock = stack.enter_context(socket.create_connection(address, timeout=3))
            command = case_request(cell.case) if message is None else message
            sock.sendall((json.dumps(command, allow_nan=False) + "\n").encode("utf-8"))
            if not script.inbox.arrived.wait(3):
                raise ValueError("控制消息未送达")
        request_id = script.inbox.recv()["id"]
        start = perf_counter()
        while script.running:
            if viewer is not None and not viewer.is_running():
                script.stop("窗口已关闭")
                break
            script.tick()
            if observe:
                observe(cell)
            if viewer is not None:
                sleep(max(0, start + cell.time - perf_counter()))
                viewer.sync()
        if external:
            return {"id": request_id, "ok": not script.error, "error": script.error}
        reader = stack.enter_context(sock.makefile("rb"))
        return json.loads(reader.readline())


def run_case(case, headless, port, external=False):
    cell = Cell(case)
    with ExitStack() as stack:
        viewer = None
        if not headless:
            import mujoco.viewer

            viewer = stack.enter_context(
                mujoco.viewer.launch_passive(
                    cell.sim.model,
                    cell.sim.data,
                    show_left_ui=False,
                    show_right_ui=False,
                )
            )
            viewer.sync()
        response = run_job(cell, port=port, viewer=viewer, external=external)
        print(
            json.dumps(
                {**response, "time": cell.time, "results": cell.results},
                ensure_ascii=False,
                allow_nan=False,
            )
        )
        return response["ok"]
