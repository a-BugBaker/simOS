"""FR-12/13。脚本操作、逐语句暂停及异常恢复。"""

from pathlib import Path

import numpy as np
import pytest

from simos.cases import load_case
from simos.cell import Cell
from simos.runtime import Script

DEMO = load_case(Path(__file__).resolve().parents[1] / "examples/demo.json")


def finish(script, limit=500):
    for _ in range(limit):
        script.tick()
        if not script.running or script.paused:
            return
    pytest.fail("脚本未按时结束或暂停")


def test_language_and_builtins():
    script = Script(
        Cell(DEMO),
        """
n = 1
text = "A"
while n <= 3:
    n = n + 1
    text = text + "B"
s = 0
for v in range(1, 4):
    s += v
if s == 6 and text != "bad" and not False:
    do_set(4, 1)
else:
    fail("分支错误")
data = {"angle": -2 * (5 + 1) / 2, "io": do_get(4)}
q = [data["angle"],-90,-10,0,100,0]
pose = fk(q)["tool"]
movej(ik(pose))
movel(pose)
sleep(20)
wait(di_get(2), 100)
""",
    )
    script.start()
    finish(script)
    assert not script.error
    assert script.variables["text"] == "ABBB" and script.variables["data"]["io"]
    np.testing.assert_allclose(script.cell.q, [-6, -90, -10, 0, 100, 0], atol=1e-6)


def test_one_statement_including_entire_motion():
    script = Script(Cell(DEMO), "x = 3\nmovej([x,-90,-10,0,100,0])\ndo_set(7,1)")
    script.start(single=True)
    finish(script)
    assert script.paused and script.line == 1 and script.variables["x"] == 3
    assert script.cell.steps == 0
    script.resume(single=True)
    finish(script)
    assert script.paused and script.line == 2 and not script.cell.devices.do_get(7)
    assert script.cell.q[0] == pytest.approx(3)
    script.resume()
    finish(script)
    assert not script.running and script.cell.devices.do_get(7)


def test_wait_is_live_and_stoppable():
    s = Script(Cell(DEMO), "wait(di_get(7))\ndo_set(6, 1)")
    s.start()
    s.tick()
    assert s.running and s.line == 1
    s.cell.devices.di[7] = True
    finish(s)
    assert not s.error and s.cell.devices.do_get(6)
    for source in ("sleep(10000)", "while True:\n    i=2", "wait(di_get(5))"):
        s = Script(Cell(DEMO), source)
        s.start()
        s.tick()
        assert s.running
        s.stop()
        t = s.cell.time
        s.tick()
        assert s.cell.time == t


@pytest.mark.parametrize(
    "code",
    [
        "x=1/0",
        "x=__import__('sys')",
        "x=(1).__class__",
        "do_set(8, 1)",
        "wait(False,10)",
        "sleep(-1)",
    ],
)
def test_errors_stop_on_source_line(code):
    s = Script(Cell(DEMO), "name='test'\n" + code + "\ndo_set(6,1)")
    s.start()
    finish(s)
    assert s.error and "2 行" in s.error and not s.cell.devices.do_get(6)
