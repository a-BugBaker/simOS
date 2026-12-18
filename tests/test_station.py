"""FR-13～16。直接测试 GUI 共用的调度、互锁、IO 与真实 TCP 点动。"""

import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from simos.station import Station, Programs, DEFAULT_CASE
from simos.runtime import CONTROLLER


@pytest.fixture
def station():
    s = Station(port=0)
    yield s
    s.close()


def drain(s):
    for _ in range(5000):
        s.tick()
        if not s.busy or s.script.paused:
            return
    pytest.fail("未结束")


def test_program_crud_and_reload(tmp_path):
    path = tmp_path / "programs.json"
    library = Programs(path)
    library.save("a", "x=1")
    library.save("a", "x=2")
    assert Programs(path).sources["a"] == "x=2"
    library.delete("a")
    assert "a" not in Programs(path).sources
    with pytest.raises(ValueError):
        library.delete(library.main)


def test_16_io_channels_and_auto_clear(station):
    s = station
    for kind in ("di", "do"):
        for i in range(8):
            for state in (True, False):
                s.write_io(kind, i, state)
                read = getattr(s.cell.devices, kind + "_get")
                assert read(i) == state
    s.write_io("di", 1, True)
    assert s.cell.devices.held is None
    s.run(CONTROLLER, auto=True)
    assert not s.cell.devices.di_get(1)
    with pytest.raises(ValueError):
        s.write_io("di", 0, True)
    with pytest.raises(ValueError):
        s.jog("J1", 1)
    drain(s)
    assert s.cell.success and not s.script.error


def test_all_jogs(station):
    s = station
    for axis in [f"J{i}" for i in range(1, 7)] + ["X", "Y", "Z", "Rx", "Ry", "Rz"]:
        for direction in (1, -1):
            q = s.cell.q.copy()
            tool = s.cell.sim.data.site("tool")
            p = tool.xpos.copy() * 1000
            R = tool.xmat.reshape(3, 3).copy()
            s.jog(axis, direction)
            drain(s)
            assert not s.script.error
            if axis.startswith("J"):
                q[int(axis[1]) - 1] += direction
                np.testing.assert_allclose(s.cell.q, q, atol=1e-7)
            else:
                if axis.startswith("R"):
                    R = (
                        Rotation.from_euler(
                            axis[-1], direction, degrees=True
                        ).as_matrix()
                        @ R
                    )
                else:
                    p["XYZ".index(axis)] += direction
                np.testing.assert_allclose(tool.xpos * 1000, p, atol=1e-6)
                np.testing.assert_allclose(tool.xmat.reshape(3, 3), R, atol=1e-8)


def test_limits_and_bad_load_keep_scene(station, tmp_path):
    s = station
    s.cell.tick([170, -90, -10, 0, 100, 0])
    s.jog("J1", 1)
    drain(s)
    assert s.script.error and s.cell.q[0] == pytest.approx(170)
    scene = s.cell
    raw = json.loads(DEFAULT_CASE.read_bytes())
    raw["planes"][1]["length"] = 501
    sample = tmp_path / "bad.json"
    sample.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="1.length"):
        s.load(sample)
    assert s.cell is scene
    s.load(DEFAULT_CASE)
    assert s.cell is not scene and s.cell.time == 0
