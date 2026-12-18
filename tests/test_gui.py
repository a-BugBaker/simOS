"""FR-13～16。以真实 Tk 控件回调驱动工作站，无桌面环境时单独标记跳过。"""

import tkinter as tk
import pytest
from simos.station import DEFAULT_CASE, Programs, Station
from simos.gui import Console


@pytest.fixture
def app(tmp_path):
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        pytest.skip(str(exc))
    root.withdraw()
    ui = Console(
        root, Station(port=0), Programs(tmp_path / "programs.json"), render=False
    )
    yield ui
    ui.close()


def drain(app, limit=5000):
    for _ in range(limit):
        app.advance()
        if not app.station.busy or app.station.script.paused:
            break
    app.refresh()


def test_editor_controls(app, monkeypatch):
    monkeypatch.setattr("tkinter.simpledialog.askstring", lambda *a, **kw: "测试")
    monkeypatch.setattr("tkinter.messagebox.askyesno", lambda *a, **kw: True)
    app.new()
    app.editor.delete("1.0", "end")
    app.editor.insert("1.0", "x = 4\ndo_set(x,1)\nwait(False)")
    app.save()
    assert app.library.sources["测试"].startswith("x = 4")
    app.step_button.invoke()
    drain(app)
    assert app.station.script.line == 1 and app.editor.tag_ranges("current")
    app.step_button.invoke()
    drain(app)
    assert app.station.cell.devices.do_get(4)
    app.run_button.invoke()
    for _ in range(10):
        app.advance()
    assert app.station.script.running and app.station.script.line == 3
    app.stop_button.invoke()
    assert not app.station.busy
    app.delete()
    assert "测试" not in app.library.sources


def test_gui_load_and_run(app, monkeypatch):
    monkeypatch.setattr(
        "tkinter.filedialog.askopenfilename", lambda **kwargs: str(DEFAULT_CASE)
    )
    old = app.station.cell
    app.load()
    assert app.station.cell is not old
    app.auto_button.invoke()
    drain(app)
    assert app.station.cell.success
    assert "3/3" in app.status.get()
    app.reset()
    assert not app.station.cell.results
