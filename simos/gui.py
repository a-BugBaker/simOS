"""simOS 操作台。Tk 事件线程按 10 ms 逻辑周期运行，三维显示读取同一份 MjData。"""

from time import perf_counter
import tkinter as tk
from tkinter import ttk, filedialog, messagebox, simpledialog

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .runtime import CONTROLLER
from .simulation import DT
from .station import Programs, Station

BG = "#edf1f5"
CARD = "#ffffff"
NAVY = "#152536"
INK = "#203248"
MUTED = "#63748b"
TEAL = "#087c71"
SOFT = "#e6edf3"
RED = "#b34038"
FONT = "Microsoft YaHei UI"


def label(parent, text="", size=10, color=INK, bold=False, **kw):
    return tk.Label(
        parent,
        text=text,
        font=(FONT, size, "bold" if bold else "normal"),
        bg=parent["bg"],
        fg=color,
        **kw,
    )


def button(parent, text, command, bg=SOFT, fg=INK, **kw):
    return tk.Button(
        parent,
        text=text,
        command=command,
        bg=bg,
        fg=fg,
        font=(FONT, 10, "bold"),
        relief="flat",
        borderwidth=0,
        highlightthickness=0,
        padx=10,
        pady=5,
        activebackground="#96d9cf",
        activeforeground=NAVY,
        cursor="hand2",
        **kw,
    )


def row(parent, **kwargs):
    frame = tk.Frame(parent, bg=parent["bg"])
    frame.pack(fill="x", **kwargs)
    return frame


class Console:
    def __init__(self, root, station, library, render=True):
        self.root, self.station, self.library = root, station, library
        root.title("simOS  ·  六轴机器人工作站")
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        w, h = min(1256, sw - 24), min(830, sh - 90)
        root.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+{max(0, (sh - h - 36) // 2)}")
        root.minsize(min(1120, w), min(740, h))
        root.configure(bg=BG)
        self.render = render
        self.renderer = None
        self.viewer = None
        self.photo = None
        self.timer = None
        self.drafts = {}
        self.selected = None
        self.jogging = False
        self.frozen = []
        self.status = tk.StringVar()
        self.state = tk.StringVar(value="就绪")
        self.line = tk.StringVar()
        self.choice = tk.StringVar()
        self.step_size = tk.StringVar(value="1")
        self._layout()
        self._select(library.main)
        self._scene()
        self._log("就绪   ·   选择用例或直接启动三件抓放")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh()
        self.next_step = perf_counter()
        if render:
            self.timer = root.after(10, self._pulse)

    def _layout(self):
        top = tk.Frame(self.root, bg=NAVY, padx=18, pady=11)
        top.pack(fill="x")
        label(top, "simOS", 18, "#69e6cc", True).pack(side="left")
        label(top, "六轴机器人工作站", 12, "white", True).pack(side="left", padx=16)
        self.auto_button = button(top, "▶  启动抓放", self.auto, "#61dfc4", NAVY)
        self.auto_button.pack(side="right")
        reset = button(top, "重置", self.reset, "#30475c", "white")
        reset.pack(side="right", padx=8)
        load = button(top, "导入 JSON", self.load, "#30475c", "white")
        load.pack(side="right")
        self.frozen.extend([load, self.auto_button])
        label(top, textvariable=self.state, color="#d4e6f3", bold=True).pack(
            side="right", padx=18
        )

        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True, padx=14, pady=12)
        left = tk.Frame(body, bg=BG)
        left.pack(side="left", fill="y")
        right = tk.Frame(body, bg=BG)
        right.pack(side="left", fill="both", expand=True, padx=(12, 0))
        scene = tk.Frame(left, bg=CARD, padx=10, pady=8)
        scene.pack(fill="x")
        title = row(scene, pady=(0, 6))
        label(title, "三维工作站", 11, bold=True).pack(side="left")
        label(title, "拖动旋转  ·  滚轮缩放  ·  双击复位", 9, MUTED).pack(
            side="left", padx=12
        )
        button(title, "独立视窗", self.popout).pack(side="right")
        self.width = 644 if self.root.winfo_screenwidth() >= 1230 else 570
        self.height = 336 if self.root.winfo_screenheight() >= 850 else 275
        self.canvas = tk.Canvas(
            scene, bg=NAVY, width=self.width, height=self.height, highlightthickness=0
        )
        self.canvas.pack()
        self.image = self.canvas.create_image(0, 0, anchor="nw")
        self.canvas.bind("<Button-1>", self._press)
        self.canvas.bind("<B1-Motion>", self._rotate)
        self.canvas.bind("<MouseWheel>", self._zoom)
        self.canvas.bind("<Double-Button-1>", lambda _: self._home_camera())
        label(
            scene, textvariable=self.status, size=10, bold=True, color=TEAL, anchor="w"
        ).pack(fill="x", pady=(6, 0))
        jog = tk.Frame(left, bg=CARD, padx=10, pady=8)
        jog.pack(fill="both", expand=True, pady=(10, 0))
        heading = row(jog, pady=(0, 5))
        label(heading, "手动点动", 11, bold=True).pack(side="left")
        label(heading, "基坐标系   /   mm · °", 9, MUTED).pack(side="left", padx=10)
        step = ttk.Combobox(
            heading,
            textvariable=self.step_size,
            values=["0.1", "1", "5", "10"],
            width=5,
            state="readonly",
        )
        step.pack(side="right")
        label(heading, "步长", 9, MUTED).pack(side="right", padx=6)
        self.values = {}
        self.jog_buttons = {}
        table = row(jog)
        for c in (1, 6):
            table.columnconfigure(c, weight=1)
        table.columnconfigure(4, minsize=20)
        for side, axes in enumerate(
            (["J1", "J2", "J3", "J4", "J5", "J6"], ["X", "Y", "Z", "Rx", "Ry", "Rz"])
        ):
            col = side * 5
            for i, axis in enumerate(axes):
                label(table, axis, 10, MUTED, True, width=3, anchor="w").grid(
                    row=i, column=col, sticky="w"
                )
                val = tk.StringVar()
                self.values[axis] = val
                tk.Label(
                    table,
                    textvariable=val,
                    bg=CARD,
                    fg=INK,
                    font=("Consolas", 12),
                    width=10,
                    anchor="e",
                ).grid(row=i, column=col + 1, padx=5)
                for j, sign in enumerate((-1, 1)):
                    b = button(
                        table,
                        "−" if sign < 0 else "+",
                        lambda a=axis, d=sign: self.jog(a, d),
                        width=3,
                    )
                    b.grid(row=i, column=col + 2 + j, padx=2, pady=2, sticky="ew")
                    self.jog_buttons[axis, sign] = b
                    self.frozen.append(b)

        program = tk.Frame(right, bg=CARD, padx=12, pady=10)
        program.pack(fill="both", expand=True)
        bar = row(program)
        label(bar, "程序", 11, bold=True).pack(side="left")
        self.combo = ttk.Combobox(
            bar, textvariable=self.choice, state="readonly", width=14
        )
        self.combo.pack(side="left", fill="x", expand=True, padx=8)
        self.combo.bind(
            "<<ComboboxSelected>>", lambda _: self._select(self.choice.get())
        )
        for name, fn in (
            ("新建", self.new),
            ("保存", self.save),
            ("删除", self.delete),
        ):
            b = button(bar, name, fn)
            b.pack(side="left", padx=2)
            self.frozen.append(b)
        box = tk.Frame(program, bg=NAVY)
        box.pack(fill="both", expand=True, pady=8)
        self.editor = tk.Text(
            box,
            width=36,
            height=8,
            bg=NAVY,
            fg="#e4edf5",
            font=("Consolas", 11),
            padx=10,
            pady=8,
            wrap="none",
            undo=True,
            insertbackground="white",
            relief="flat",
            selectbackground="#245f99",
        )
        self.editor.tag_configure("current", background="#13665f", foreground="white")
        scroll = ttk.Scrollbar(box, command=self.editor.yview)
        scroll.pack(side="right", fill="y")
        self.editor.configure(yscrollcommand=scroll.set)
        self.editor.pack(side="left", expand=True, fill="both")
        controls = row(program)
        self.run_button = button(controls, "▶ 运行", self.run, TEAL, "white")
        self.step_button = button(controls, "单步", lambda: self.run(single=True))
        self.stop_button = button(controls, "停止", self.stop, "#fbe6e4", RED)
        for b in (self.run_button, self.step_button, self.stop_button):
            b.pack(side="left", padx=(0, 6))
        label(controls, textvariable=self.line, size=9, color=MUTED).pack(side="right")
        io = tk.Frame(right, bg=CARD, padx=12, pady=8)
        io.pack(fill="x", pady=10)
        bar = row(io)
        label(bar, "数字 IO", 11, bold=True).pack(side="left")
        label(bar, "点击切换   ·   橙色为 DI 强制", 9, MUTED).pack(side="left", padx=10)
        clear = button(bar, "解除强制", self.clear_io)
        clear.pack(side="right")
        self.frozen.append(clear)
        self.channels = {}
        for kind in ("di", "do"):
            group = row(io, pady=3)
            label(group, kind.upper(), 10, MUTED, True, width=3).pack(side="left")
            for i in range(8):
                b = button(
                    group, str(i), lambda k=kind, n=i: self.toggle(k, n), width=2
                )
                b.pack(side="left", fill="x", expand=True, padx=2)
                self.channels[kind, i] = b
                self.frozen.append(b)
        label(
            io,
            "DI  0 到位  1 持件  2 停带     /     DO  0 运行  1 吸盘",
            9,
            MUTED,
            anchor="w",
        ).pack(fill="x", pady=(3, 0))
        log = tk.Frame(right, bg=CARD, padx=12, pady=7)
        log.pack(fill="x")
        label(log, "运行记录", 10, bold=True).pack(anchor="w")
        self.log = tk.Text(
            log,
            height=4,
            width=36,
            bg=CARD,
            fg=MUTED,
            relief="flat",
            font=(FONT, 9),
            wrap="word",
            state="disabled",
        )
        self.log.pack(fill="x")

    def _log(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", f"{self.station.cell.time:06.2f}   {text}\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _scene(self):
        self._close_views()
        self._home_camera()
        self.reported = 0
        if self.render:
            self.renderer = mujoco.Renderer(
                self.station.cell.sim.model, height=self.height, width=self.width
            )
        self.dirty = True

    def _home_camera(self):
        self.camera = mujoco.MjvCamera()
        mujoco.mjv_defaultFreeCamera(self.station.cell.sim.model, self.camera)
        self.dirty = True

    def _press(self, event):
        self.last = (event.x, event.y)

    def _rotate(self, event):
        self.camera.azimuth -= 0.4 * (event.x - self.last[0])
        self.camera.elevation = np.clip(
            self.camera.elevation - 0.35 * (event.y - self.last[1]), -89, 0
        )
        self._press(event)
        self.dirty = True

    def _zoom(self, event):
        self.camera.distance = np.clip(
            self.camera.distance * (0.9 if event.delta > 0 else 1.1), 0.4, 9
        )
        self.dirty = True

    def popout(self):
        if self.viewer is not None and self.viewer.is_running():
            return
        import mujoco.viewer

        sim = self.station.cell.sim
        self.viewer = mujoco.viewer.launch_passive(
            sim.model, sim.data, show_left_ui=False, show_right_ui=False
        )
        self.viewer.sync()

    def _close_views(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def _select(self, name):
        if self.selected:
            self.drafts[self.selected] = self.editor.get("1.0", "end-1c")
        self.selected = name
        self.choice.set(name)
        self.combo["values"] = list(self.library.sources)
        self.editor.configure(state="normal")
        self.editor.delete("1.0", "end")
        self.editor.insert("1.0", self.drafts.get(name, self.library.sources[name]))
        self.editor.edit_reset()
        self.line.set("可编辑")

    def _name(self):
        value = simpledialog.askstring("程序", "输入新程序名称", parent=self.root)
        if not value:
            return None
        name = value.strip()
        if not name or name in self.library.sources:
            self._log("名称为空或已存在")
            return None
        return name

    def new(self):
        name = self._name()
        if name:
            self.library.save(name, "")
            self._select(name)
            self.editor.focus_set()

    def save(self):
        name = (
            self._name() if self.selected in self.library.templates else self.selected
        )
        if name:
            self.library.save(name, self.editor.get("1.0", "end-1c"))
            if name != self.selected:
                self._select(name)
            self._log(f"已保存 {name}")

    def delete(self):
        if self.selected in self.library.templates:
            self._log("内置程序不可删除，可编辑后另存")
            return
        if messagebox.askyesno("删除程序", f"删除 {self.selected}？", parent=self.root):
            self.library.delete(self.selected)
            self.drafts.pop(self.selected, None)
            self.selected = None
            self._select(self.library.main)

    def load(self):
        path = filedialog.askopenfilename(
            title="导入抓放用例", filetypes=[("JSON", "*.json")]
        )
        if path:
            try:
                self.station.load(path)
                self._scene()
                self._log(f"已导入 {self.station.cell.case.id}")
                self.refresh()
            except (ValueError, OSError, OverflowError) as exc:
                self._log(str(exc))
                messagebox.showerror("导入失败", str(exc), parent=self.root)

    def auto(self):
        self._select(self.library.main)
        self.editor.delete("1.0", "end")
        self.editor.insert("1.0", CONTROLLER)
        self.run()

    def run(self, single=False):
        try:
            if self.station.busy:
                if self.station.script.paused:
                    self.station.script.resume(single=single)
            else:
                source = self.editor.get("1.0", "end-1c")
                auto = self.selected == self.library.main or "pick_place" in source
                self.station.run(source, single=single, auto=auto)
                if auto:
                    self.reported = 0
                self.jogging = False
                self._log(f"执行 {self.selected}")
            self.next_step = perf_counter()
        except (SyntaxError, ValueError, OSError) as exc:
            if isinstance(exc, SyntaxError):
                self._highlight(exc.lineno)
            self._log(str(exc))
        self.refresh()

    def _highlight(self, n):
        self.editor.tag_remove("current", "1.0", "end")
        if n:
            self.editor.tag_add("current", f"{n}.0", f"{n}.end+1c")
            self.editor.see(f"{n}.0")
            self.line.set(f"第 {n} 行")

    def stop(self):
        self.station.stop()
        self._log("已停止")
        self.refresh()

    def reset(self):
        self.station.reset()
        self._highlight(0)
        self.line.set("可编辑")
        self.reported = 0
        self._log("已重置到 Home")
        self.refresh()

    def toggle(self, kind, index):
        io = self.station.cell.devices
        try:
            self.station.write_io(kind, index, not getattr(io, kind + "_get")(index))
        except ValueError as exc:
            self._log(str(exc))
        self.refresh()

    def clear_io(self):
        self.station.cell.devices.overrides.clear()
        self.refresh()

    def jog(self, axis, direction):
        try:
            self.station.jog(axis, direction * float(self.step_size.get()))
            self.jogging = True
            self.next_step = perf_counter()
        except (ValueError, OSError) as exc:
            self._log(str(exc))
        self.refresh()

    def advance(self):
        busy = self.station.busy
        self.station.tick()
        cell = self.station.cell
        if len(cell.results) > self.reported:
            self.reported = len(cell.results)
            self._log(f"工件 {cell.results[-1]['id']} 已放置并通过稳定性检查")
        if busy and not self.station.busy:
            error = self.station.script.error
            if error or not self.jogging:
                self._log(error or "运行完成")
        self.dirty = True

    def refresh(self):
        cell = self.station.cell
        dev = cell.devices
        busy = self.station.busy
        s = self.station.script
        paused = busy and s.paused
        status = (
            "单步暂停"
            if paused
            else ("点动中" if self.jogging else "运行中")
            if busy
            else "已停止"
            if s and s.error
            else "已完成"
            if cell.success
            else "就绪"
        )
        self.state.set(f"{status}   ·   {cell.time:.2f} s")
        held = f"持有 {dev.held.spec.id}" if dev.held else "空闲"
        self.status.set(
            f"用例  {cell.case.id}      已放置  {len(cell.results)}/{len(cell.case.planes)}      吸盘  {held}      传送带  {'运行' if dev.do_get(0) else '停止'}"
        )
        if s and s.line and not self.jogging:
            self._highlight(s.line)
        for b in self.frozen:
            b.configure(state="disabled" if busy else "normal")
        self.combo.configure(state="disabled" if busy else "readonly")
        self.editor.configure(state="disabled" if busy else "normal")
        self.run_button.configure(
            text="继续" if paused else "▶ 运行",
            state="disabled" if busy and not paused else "normal",
        )
        self.step_button.configure(
            state="disabled" if busy and not paused else "normal"
        )
        for (kind, i), b in self.channels.items():
            value = getattr(dev, kind + "_get")(i)
            forced = kind == "di" and i in dev.overrides
            color = "#ed9a43" if forced else TEAL if value else SOFT
            fg = "white" if value else INK
            b.configure(
                bg=color, fg=fg, disabledforeground=fg, text=f"{i}·{int(value)}"
            )
        site = cell.sim.data.site("tool")
        rot = Rotation.from_matrix(site.xmat.reshape(3, 3)).as_euler(
            "xyz", degrees=True
        )
        for var, num in zip(self.values.values(), [*cell.q, *(site.xpos * 1000), *rot]):
            var.set(f"{num:.2f}")
        if self.renderer:
            self.renderer.update_scene(cell.sim.data, camera=self.camera)
            rgb = self.renderer.render()
            header = f"P6\n{self.width} {self.height}\n255\n".encode()
            self.photo = tk.PhotoImage(
                master=self.root, data=header + rgb.tobytes(), format="PPM"
            )
            self.canvas.itemconfigure(self.image, image=self.photo)
        if self.viewer and self.viewer.is_running():
            self.viewer.sync()
        self.dirty = False

    def _pulse(self):
        now = perf_counter()
        for _ in range(8):
            if self.next_step > now:
                break
            s = self.station
            if (s.busy and not s.script.paused) or (
                not s.busy and s.cell.devices.do_get(0) and not s.cell.devices.di[0]
            ):
                self.advance()
            self.next_step += DT
        if now - self.next_step > 0.25:
            self.next_step = now
        if self.dirty:
            self.refresh()
        self.timer = self.root.after(12, self._pulse)

    def close(self):
        if self.timer:
            self.root.after_cancel(self.timer)
        self.station.close()
        self._close_views()
        self.root.destroy()


def launch(port=9001):
    root = tk.Tk()
    try:
        station = Station(port)
    except OSError:
        station = Station(0)
    app = Console(root, station, Programs())
    app._log(f"控制端 127.0.0.1:{station.address[1]}")
    root.mainloop()
