# simOS · 六轴机械臂抓放仿真

使用 Python、MuJoCo 和 Tkinter 实现的机器人工作站。上位机通过本地 TCP 下发目标，内置脚本控制六轴运动、传送带和吸盘。程序支持三维演示、手动点动、脚本调试、批量 FK/IK 评测和无窗回归。

## 快速启动

在包含本文件的项目根目录打开 PowerShell。考核电脑已配置 Conda 环境。

```powershell
conda activate Z-py-3-10
python -m simos
```

若终端未初始化 Conda，可直接运行 `conda run --no-capture-output -n Z-py-3-10 python -m simos`。

新电脑使用 Python 3.10，确保包含 Tkinter，图形界面需要 OpenGL。可用下面的命令创建独立环境。

```powershell
conda create -n simos python=3.10 tk pip -y
conda activate simos
python -m pip install -r requirements.txt
python -m simos
```

## 现场演示

1. 点击「启动抓放」。默认加载 [三件样例](examples/demo.json)，观察停带、下降、吸取、抬升、搬运与同位姿释放。左侧显示仿真时间、关节角和工具位姿，右侧高亮正在执行的语句。运行记录逐件报告验收结果。
2. 拖动三维画面旋转视角，滚轮缩放，双击复位。「独立视窗」打开原生 MuJoCo 窗口。
3. 点击「导入 JSON」选择固定用例，再启动抓放。导入失败会报告字段并保留原场景。点击「重置」可清除任务和吸附状态并回 Home。
4. 选择「运动与 IO 示例」，用「单步」逐句执行，用「继续」连续运行。「停止」可以中断等待和运动。支持新建、编辑、保存和删除自定义程序。内置模板可另存，保存位置为 `%LOCALAPPDATA%/simOS/programs.json`。
5. 空闲时选择步长，使用 J1～J6、X/Y/Z 和 Rx/Ry/Rz 的正负按钮点动。平移单位 mm，旋转单位 °，均以基座为参考。点击 IO 通道切换，橙色表示强制输入。「解除强制」恢复传感器值。运行期间锁定手动操作，自动抓放开始前清除覆盖。

| 功能 | 命令 |
|---|---|
| 完整操作台 | `python -m simos` |
| 三维抓放一轮 | `python -m simos --once examples/demo.json` |
| 无窗抓放，输出 JSON | `python -m simos --headless examples/demo.json` |
| 只读评测服务 | `python -m simos --serve --port 9000` |
| 等待一条控制请求 | `python -m simos --headless --listen --control-port 9001 examples/demo.json` |
| 模型及插补单独演示 | `python -m simos --once`、`python -m simos --motion --once` |
| 全量测试 | `python -m pytest -q` |

无窗抓放成功以退出码 0、`ok=true` 和全部工件的 `results` 为准。每件输出抓取、释放、验收时刻和实际位姿误差。错误用例以非零状态退出。端口占用时可指定其他端口。

## 用例约定

采用右手坐标系、毫米、度。用例含 id、speed、planes、place。速度 joint、cartesian、angular 依次为关节度/秒、工具毫米/秒和姿态度/秒。工件 id 唯一，t 为出现秒数，按时间排序，同一时间按输入顺序。pos 是停带时的中心，euler 为 [a,b,c]，按 `Rz(a) Ry(b) Rx(c)` 转换。所有工件共用 place。

[原题](Task/README.md) 示意 JSON 的部分尺寸超出 [固定规格](Task/robot_spec.json)。交付样例保留原位姿、时间和速度，尺寸选用合法值。长 250～500 mm，宽 200～400 mm，长不小于宽。

## 两个独立的 TCP 入口

均监听本机 127.0.0.1，使用 UTF-8，一个 JSON 对象占一行，以换行符结束。评测服务需单独启动，可与 GUI 并行，Ctrl+C 结束。

**9000 · 运动学评测**　可在启动评测服务后用另一个终端运行下列 Python 示例。

```python
import json, socket
with socket.create_connection(("127.0.0.1", 9000)) as sock:
    stream = sock.makefile("rb")
    def ask(obj):
        sock.sendall((json.dumps(obj) + "\n").encode("utf-8"))
        return json.loads(stream.readline())
    res = ask({"id": 1, "cmd": "fk", "qs": [[0,-90,-10,0,100,0]]})
    print(res)
    tool = res["results"][0]["tool"]
    print(ask({"id": 2, "cmd": "ik", "targets": [{"id": 0, **tool}]}))
```

FK 每项返回 flange 与 tool，位置 p 为三元素数组，R 为行主序 3×3 旋转矩阵。IK 输入工具位姿，输出限位内的关节角 q。不可达仅对应项返回 `ok=false`。批量输入顺序和请求 ID 保持不变。格式错误及未知命令返回 error，连接可继续使用。

**9001 · 脚本控制**　运行上表的 `--listen` 命令后发送一条请求。可以复用示例的连接方法并将端口改成 9001。

```json
{"id":1,"cmd":"movej","q":[15,-90,-10,0,100,0]}
```

`movel` 使用 pose 字段。完整任务由 `simos.job.case_request(case)` 组装为 `pick_place`，包括各件 pick、above 及公共 place、above_place。脚本停止或忙碌时拒绝新请求。自动抓放已内置 TCP 客户端，无需额外启动控制服务。

## 脚本语言

脚本使用 Python 风格缩进和受限 AST，支持 # 注释。变量通过赋值创建，支持数字、字符串、布尔、列表、字典和索引，支持 `+ - * / // %`、复合赋值、字符串拼接、比较、`and/or/not`、`if/elif/else`、`while`、`for`、`range`、`len` 和 `str`。不支持导入模块、属性访问和任意 Python 调用。控制指令独占一行。运动或等待完成后单步才暂停，分支判断和循环取值也可以单步观察。

可在「新建」的程序中直接运行下面的例子。

```python
name = "cycle"
n = 0
q = [0, -90, -10, 0, 100, 0]
home = fk(q)["tool"]
while n < 2:
    do_set(3, 1)
    if do_get(3) == 1:
        movej([10, -85, -10, 0, 95, 0])
        sleep(200)
        movej(ik(home))
    do_set(3, 0)
    n += 1
```

| API | 参数与结果 |
|---|---|
| `do_set(n,v)` | 写 DO，n 为 0～7，v 为 0 或 1。DO0 开带，DO1 吸附 |
| `do_get(n)`、`di_get(n)` | 返回布尔值。DI0 到位，DI1 持件，DI2 停带 |
| `fk(q)` | 输入六个关节角，返回包含 flange 和 tool 的字典 |
| `ik(pose)` | 以当前关节角选最近解析解，输入工具 p、R，返回六个角。不可达时终止并报告行号 |
| `movej(q)`、`movel(pose)` | 同步关节插补、工具直线与最短弧姿态插补。异常时停在最后合法状态 |
| `sleep(ms)` | 等待非负毫秒数，按 10 ms 仿真周期向上取整 |
| `wait(expr)`、`wait(expr,ms)` | 每周期重算表达式，超时报错。默认截止时间为进入等待与最后工件出现时刻中较晚者再加 30 秒 |
| `msg = recv()`、`reply()` | 接收本次请求，回复执行状态并结束。抓放任务必须逐件验收后才能成功 |
| `fail(text)` | 停止并显示错误和行号 |

完整工作流程见 [控制脚本](simos/controller.script)。停止时关带，空吸盘关闭，持件时维持吸附。可用重置恢复现场。

## 实现与边界

- [运动学](simos/kinematics.py) 依据 Craig 改进 DH 实现 FK，工具沿法兰 +Z 偏移 300 mm。解析 IK 利用腕心拆分肩、肘、腕分支，处理奇异和限位后做 FK 回验。
- [运动插补](simos/motion.py) 与 [工作站](simos/cell.py) 共用固定步长。MuJoCo 使用运动学驱动，吸附为刚性跟随，保留抓取时的相对变换。释放后从工件刚体独立检查位置、姿态和稳定性。
- 本项目未建模真空动力学、碰撞规划或视觉感知。测试用例提供目标位姿。自动测试与本地窗口验证无法替代考核方的隐藏评测。
- [工程规格和验收矩阵](SPEC.md) · [进度、测试证据与已知问题](task.md) · [测试代码](tests)
