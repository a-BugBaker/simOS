# simOS 工作跟踪

工程要求和验收条件见 [SPEC.md](SPEC.md)。以 FR 编号对应同序号的 AC、T。状态使用「待实现、待验证、通过、失败、受阻」。每轮更新对应行和问题记录，按日期追加命令、结果及未验证范围。变更条件后撤回受影响的通过状态，保留历史记录。

## 1. 工作进展

| 需求 | 工作项 | 节点 | 状态 | 证据或下一步 |
|---|---|---|---|---|
| FR-01 | 固定规格 | M1 | 通过 | `test_original_spec_and_model`，摘要与 SPEC.md 第 1 节一致，6 个 hinge 均启用对应限位 |
| FR-02 | FK 与工具 | M1 | 通过 | `test_readme_home`、`test_fk_matches_mujoco_sites`，36 组姿态含上下限及 32 组固定随机角 |
| FR-03 | 实时运动 | M1 | 通过 | `test_round_trip`、`test_reject_bad_commands_without_moving`、`--once`，400 步，回程位置误差 0 mm |
| FR-04 | 解析 IK | M2 | 通过 | `tests/test_ik.py` 16 项，涵盖 100 组 MuJoCo 位姿、64 组限位组合、奇异与不可达目标 |
| FR-05 | 评测协议 | M2 | 通过 | `tests/test_protocol.py` 2 项，分包与批量、9 条异常后同连接恢复，另用 9000 端口复核原题请求 |
| FR-06 | 运动接口 | M2 | 通过 | `tests/test_motion.py` 7 项，`--motion --once` 运行 422 步，4.22 s 返回 Home |
| FR-07 | 脚本 TCP | M3 | 通过 | `test_control.py`，停止后拒收，重启不重放，越限和直接 tick 被拒绝 |
| FR-08 | 传送带 | M3 | 通过 | `test_devices.py`、`test_tcp_three_parts_actual_motion`，三次启动，持件时实测行程不变 |
| FR-09 | 吸盘 | M3 | 通过 | `test_attachment_and_actual_release`，正确跟随，错位 10 mm 或偏角 3° 拒抓 |
| FR-10 | 多件抓放 | M3 | 通过 | `test_cell.py`、`test_job.py`，三件均验证释放与退回，漏件或放错不通过 |
| FR-11 | 尺寸 | M3 | 通过 | `test_cases.py`，合法边界可加载，非法用例在建场景前拒绝，原样例 5 处越界均提示 |
| FR-12 | 脚本语法 | M4 | 通过 | test_runtime.py，综合语法、内置调用、循环中断、错误行 |
| FR-13 | 程序管理 | M4 | 通过 | test_gui.py、test_station.py，保存重载、单步高亮、停止与删除 |
| FR-14 | IO 面板 | M4 | 通过 | test_16_io_channels_and_auto_clear，16 路读写与解除覆盖 |
| FR-15 | 点动 | M4 | 通过 | test_all_jogs，12 轴向正反各一次，越限拒绝 |
| FR-16 | 可视化 | M4 | 通过 | Tk 控件导入测试与实际 MuJoCo 画面，自动抓放 3/3 |
| FR-17 | 交付 | M5 | 通过 | 解压后 `git fsck --full` 通过，79 项测试通过，无窗抓放 3/3 |

## 2. 问题与风险

| 关联需求 | 问题 | 处理与复核 |
|---|---|---|
| `FR-04` | 腕部奇异时，四位小数的旋转矩阵曾导致可达目标误判 | 已解决。正交化后 `test_rounded_rotation_at_wrist_singularity` 通过，反射矩阵仍被拒绝 |
| `FR-04` | 校正带舍入误差的旋转后，4 个边界样本的腕心略超出几何范围 | 已解决。仅对需正交化的旋转使用 0.05 mm 腕心容差并回验，精确旋转超臂展 0.01 mm 仍被拒绝 |
| `FR-05` | 外部评测器及官方误差阈值未提供 | 已按原题逐行 JSON 和项目内部误差阈值验证，待正式评测 |
| `FR-11` | 题面原样例有 5 处尺寸越界 | 已解决。默认样例尺寸合法，导入原题示例会逐项报告错误 |
| `FR-07/09` | 反例复现抓空超时后 DO1 仍开，外部停止时缺少错误状态 | 已修复并复测。抓空关吸盘，持件停止保留吸附。两者均返回失败 |

## 3. 验证与变更记录

### 2026-12-18 · M4 控制台及 M5 交付

- `python -m pytest -q tests/test_runtime.py tests/test_station.py tests/test_gui.py` 覆盖受限语法、逐语句执行、程序持久化、点动、IO 与导入。真实 Tk 窗口中读取 644×336 的 MuJoCo 视图，调用控件完成点动和三件抓放。窗口默认居中。
- GUI 测试在 Tk 无法创建窗口时会跳过。一次回归跳过 1 项，立即单独执行 `python -m pytest -q -rs tests/test_gui.py` 两项均通过。
- 更新 README 的启动、脚本 API、示例、评测及功能边界。GitHub 推送由用户自行完成。
- **FR-17 / T-17**　将 Git 跟踪文件和 .git 打包，在独立临时目录解压。`git fsck --full` 通过，`python -m pytest -q -rs` 共 79 项通过，无跳过。`python -m simos --headless examples/demo.json` 返回 ok=true，3 件均通过，仿真用时 21.45 s。复验后工作区干净。

### 2026-12-18 · M1 建模与正解

初始化 Git 仓库，按原规格建模并演示六轴往返。

- 在 `Z-py-3-10` 运行 `python -m pytest -q`，5 项通过。逐轴上下限各越界 0.01° 共 12 例，以及维数错误、NaN、无穷大 3 例均被拒绝。错误指令没有推进时钟或改变关节角。
- `python -m simos --headless` 和 `python -m simos --once` 均正常退出。Home 法兰坐标为 [772.7602, 100, 1231.3521] mm，工具为 [772.7602, 100, 931.3521] mm，旋转均为 diag(1, −1, −1)。全程两个 site 相对 FK 的最大位置误差为 9.32×10⁻¹³ mm，最大姿态误差为 1.71×10⁻⁶°。
- 实际启动 MuJoCo 窗口播放 4 s，另核看默认相机的 Home 与折返渲染帧。折返时工具为 [1125.0511, 546.8988, 481.0443] mm，距起点 725.6752 mm。最大单步关节变化 0.4241°。当前验证限于运动学往返，未验收抓放、控制脚本或完整 GUI。

### 2026-12-18 · 文档分工

按用户要求将状态、问题和实测记录从 `SPEC.md` 迁入本文件，保留原 FR/AC/T 对应关系。M2 的 IK 采用纯解析法，取消数值求解备选。

### 2026-12-18 · M2 解析逆解、运动插补与标准评测服务

- 在 `Z-py-3-10` 执行 `python -m pytest -q`，共 30 项通过，含 M1 的 5 项。运行 `python -m ruff check --no-cache simos tests` 通过。
- **FR-04 / T-04**　`python -m pytest -q tests/test_ik.py`。另用 NumPy 随机种子 2026 在限位内均匀抽样 10,000 组，执行 FK → IK → FK，全部返回合法解。最大位置和姿态误差约为 2.07×10⁻¹² mm、3.94×10⁻¹¹°。取前 1,000 组置 J5=0，再同时置 J3=−atan2(650,100)，两批各 1,000 组均可解。
- **舍入复核**　种子 1001，依次抽取三批各 500 组。分别保留随机 J5、设置 J5=0°、设置 J5=10⁻⁷°，将工具 p、R 留四位小数。1,500 组均可解，最大位置误差约 0.03766 mm。
- **FR-05 / T-05**　`python -m pytest -q tests/test_protocol.py`。另启动 `python -m simos --serve`，同一 TCP 连接依次发送题面 FK、未知命令、题面 IK，依次得到双位姿、原 ID 的 error、一个合法解和一个 ok=false。验证结束后关闭测试进程。
- **FR-06 / T-06**　`python -m pytest -q tests/test_motion.py`。45° 关节位移以 90、45 °/s 运行分别为 0.5、1 s。100 mm 直线叠加 30° 旋转，三组线速和角速组合耗时依次为 1、2、2 s。越限、非法速度、不可达路径及零位移测试通过。
- **窗口和无窗**　`python -m simos --motion --headless` 与 `python -m simos --motion --once` 均经 [900, 0, 300] mm 下降至 [900, 0, 0] mm，抬升后返回 Home。422 步内 MuJoCo 与 FK 最大误差为 8.48×10⁻¹³ mm 和 1.71×10⁻⁶°。M1 的 `--headless` 和 `--once` 仍完成 400 步往返。窗口展示的是运动校验，脚本、设备与多件抓放留待 M3。

### 2026-12-18 · M3 脚本、设备与抓放闭环

- 依次验证输入、设备、工件读回、脚本通信、完整批次。每组先验证正常与拒绝场景，再集成下一组。`python -m pytest -q` 共 64 项通过，其中 M3 新增 34 项。
- **FR-11 / T-11**　`python -m pytest -q tests/test_cases.py`。10 项通过，含原样例、长宽反转、非有限值和边界尺寸。
- **FR-08、09 / T-08、09**　`python -m pytest -q tests/test_devices.py tests/test_cell.py`。9 项通过。未到位、未停带、提前开吸、横向偏移和姿态偏差均未吸附。无实际抬升、放偏 10 mm、未退回、稳定时间不足均未计为成功。
- **FR-07、10 / T-07、10**　`python -m pytest -q tests/test_control.py tests/test_job.py`。15 项通过。另以 `--listen --headless --control-port 0 examples/demo.json` 启动外部模式发送同一目标，movej 成功耗时 0.28 s，tick 返回错误且仿真时间为 0。任务缺件、空任务、错误抓放位姿和不可达接近点均失败。
- **实测**　`python -m simos --headless examples/demo.json` 与 `python -m simos --once examples/demo.json` 均返回 ok=true，总仿真时间 21.45 s。按序抓取时刻为 2.32、10.86、17.76 s，完成稳定性验收时刻为 5.89、14.02、21.19 s。三件最小抬升高度 100.07 mm，最大放置误差约 1.16×10⁻¹² mm。
- 吸盘按用户要求采用刚性跟随。M3 只验证内置脚本所需语法和单次任务。完整脚本语法、程序编辑、单步、IO 面板和点动仍归 M4。
