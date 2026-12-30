# Robot130 双 S5 控制

默认自检只查系统和左右臂，不查询夹爪、底盘、相机或区域。自检不改变电源和使能状态，不启动 EDG，不发运动指令。

## 在 Jetson 上检查、构建

使用完整源码和原厂 SDK。Robot130 环境为 Ubuntu 22.04 AArch64、系统 Python 3.10、g++（C++17）、binutils 和 flock。在工位空闲、旧版本交还后，从源码根目录按顺序运行。

```bash
bash check.sh    # 检查 Python、Shell 和 C++ 源码，无设备访问
bash build.sh    # 构建机械臂库和跟踪程序，核对配置与构建产物
```

## 只读自检

在已部署的工位目录执行。先核对系统，确认通过后再读取控制柜。

```bash
python3 -B main.py check system      # 构建、工位、实时额度
python3 -B main.py check --detail    # 默认 core，系统、左臂、右臂
```

可直接在工位的 `.venv` 中执行。工位服务启动作业时自动从子进程环境中移除激活脚本设置的单一 PortAudio 库路径，其他库覆盖仍会被拒绝。

普通自检不查询 REAL。左右臂的 `PASS` 仅表示本次设备反馈符合要求，包括两次关节读数、空闲状态、工装和腕力。

只查双臂用 `check arms`，单侧用 `check left` 或 `check right`。显式 `check all` 才做全机检查，会增加夹爪、底盘、相机和区域。自检通过不授予运动权限。

## 代码从哪里看

| 职责 | 入口 |
|---|---|
| 命令行、Python、作业和工位占用 | [main.py](main.py) / [robot.py](robot.py) → [runtime.py](python/runtime.py) |
| 设备自检和准备 | [station.py](python/station.py) → [arm.py](arm.py) |
| 任务、几何、分段计时 | [grasp_demo.py](tasks/grasp_demo.py) → [grasp.py](skills/grasp.py) → [external_path.py](python/external_path.py) |
| 接管、监督和 8 ms 控制 | [trajectory.py](python/trajectory.py) → [track_supervisor.py](python/track_supervisor.py) → C++ `src/track_driver.cpp` |

## 双臂空载演示

仅操作已上电使能的双臂，不开合夹爪，不连接底盘。默认没有相机区域监控。现场须独立锁止底盘，隔离工作区，验证保护停和急停有效，确认两柜实机模式、空载、静止且无其他控制端。条件不明不得开始。

在工位前台分步执行。先运行上面的只读检查，系统和左右臂设备均须通过。接管前才查询模式。`rc=2` 仅警告，须在示教器上逐柜核实实机模式。明确仿真、其他错误、模式无法核实或交还不明均停止。

```bash
python3 -B main.py run grasp_demo
```

本条命令会接管双臂。仔细阅读前台提示，单独按 Y 再回车后自动开始。按其他键取消确认。首点与实际起点偏差超过 1 mm 拒绝启动，不自动回位。另一终端在同目录用 `python3 -B main.py status` 查看，`python3 -B main.py cancel` 请求结束。遇险用现场急停。仅以 `REACHED`、交还已核实和现场停稳共同确认完成。

[Python 和任务接口](docs/API.md) · [限速、保护和故障定位](docs/CONTROL.md)
