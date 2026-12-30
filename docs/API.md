# Python 与任务

从[工程根目录](../README.md)启动 `python3 -B`。导入和构造不连接设备。

```python
from robot import Robot

r = Robot()
print(r.status())                  # 没有服务时显示 OFFLINE
```

## 只读检查

获准后用 `report = r.check()` 读取系统和双臂。`report.rows["left"].status` 给出左臂检查结果，`device_status` 在完成设备核验时记录反馈结果。自检不查询控制柜模式。`report.code` 是本次自检退出码。命令行和 Python 的分组相同。

| 分组 | 读取内容 |
|---|---|
| `core`（默认） | 系统未通过时跳过两柜。臂未上电或未使能时报告原因，不自动处理 |
| `system` / `arms` / `left` / `right` | 系统、双臂或单侧。可用 `r.left.check()` 等价查询左臂 |
| `all` | 全机。另可单选 `grippers`、`left_grip`、`right_grip`、`base`、`camera`、`zone` |
| `grasp_demo` | 默认仅系统和双臂。显式指定 `--zone` 才检查对应的相机与区域帧 |

全为 `PASS` 返回 0。含 `FAIL` 返回 1。其余有 `UNKNOWN` 或 `SKIPPED` 返回 2。作业占用时外部自检跳过设备。看运行快照用 `r.left.state()`，先核实 `valid`。无新鲜反馈时 `joints()`、`tcp()`、`wrench()` 的 `value` 为空。

## 空载演示

`python3 -B main.py preview grasp_demo --grasp examples/inputs/grasp.json --speed-mm-s 4` 只预览。按[样例](../examples/inputs/grasp.json)给出 `base_link` 下左右手的绝对 XYZ 毫米坐标。可选 `yaw_deg` 叠加到两手连线的偏转角，合计最多 ±5°。默认前伸 50 mm、转腕 5°、各内收 15 mm、上提 40 mm，再后收、回正、回落、外展。

**以下接口有写设备能力，须另行现场验收。** `main.py run grasp_demo` 对应 `r.run("grasp_demo")`。原九点任务在现场独立防护、底盘可靠锁止的前提下复用已就绪的双臂。准备前后各查一次两柜，前台确认后自动开始。未指定区域源时不连接相机，不监测底盘。显式指定 `--zone` 后持续检查该源，输入失效时不会切换到无监控模式。自定义路径仍需有效区域源。详见[控制条件](CONTROL.md)。

## 服务与运动接口

单次作业复用常驻服务，无服务且占用清楚时临时启动。常驻用 `python3 -B main.py serve`，另一终端用 `status` 查询，空闲且已交还时用 `shutdown` 退出。`Robot.connect()` 只连接已有服务。每次受理一个 Job，保留原前台终端。`with r.task() as t:` 可让脚本逐步提交和等待，步骤间保留工位。

- `r.left`、`r.right`、`r.arms` 分别选择活动侧。代理提供 `follow(path)`、`move_relative(path)`、`hold()`、`stream(hand_fifo)`。普通运动没有抓取任务完整的依赖检查，禁止用于绕过任务保护。
- 绝对路径 `PAIR` 用 `[t_ms, 左xyz, 右xyz]`，单臂只含本侧。相对路径 `CARRY` 用 `[t_ms, 共同位移xyz]`，首位移为零。两者都要给出 `case`、`frame`、`units`、`knots`。时间从 0 起，段长至少 64 ms。
- 运动返回 Job。用 `job.snapshot()` 看进度，`job.wait()` 等结果。超时不取消作业。失败、取消或交还未核实会抛 `JobError`，查看 `exc.result`。分别核实 `status`、`release_confirmed`、`evidence_complete`。
- `job.pause()`、`job.resume()`、`job.cancel()` 只表示请求是否受理。停稳、恢复和交还须查看后续状态。
