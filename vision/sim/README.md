# `vision/sim/` — 行人跟随 3D 物理闭环仿真器

## 1. 职责边界

- **负责**：在无真车硬件条件下对视觉跟随控制律进行 3D 几何投影与运动学闭环验证，支持二维云台（Yaw/Pitch）、阿克曼/差速底盘动力学、C1 声呐/红外传感器模拟，并可接入真实 Go `vision/follow/cmd/simstep` 子进程进行单源硬件在环验证。
- **不负责**：真实摄像头采图或 ONNX 神经网络推理（归 [vision/capture](../capture/README.md) 与 [vision/detect](../detect/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `sim_core.py` | 纯 Python 零 GUI 依赖 3D 物理仿真核心：`SimWorld`、`PinholeCamera`、`Person`、`ackermann_mix`/`arcade_mix`、`sonar_forward_gate` 与 `GoSimstepTracker` 桥接 |
| `sim3d.py` | 交互式 3D 可视化前端入口（启动本地可视化沙盘验证 2D 云台、C1 避障与底盘轨迹） |
| `test_sim.py` | 仿真核心单元测试（默认 75° Pitch、阿克曼内轮几何比、C1 前向声呐融合、云台投影与轨迹收敛，7 个用例） |

## 3. 核心物理模型对齐表

| 模型项 | `sim_core.py` 实现 | 对应实车真相源 |
| :--- | :--- | :--- |
| 云台 Pitch 水平中位 | `75°` | `firmware/app/akeman/config.go` & `vision/follow/params.go` |
| 阿克曼内轮几何比 | `inner = t * (1 - 0.45 * |u|)`（`throttle=0` 切差速原地转） | `firmware/control/kinematics.go` |
| C1 前向传感器融合 | 模拟前向声呐距离/舵机角与 IR 左右遮挡喂入 `SensorFeedback` | `vision/follow/safety.go` |
| 控制律步进 | 支持纯 Python 近似与真实 Go `cmd/simstep` 子进程驱动 | `vision/follow/tracker.go` |

## 4. 物理在环仿真闭环流

```mermaid
flowchart LR
  World["SimWorld (车体位姿 + 2D 云台 + 行人 + 障碍物)"] --> Cam["PinholeCamera 投影 -> Box"]
  World --> Sens["sonar_forward_gate -> SensorFeedback"]
  Cam --> Step["Go cmd/simstep (或内置 Tracker)"]
  Sens --> Step
  Step -->|"Command (Throttle/Turn/Gimbal)"| World
```

## 5. 对外接口与关键不变量

- `sim_core.py` 严格零 GUI 依赖，可在无头 CI 环境直接运行 `unittest`。
- 所有可调参数覆盖直接以 JSON patch 形式传递给 `cmd/simstep` 反序列化进 `follow.Params`，不维护手写漂移参数表。

## 6. 构建、测试与关联文档

```bash
python3 -m unittest discover -s vision/sim -p 'test_*.py'
go build -o /tmp/simstep ./vision/follow/cmd/simstep
```

- 视觉级联控制律理论：[docs/control-theory.md](../../docs/control-theory.md)
- 上游控制律源码：[vision/follow/README.md](../follow/README.md)
