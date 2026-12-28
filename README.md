# OpenArm v2 × SpikeVLA 乒乓球接球

OpenArm v2 / R680 的 SpikeVLA 真机部署代码库。代码把 TauCatch 的球检测、轨迹预测、SpikeVLA 接口和 MuJoCo 参考流程接入 OpenArm 右臂，并提供 CAN2、V5 夹爪、双 D405、腕部 RGB、EVK4、标定工具和工作台服务。

## 已实现模块

- **算法适配**　TauCatch 球检测、跟踪、弹道预测、专家策略、SpikeVLA 训练/推理接口和仿真资源。
- **OpenArm Base**　R680/Lift 600 模型适配、右臂七轴轨迹、V5 ID8 夹爪、CAN2/Jetson 执行桥接。
- **观测链路**　固定 RGB 双目、腕部 RGB、EVK4 事件流、帧缓存、事件累积和 RGB/事件融合接口。
- **标定与时间**　双目外参、RGB 软件对时、EVK4 时间接口、基座配准和配置模板。
- **工作台**　OpenArm 模型、关节/总线状态、相机状态、Base/SpikeVLA 实验入口和独立双目对时页面。
- **回归测试**　离线协议、规划、视觉、相机、夹爪和模型测试。真实设备测试通过现场入口运行。

## 目录

| 路径 | 作用 |
|---|---|
| `src/openarm_ball_catch/` | Base 视觉、仿真和 R680 适配 |
| `scripts/` | CAN、Jetson、相机、标定、Base 执行和工作台服务 |
| `ui/` | 工作台与双目对时向导 |
| `configs/*.example.json` | 可复制的设备与实验配置模板 |
| `tests/` | 离线回归测试 |
| `assets/` | MuJoCo/可视化资源 |
| `sources/` | 按固定提交拉取的上游源码，默认不提交 |

## 创建环境

```bash
bash scripts/bootstrap_env.sh
.venv/bin/python scripts/fetch_sources.py
```

如需审阅固定的 OpenArm 上游依赖：

```bash
.venv/bin/python scripts/fetch_sources.py --all
```

## 回归测试与工作台

```bash
PYTHONPATH=src:sources/taucatch:scripts .venv/bin/python -m unittest discover -s tests -v
bash scripts/run_openarm_ui.sh --port 8766 --no-live-can
```

连接 Jetson 后使用只读监测：

```bash
bash scripts/connect_openarm.sh nvidia
bash scripts/run_openarm_ui.sh --port 8766 --ssh-monitor
```

浏览器打开 `http://127.0.0.1:8766/`。双目对时向导为 `http://127.0.0.1:8766/sync_wizard.html`。

## 代码来源

- TauCatch 算法与 SpikeVLA 上游固定在 `5aca67177cd46100f8cc4d53d9afa1d7126676a2`。
- OpenArm CAN、ROS2、URDF 上游版本见 `configs/source_pins.json`。
- `src/`、`scripts/`、`ui/`、`configs/`、`tests/` 是本仓库的 OpenArm 适配与集成代码。
- 详细归属见 [`代码来源归属说明.md`](代码来源归属说明.md)。

## 现场运行约定

设备地址、相机序列号、外参、时间同步结果和模型权重不写入版本库。现场按 `configs/*.example.json` 生成本机配置，并在工作台确认反馈新鲜、设备会话和标定编号后再进入执行页。离线测试覆盖代码路径，真机结果以现场日志为准。
