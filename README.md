# OpenArm v2 × SpikeVLA 乒乓球接球

这是一个面向 OpenArm v2 / R680 真机的研究型部署仓库。项目把 TauCatch 的 SpikeVLA 和球轨迹算法接入 OpenArm 右臂，提供双 D405、腕部 RGB、EVK4、CAN2、V5 夹爪、MuJoCo 回放和工作台接口。

## 当前结论

算法适配、仿真回放、设备观测、标定工具和真机执行接口已经整理完成。仓库内的单元测试通过，但当前版本仍属于真机部署候选版本，不能把它描述为已经完成首球验收的系统。

尚未形成可复现实验结论的项目包括以下几项。

- 真实发球条件下的双目曝光时间验证
- EVK4 到固定 RGB 和机器人基座的空间外参
- 右臂七轴完整轨迹到位验收
- V5 夹爪的动态闭合、保持力和释放验证
- SpikeVLA 输出到 OpenArm 关节/夹爪的闭环首球验收

## 代码来源

| 组成 | 来源 |
|---|---|
| SpikeVLA、球检测、跟踪、预测、仿真专家、VLA 训练/推理 | TauCatch 固定版本 `5aca67177cd46100f8cc4d53d9afa1d7126676a2` |
| OpenArm CAN、ROS2、URDF | OpenArm 上游固定版本，见 `configs/source_pins.json` |
| CAN2、Jetson、V5、D405、腕部 RGB、EVK4、标定、工作台和真机执行 | 本项目新增适配代码 |

详细来源说明见 [代码来源归属说明.md](代码来源归属说明.md)。

## 目录

| 目录 | 内容 |
|---|---|
| `src/openarm_ball_catch/` | Base 视觉、仿真和 R680 回放适配 |
| `scripts/` | 相机、标定、Jetson、CAN、Base 执行和工作台服务 |
| `ui/` | 工作台前端和双目对时向导 |
| `configs/*.example.json` | 不包含现场设备值的配置模板 |
| `tests/` | 不依赖真机的回归测试 |
| `sources/` | 本地复现实验时由固定 commit 拉取，默认不进入 Git 版本库 |
| `reports/`、`data/`、`weights/` | 现场报告、原始数据和模型，默认不进入 Git 版本库 |

## 快速开始

### 创建环境

需要 Python 3.10。CUDA、MuJoCo、OpenCV、RealSense 和 OpenEB 的安装方式以目标主机为准。

```bash
bash scripts/bootstrap_env.sh
```

只拉取 TauCatch：

```bash
.venv/bin/python scripts/fetch_sources.py
```

拉取全部固定的 OpenArm 审阅依赖：

```bash
.venv/bin/python scripts/fetch_sources.py --all
```

### 运行回归测试

```bash
.venv/bin/python -m unittest discover -s tests -v
```

需要 ROS2 Docker 镜像或真实硬件的测试默认跳过。它们不会被普通 CI 误报为通过。

### 启动只读工作台

```bash
bash scripts/run_openarm_ui.sh --port 8766 --no-live-can
```

连接 OpenArm Jetson 后使用只读监测：

```bash
bash scripts/connect_openarm.sh nvidia
bash scripts/run_openarm_ui.sh --port 8766 --ssh-monitor
```

浏览器打开 `http://127.0.0.1:8766/`。设备连接、相机状态和标定页面默认不发送运动命令。

### 独立双目对时页面

打开 `http://127.0.0.1:8766/sync_wizard.html`。该页面只采集相机标定数据，不接管机械臂。

## 真机接球的验收顺序

1. 固定底盘、升降柱、相机和接球区域。
2. 完成双 D405 内参、双目外参和共同时间参考验证。
3. 完成 EVK4 时间对齐和空间外参，或者明确将 EVK4 只作为运动提示。
4. 读取并核对 OpenArm CAN2 右臂的 7 轴和 ID8 反馈。
5. 验证右臂待命姿态、轨迹到位误差和碰撞余量。
6. 验证 V5 夹爪接触、保持和释放。
7. 用低速单发完成独立视频留证。
8. 通过首球验收后，再进行 Base 采集、BC 训练、SpikeVLA 推理和 DAgger。

详细流程见 [开发文档.md](开发文档.md)，延迟分析见 [抓球延迟来源说明.md](抓球延迟来源说明.md)。

## 运行边界

代码保留反馈新鲜度、通信断线、硬件范围、轨迹到位和夹爪接触检查。这些检查是执行器状态的一部分，不能通过删除判断来替代真实标定。仓库不声明已经验证过任何未经现场记录的速度、负载、碰撞或成功率。

## 发布审查

发布前运行：

```bash
python3 scripts/doctor.py --out /tmp/openarm_environment.json
.venv/bin/python -m unittest discover -s tests
```

不要将 `data/`、`weights/`、`sources/`、本机设备配置和 SSH 认证材料提交到公共仓库。现场配置请从 `configs/*.example.json` 复制后在本机填写。
