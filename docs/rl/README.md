# Car-linux-RL 研发文档入口

2026-12-01；设计基线 `819c8eef75753b577e56c5cd4adb851ea2c74edc`，独立分支 `dev/stm32-linux-rl`。目标：Pi 5 + STM32F4 + 雷达 + 双摄像头的智能搬运实车，以真实 CAD 数字孪生为基础，使用受规则约束的分层强化学习完成整车任务。

| 文档 | 责任与用途 |
| --- | --- |
| [environment.md](environment.md) | 开源工具、依赖、CAD 交付转换与环境隔离 |
| [architecture.md](architecture.md) | HRL 层级、技能合同、状态流、模型与安全边界 |
| [roadmap.md](roadmap.md) | 开发任务、优先级、依赖、验收与实验布局 |
| [RL-001 实验记录](../../algorithm/rl/README.md) | 已运行的离线 PPO 基线，保留原记录 |
| [URDF V0.1 审查模型](../../algorithm/rl/robot_description/README.md) | 仅供拓扑审查，不可用于正式训练或控制 |

现阶段只进行架构、数据合同和验收设计；真实 CAD 未收到，物理模型、完整 HRL 和实车均 NOT_RUN。不得将继承的 OpenMV 版本部署说明误当作新 RL 变体的硬件授权。

- [BT10 蓝牙调试](bluetooth.md)：只读协议与验收。

- [MuJoCo MVP 和统一工作区](../../sim2real/mujoco_rl/README.md)：单物料虚拟夹取/提升，非正式 CAD 或完整 HRL；使用现有 RL 解释器运行 `python algorithm/rl/dev.py ui`（端口 8081）。
