# Car-linux-RL 项目开发约束

本文件仅在独立 `dev/stm32-linux-rl` 分支设立；不改变其他变体规则。强制遵循 [workplace](https://github.com/David-tiao/workplace) 和 [AI_Dev_Standards](https://github.com/David-tiao/AI_Dev_Standards)；本轮规范基线分别为 `8c4cb7af8d518a6bd271ace7990d920cd916c6cd`、`3ae01e901e23c8143ec0cb298aa0163aa1207c49`。后续开发重新核验适用规范，写脚本前阅读 AI_scripts 与 AI_self_verification。现有 [STM32F4/AGENTS.md](STM32F4/AGENTS.md) 继续约束继承固件；新硬件方案与旧规则冲突时单独明确范围和授权，不擅自改动。

目标：真实 CAD -> URDF -> MJCF -> 分层强化学习 -> Pi5/STM32F4 实车；雷达 + 双相机。当前做 HRL 离线技能合同、对照实验，等待 CAD，具体任务、接口、依赖与验收见 [docs/rl](docs/rl/README.md)。Python / SB3 / Gymnasium 复用既有 dl_env，ROS2 Humble 为继承接口，MuJoCo 和 ARM64 实际版本待核验。不得重复造通用框架或盲目升级。原训练实验入口与证据见 [algorithm/rl/README.md](algorithm/rl/README.md)；物理模型未完成。

实际入口（仓库根目录，使用已配置环境的 Python）：`python algorithm/rl/dev.py doctor`、`python algorithm/rl/dev.py test`、`python algorithm/rl/dev.py train --out PATH --steps N --seed S`、`python algorithm/rl/dev.py eval --model PATH --episodes N`。另有 `python algorithm/rl/dev.py mission-test` 与 `python algorithm/rl/dev.py compare --model PATH/policy.zip --episodes 100 --seed 20000 --out PATH/compare.json`（输出必须不存在，模型须可信且带 metadata.json）。这些是离线 smoke 命令，不能驱动实车。新增入口必须实际实现并验证，不以规划当作现成命令。

开发权限：仅授权的 RL 分支范围，普通快进提交，不自动合并/覆盖其他分支，不上传私有 CAD、凭据、环境、大型数据和权重。保留原 PID、实时节拍、硬件资源与安全门；不得未经授权烧录或发运动指令。新接口和硬件修改先明确唯一控制所有者及安全合同，再单独验收。模型、实车、回放数据隔离，旧 URDF 占位模型不用于训练和控制。按规范记录基线、实际测试、差异和远程 SHA，未运行标记 NOT_RUN，禁止把软件通过写成物理通过。

2026-12-18 authorized selective migration of MuJoCo/RL UI from feature
dcd45cba2d586def60278d5883995eca6b7c4bde. See [migration and verification](docs/rl/roadmap.md),
[UI-STD-001 V1.0](https://github.com/David-tiao/workplace/blob/main/docs/ui-design.md).
Unified offline UI entry: `python algorithm/rl/dev.py ui`, read-only
inspection: `python algorithm/rl/dev.py ui --inspect-only`. Preserve PVM and
existing RL-001 reports; default port 8081, outputs under Car-linux-RL artifact
root. No cross-variant full merge, firmware edits, or physical authorization.
