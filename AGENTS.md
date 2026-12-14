# AGENTS.md — CAR 仓库级协作入口

## 1. 强制规范

开发前读取 [workplace](https://github.com/David-tiao/workplace) 与 [AI_Dev_Standards](https://github.com/David-tiao/AI_Dev_Standards) README 及适用规范；写脚本前读取脚本和自我验证规范。2026-12-14 文档评审参考版本分别为 `ea3691d3002408cc23c64a19db75777993776151`、`0c70f868e30ccc45f30e959842195f7122782b1f`，后续任务重新核验。项目约束不可削弱全局要求；冲突由所有者裁决。保留 [STM32F4/AGENTS.md](STM32F4/AGENTS.md) 原规则；其历史 origin/开发分支授权不能推导为本仓库其他分支的推送授权。

## 2. 目标、范围与状态

工创智能搬运小车：扫码、识别、导航、抓放及码垛；详见 [项目状态](docs/PROJECT_STATUS.md)、[技术索引](docs/README.md) 和 [验收路线](docs/ROADMAP_AND_ACCEPTANCE.md)。CAR 是独立竞赛项目，不自动和其他机器人项目同步。七轴操作臂仅为 [参考设计](docs/arm-design-reference.md)，不是现有固件能力。模块责任人由项目所有者确认。

## 3. 技术栈与架构

| 模块 | 实际仓库职责 |
| --- | --- |
| STM32F4 | STM32F407，C/Keil 原版，底盘、传感器、抓放状态机 |
| algorithm/openmv | OpenMV H7 Plus，视觉与 UART |
| algorithm/car_ws | ROS 2 Humble，Pi5/PC，地图与导航、只读桥接；Gazebo Fortress/Harmonic 按实际兼容性选择 |
| sim2real | 网页与 SIM/TEST/REAL/KEYBOARD 隔离、离线测试 |
| Hardware_mechanical、item | 设备、机械图及比赛资料 |

依赖及接口见 [架构](docs/ARCHITECTURE_AND_ALGORITHMS.md) 和 [协议](docs/PROTOCOLS_AND_DATA_FLOW.md)。实际主机版本、依赖及路径每次核查；不盲目安装。不得从命令目标推断实机反馈。

## 4. PVM 与安全边界

workplace 的 PVM-001 长期变体：main（car-keil）、dev/stm32-linux、dev/linux-bluetooth-video、dev/stm32-linux-rl。各自独立开发/构建/验收；禁止自动跨变体 merge/rebase/覆盖同步/移植。原版本机历史未完成合并需单独处理，不自动修改。独立评审分支不等于新增长期变体。未经授权不得更改硬件分配、PID、控制周期、安全门、通信权限或实机动作；不得自动烧录、删除、强推。保留项目既有局部规范。

## 5. 操作入口与验收

从仓库根执行 `bash algorithm/car_ws/bash/deploy.sh doctor pc` 作环境检查；具体构建/测试、Gazebo 操作及前置条件见 [验收路线](docs/ROADMAP_AND_ACCEPTANCE.md) 和 [根 README](README.md)。实际主机及环境未知时先核验，不能默认运行实车。七轴目前无实现和运行命令。文档改动不等于仿真/实机通过。

## 6. 开发与交付

先检查基线、相关代码和测试、分支及责任范围，再最小变更；三轮自检、真实验证，按授权分支提交并回读 SHA，记录 PASS/FAIL/NOT_RUN/BLOCKED/N/A。多人/跨模块采用独立评审流程，保留原有测试与门禁。状态与验收证据按 docs 索引维护。不得自动合并或将仿真成绩写成实机成绩。
