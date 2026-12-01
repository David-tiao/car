# Car-linux STM32F4

正式分支：dev/stm32-linux。GCC/CMake/Ninja；保留 Keil 工程，不跨版本合并。

- 固件：本目录的 Core、App、Config、Control、Hardware 等；构建见 [LINUX_BUILD.md](LINUX_BUILD.md)。
- **唯一正式 OpenMV 程序：[../algorithm/openmv/openmv_all/](../algorithm/openmv/openmv_all/)**，四文件 main.py、config.py、serial.py、tools.py。vision_openmv_stm32_v4_redownload 是历史副本，禁止用于本分支部署或标定。
- STM32 参数：[Config/race_config.h](Config/race_config.h)；OpenMV 参数：[config.py](../algorithm/openmv/openmv_all/config.py)。
- 当前比赛模式 APP_MODE_RACE；未标定 RACE_MISSION_CALIBRATED=0，不授权发车。

## 联调入口

| 文档 | 用途 |
|---|---|
| [最小标定表](docs/CAR_LINUX_CALIBRATION.md) | 仅需现场采集的数据 |
| [整车联调](docs/CAR_LINUX_JOINT_TEST.md) | 构建、部署及验收 |
| [V4 通信协议](../algorithm/openmv/docs/CAR_LINUX_V4_PROTOCOL.md) | 物理量、控制量、反馈量 |
| [状态](docs/PROJECT_STATE.md) / [规则复核](docs/CAR_LINUX_RULE_REVIEW.md) | 进度与风险 |
| [AGENTS](AGENTS.md) / [架构](docs/ARCHITECTURE.md) / [决策](docs/DECISIONS.md) | 开发约束 |

主机回归：仓库根运行 `python3 algorithm/openmv/tests/__init__.py`；同一提交部署两端。实车验收 NOT_RUN；不自动烧录。
