# HRL 整车架构与接口设计（草案 v0.1）

## 目标及边界

目标是训练可迁移至 Pi5 的多技能整车策略，而非一个神经网络直接控制 PWM。继承 STM32 TIM6 1 ms 电机环、10 ms 底盘环、单一执行所有者、非阻塞机械 FSM；不改变 PID、UART、引脚或安全门。现有 [ULog43 bridge](../../algorithm/car_ws/src/car_stm32_bridge/src/ulog43_bridge_node.cpp) 与 [CAR-LINK bridge](../../algorithm/car_ws/src/car_serial_link/src/serial_bridge_node.cpp) 均为只读，实车控制协议尚未实现。规则约束沿用 [D012](../../STM32F4/docs/DECISIONS.md)，最终新版本竞赛规则需核验，不能让策略跳过扫码、顺序、稳定确认和返航。

## 层级与数据流

```mermaid
flowchart TD
 A[SolidWorks CAD] --> B[URDF and meshes]
 B --> C[MuJoCo MJCF and competition scene]
 C --> D[Gymnasium environments]
 D --> E[SB3 skill training]
 E --> F[Skill policy bundle]
 F --> G[Pi 5 inference]
 H[LiDAR and two cameras] --> I[State estimation]
 J[STM32 feedback] --> I
 I --> K[Observation adapter]
 K --> G
 G --> L[Rule constrained task manager]
 L --> M[Active skill]
 M --> N[Safety and arbitration]
 N --> O[STM32 execution]
 O --> J
```

训练时仿真和实车共享版本化观测、动作、技能完成/失败语义；真值只用于模拟奖励与评估，不能让部署策略依赖不可测量量。部署权重冻结。高层在技能完成/失败/超时等事件决策，低层导航候选 10 Hz 起步（未实测）；STM32 保留实时控制。Pi 运行中的视觉/雷达频率需实测，不作为固定承诺。

| 层 | 初始实现/算法 | 责任 |
| --- | --- | --- |
| 任务层 | 规则 FSM + 现有 QR task plan；后续 SB3 PPO 离散技能选择 | 合法任务顺序、目标站点、可选合法技能和重试；不能越权 |
| 技能层 | 独立 PPO 连续策略；SAC 作为对照 | 导航、精对位、物料操作；通过技能合同执行 |
| 安全层 | 确定性仲裁及独立 MCU 联锁 | 过期/失联/越界/碰撞风险/打滑/机构互锁、安全停止 |
| 执行层 | 现有 STM32 底盘和机械 FSM | 轮速闭环、动作执行、状态回执；禁止多写入者 |

第一版是技能式层级控制（固定规则调度 + 学习技能），高层未学习时不称为完整 HRL。后续在技能稳定后冻结低层，训练高层 PPO 选择合法 option 或子目标；可行性掩码需在训练和推理一致执行，若选择 SB3-Contrib MaskablePPO 则先核验依赖，不重写 PPO。将完整技能看成可变持续时间 option，记录起始状态、持续 k 个控制步、累计折扣奖励和终止原因；高层先采用每 option 一步且明确按 option 折扣的目标，若要求按物理时间折扣 gamma^k，需专门实现或选用支持 SMDP 的训练器并验证，不能声称普通 SB3 原生实现 SMDP。

## 技能合同（拟定，不是已实现接口）

| 技能 | 观测 | 动作 | 完成条件 |
| --- | --- | --- | --- |
| Navigate | 车体系目标误差、底盘速度、雷达、定位可信度 | 归一化 vx/vy/wz 候选 | 到目标区域并停稳 |
| Align | 视觉/定位目标误差、可信度、当前姿态、近距信息 | 小幅底盘目标 | 达到标定阈值，连续稳定 |
| Pick | 目标色/位姿、夹爪/升降状态、物料确认 | 受约束机械技能请求/参数 | 真实抓取与稳定确认，不以动作耗时冒充成功 |
| Place/Stack | 目标位姿、下层颜色与位置、机构状态 | 受约束放置技能请求/参数 | 位置、颜色、码垛及稳定确认 |
| Return | 返航目标、定位、雷达 | 复用 Navigate | 到达启停区并停止 |

机械 FSM 作为首版专家技能，后续 RL 仅在物理和安全验证后优化合法的目标或参数；不假定存在真实关节反馈。所有技能统一接收版本化观测、任务/目标 ID；返回候选动作、running/succeeded/failed、失败原因和耗时；取消、超时立即移交安全层，故障锁存，不自动重启危险动作。只有真实反馈验证的成功才推进任务索引。相机分工和安装位置由 CAD/实物确认。

## 状态、动作与奖励

状态需携带 schema、source (SIM/REPLAY/REAL)、采样时间、序号、frame_id、有效性和数据时效。定位统一 map/odom/base_link 变换；坐标 +X 前、+Y 左、+Z 上，SI 单位；不以零填充无效观测或虚构实测。导航 action 三维 [-1,1]，速度上限、加速度、制动裕量及机械互锁由实测/安全配置确定，当前 smoke 的 0.2 m/s 与 0.5 rad/s 不是实车授权参数。

技能奖励建议：进度增量 + 完成奖励 - 时间 - 平滑/能耗项 - 错误/碰撞项。高层奖励以经确认的比赛任务进度和最终正确性为主，时间为次要目标；具体权重在规则与模型确认后版本化，不把猜测的得分表写成规则。硬约束独立于奖励，不允许通过奖励抵消碰撞、错误颜色、越界或跳过稳定确认。评估记录成功、违规、超时、距离/姿态误差、周期、干预原因及失败场景。

## 训练及部署接口

复用现有 dev.py / robot_interface.py 的离线入口；新代码按需求渐增，不复制通用算法。先拟定 simulation (物理环境)、skills (技能合同和策略包装)、mission (高层协调)、evaluation (评估/回放)、deployment (观测和推理、安全接口) 职责，真实目录待逐项实现；模型描述继续使用 robot_description。训练保存权重、观测/动作 schema、归一化参数、配置、环境/模型版本和校验哈希。部署严格匹配这些字段；先 shadow mode 输出候选动作，不发运动指令。任何实际控制前独立验收通信、命令有效期、ACK/完成区别、失联停机和急停，不连接未授权运动通道。

所有方案均为设计草案；真实 CAD、物理模型、HRL 高层、技能训练、实车运行未实现或未验收。

## Implemented offline increment

`algorithm/rl/mission.py` provides a post-QR offline mission coordinator and immutable skill request/feedback. It mirrors the 30-action firmware task order; mechanical steps first request ALIGN then PICK/PLACE/STACK, routes use NAVIGATE. Feedback source must be SIM_MOCK and match current run/task/skill; invalid/unconfirmed failure latches the mission. External execution and timeout clock are not implemented (explicit stop event only). No scan, physical confirmation, actual planner/actuator or RL high-level policy. `comparison.py` compares traditional and PPO on the unchanged RL-001 environment; it is not an integrated mission comparison. See roadmap for commands and validation boundary.

Comparison UI: `sim2real/web/rl_compare.html` and `rl_compare.js` consume local `compare` reports. No connection to execution topics or APIs; legacy report metrics only, v2 trace replay. See roadmap for commands and test status.
