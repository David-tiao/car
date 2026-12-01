# AI 维护变更日志

## Car-linux 2026-12-01：官方舵机API基准测试
- 按OpenMV 5.0.0文档重写独立SG90测试：默认裸板P7原生Servo，可选P8或machine.PWM，去掉默认软件PWM；主机语法与四组合模拟PASS，板端NOT_RUN。正式程序不变。

## Car-linux 2026-12-01：舵机接口与供电诊断
- 用户报告舵机不动；新增疑似下方P1接口的软件脉冲和P1/P9高低电平测量模式，默认P9保持不变。主机实际执行语法及六种模式模拟均PASS；实机诊断NOT_RUN。不修改比赛程序或引脚分配。

## Car-linux 2026-12-01：SG90大幅台架诊断
- 用户反馈小幅测试不动并确认型号SG90；独立测试扩大至1000–2000µs，每位置2s，高电平用pyb.udelay，打印GPIO映射。实际执行主机语法、900个模拟脉冲及两路备用原生模式测试均PASS；板端NOT_RUN。仅适用于支持该脉宽的空载位置舵机，不改正式程序。

## Car-linux 2026-12-01：按实物扩展板修正舵机测试
- MV LCD Rev6 上方SERVO3丝印P9，H7 Plus P9无原生PWM；独立测试默认P9 GPIO软件脉冲，保留裸板P7/P8备选。主机语法及450个模拟脉冲/原生序列PASS，板端/LCD共存NOT_RUN；禁止部署为正式main.py。

## Car-linux 2026-12-01：相机俯仰舵机台架测试
- 在现有 OpenMV tests 目录增加用户授权的独立测试，有限脉宽和两轮动作；正式四文件、STM32、通信协议与安全门不变。主机语法/模拟序列 PASS；板端 NOT_RUN。

## Car-linux 2026-12-01：视觉入口统一与文档精简
- 唯一正式视觉源为 algorithm/openmv/openmv_all；旧三文件目录及早期说明保留历史身份。精简正式部署、标定及联合测试入口。现有构建与27项主机入口已指向正确源；未修改程序、参数、旧目录及测试，未重跑构建/实机。

## Car-linux 2026-12-01：标定资料减负

- 复核命题解析第3–25页、当前正式配置及机械视图，区分规则/已有源码/软件推导/必须实测。保留现场最少机械数据与原始图像，J矩阵由软件组计算；指出地图环距与外围净空问题，未修改运行时参数。文档检查完成，构建、测试、烧录和实车 NOT_RUN。

## Car-linux 2026-11-30 CL-SW-REV-001 整改

- SW-01/02：当前会话探测与启动代号、1 s 失联锁存；停车冻结三路舵机并锁住升降脉冲，修正停止升降时误关车槽舵机定时器的问题。
- SW-03–05：扫码完成/搜索取消、观测退出、累计进度均关联确认、有界重传；确认终态后才结束比赛。
- SW-06/07：正确工位的放后偏差单独记录，仅在标定安全窗内允许降级。运行时检查短时投影包络，底盘进展按接近当前目标计算。
- SW-08：在现有测试文件内接入正式协调器、夹取状态机、OpenMV V4 与合成反馈。27 个场景覆盖报告 T01–T08，原有六组回归通过。ULog 的测试授权固定在主机配置中。
- 全量 GCC Debug 构建产物与验证边界见 PROJECT_STATE；未烧录，保持出厂标定门关闭。

## Car-linux 2026-11-30：规则静态复核及资料
- 三份校赛标定、联调、V4分类文档；扫码失败收回姿态再移动，15s无进展和持续打滑保护、相机重启故障；实测四边非对称包络与启动前全名义路线预检。配置仍未标定；编译、测试、烧录NOT_RUN。

## Car-linux 2026-11-30：静态复核

- 限制低速段为最终接近，局部纠偏使用单独到位容差；相机车槽观察按升降/夹爪旋转/车槽顺序执行。空环除数字外检查物料候选，优先当前帧几何。未运行构建和测试。

## Car-linux 2026-11-30：最小完整比赛事件链

- 现有app_race统一协调QR、外围导航、相机升降/旋转观测、局部视觉纠偏、24次抓放、6次跨区行驶和回区；匹配的OpenMV V4观察协议，实测证据才推进计数；码垛使用标定高度偏移并保持升降回零总步数，原料合爪前新增确认门。
- 真实姿态、视野、路线与高度仍待标定，未授权运动。用户要求集中联调：编译、测试、烧录、实车 NOT_RUN。

## Car-linux 2026-11-30：外围路线

- 新增固定外围腿、QR有限三点搜索、工位横向搜索、局部纠偏和基于里程计的矩形包络检查，保留初始坐标和任务码；未启用未标定路线，控制器/PID不变。构建、测试、实车 NOT_RUN。

## Car-linux 2026-11-30：启动与任务计划

- PE0 松手分类、一区/二区一次启动；配置安全门默认关闭。修正第二批重复暂存动作，更新测试预期。用户要求集中联调，本轮构建和测试 NOT_RUN；未修改机械/PID/硬件资源。

本文件记录 AI 参与的工程维护变更。提交记录只描述已经落地的内容；实机验证状态以 `docs/PROJECT_STATE.md` 和 `docs/HARDWARE_VERIFICATION.md` 为准。

## 已有重构记录

- `25a4b84`：建立架构基线、模块职责和重构前后对照文档。
- `9a78477`：将视觉通信与数字圆环控制解耦，保留旧二维码和 `#SEQ` 兼容。
- `37b1865`：让主机测试自动发现 GCC，并支持显式配置编译器。
- `4aa031f`：整理历史资产，清理死代码和测试桩。
- `791c252`：补充架构、接口和验收文档。
- `a59690b`：修正文档尾部格式，保持验收报告可读。

## 长期维护系统

- `a3a4e30`：新增根目录 `AGENTS.md`，规定上下文恢复、最小修改、测试状态、硬件参数保护和本地提交规则。
- 当前维护单元：新增 `docs/PROJECT_STATE.md` 和本日志，记录真实工程状态、风险、测试限制和下一位 AI 的交接信息。
- 当前维护单元：新增 `docs/ARCHITECTURE.md` 和 `docs/DECISIONS.md`，固定目录职责、实时链路、状态机、UART/底盘控制权和长期设计决策。
- 当前维护单元：新增 `docs/HARDWARE_VERIFICATION.md` 并更新 `README.md`，集中记录实机验收边界和长期维护入口。
- `54e31cd`：从 `MDK-ARM/GongChuangSai.uvprojx` 移除仅含注释的 `Hardware/main_example.c` 无效引用，保留历史文件但不再参与正式构建。
- 当前维护单元：同步旧验收文档中的 Keil 引用统计和工程清理说明，使其与当前 76 个引用一致。
- `673abab`：首次确认 GitHub 远程仓库和开发分支权限，将本地 `refactor/architecture-v2` 推送并验证两端 SHA 一致；新增 `tools/commit_and_push.ps1`，并更新自动提交/推送规则与版本同步状态。
- `a00371d`：修正自动同步脚本对 Git 正常推送输出的显示，并记录首次脚本驱动的 `SYNC PASS`。
- 当前维护单元：验证自动同步脚本的成功、敏感文件拒绝和无变化 `NOOP` 场景；`tests/race`、`tests/ulog` 和脚本语法检查均通过。
- 当前维护单元：将 `app_mode.h` 和 `race_config.h` 物理迁移到 `Config/`，同步 Keil 工程路径、IncludePath、主机测试 IncludePath 和相关文档；控制算法、引脚、PID 与配置参数未修改。

## Config 迁移最终验收（2026-11-17）

提交：本次文档验证提交（不在提交内容中自引用当前 SHA）
范围：`tests/race/run.ps1`、`tests/ulog/run.ps1`、`MDK-ARM/GongChuangSai.uvprojx`、`docs/PROJECT_STATE.md`
原因：完成 Config 迁移阶段的最终电脑端验收，确认不进入下一阶段迁移。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 76 个文件引用、路径存在性、重复引用和 `../Config` IncludePath 静态检查 PASS；Keil/Arm BUILD SKIP（工具链不存在）。
实机：NOT_RUN；Config 阶段标记为 COMPLETE。

## Keil 编译与自动测试验收（2026-11-17）

提交：本次编译验收文档提交（不在提交内容中自引用当前 SHA）
范围：`docs/PROJECT_STATE.md`、`docs/CHANGELOG_AI.md`
原因：记录已定位的 Keil/Arm 工具链、命令行编译结果和主机测试结果。
验证：`D:\keil\UV4\UV4.exe -b MDK-ARM\GongChuangSai.uvprojx -j0 -o <build-log>` PASS；ArmCC V5.06 update 5 (build 528)，0 Error、0 Warning；`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS。
实机：NOT_RUN；未执行烧录和硬件在线调试，未修改业务代码。

## Control 阶段：Motor 模块迁移（2026-11-17）

提交：本次 Motor 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/Motor.c`、`Hardware/Motor.h` → `Control/Motor.c`、`Control/Motor.h`；Keil IncludePath；race/ulog 测试 IncludePath；架构文档
原因：按 Control 层物理迁移计划整理轮毂电机速度环模块。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；迁移路径、旧路径清理、Keil 文件引用和 `../Control` IncludePath 静态检查 PASS；`git diff --check` PASS。
实机：NOT_RUN；未修改函数接口、PID、硬件参数或控制算法。

## Control 阶段：Mecanum chassis 模块迁移（2026-11-17）

提交：本次 Mecanum chassis 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/mecanum_chassis.c`、`Hardware/mecanum_chassis.h` → `Control/mecanum_chassis.c`、`Control/mecanum_chassis.h`；Keil 工程路径；架构和 IMU/圆环文档路径
原因：按 Control 层物理迁移计划整理麦轮运动学、里程计和位置 PID 执行模块。
验证：迁移路径、旧路径清理、Keil 文件引用和主机 IncludePath 静态检查 PASS；待本单元完成后运行 `tests/race/run.ps1`、`tests/ulog/run.ps1` 并记录结果。
实机：NOT_RUN；不修改运动学、位置 PID、轮径、轮距或函数接口。

## Control 阶段：Navigation 模块迁移（2026-11-17）

提交：本次 Navigation 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/nav.c`、`Hardware/nav.h` → `Control/nav.c`、`Control/nav.h`；Keil Control 分组；IMU 和项目文档路径
原因：完成 Control 层指定的导航辅助模块物理迁移。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 76 个文件引用、Control 分组 6 个文件、路径存在性和重复引用静态检查 PASS；Keil 命令行编译 PASS，ArmCC V5.06 update 5 (build 528)，0 Error、0 Warning。
实机：NOT_RUN；不修改导航算法、阈值、硬件参数或函数接口。

## Control 阶段完成（2026-11-17）

本阶段指定的 `Motor.c/h`、`mecanum_chassis.c/h` 和 `nav.c/h` 均已迁移到 `Control/`，Keil 工程已拆出独立 `Control` 分组，主机测试依赖已加入 `-IControl`。本阶段完成后停止，未开始第三阶段 BSP 迁移。

## Control 反向依赖解除（2026-11-17）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Control/nav.c`、`Control/nav.h`、`Control/mecanum_chassis.c`、`Control/mecanum_chassis.h`、`Hardware/app_runtime.c`、`Hardware/app_square.c`、`Hardware/display_nav.c`、`Hardware/display_nav.h`
原因：解除 Control 对 `app_imu.h` 和 `bsp_oled.h` 的反向依赖，保持姿态、复位和调试显示行为。
验证：Control 无上述两个头文件或对应 IMU 调用；`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；`git diff --check` PASS；Keil 完整编译 PASS（ArmCC V5.06 update 5，0 Error、0 Warning）。
实机：NOT_RUN；未修改 PID、运动学、IMU 算法、TIM6 周期、UART 或安全门。

## 记录格式

后续每个独立单元使用以下字段追加：

```text
提交：<commit id>
范围：<文件或模块>
原因：<问题或目标>
验证：<命令及 PASS/FAIL/SKIP/NOT_RUN>
实机：<NOT_RUN / 已完成的具体硬件验证>
```

## App 阶段：比赛业务模块物理迁移（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Hardware/` 下 12 对业务源文件迁移到 `App/`；`MDK-ARM/GongChuangSai.uvprojx`；`tests/race/run.ps1`；`tests/ulog/run.ps1`
原因：建立独立 App 物理目录，保持公开接口、比赛状态机、协议、控制参数和实时周期不变。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 77 个文件引用、路径存在性和重复引用检查 PASS；UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；`git diff --check` PASS。
实机：NOT_RUN；`app_stepper_drive.c`、`bsp_d36_cmd.c`、`bsp_ulog.c`、`vision.h` 对 App 的既有反向依赖保留为后续解耦风险。

## Hardware 阶段：职责整理与依赖优化（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Hardware/bsp_ulog.c/.h`、`Hardware/vision.c/.h`、`Hardware/bsp_d36_cmd.c/.h`、`Hardware/app_stepper_drive.c`、`Config/stepper_config.h`、`App/app_runtime.c`、`App/app_stepper_openloop.h`、测试和 Keil 工程引用
原因：解除明确的 Hardware→App 反向依赖，保留硬件资源、协议、日志通道和实时周期。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；工程路径/重复引用、Hardware→App 依赖和 UART 回调唯一性检查 PASS；`git diff --check` PASS。
实机：NOT_RUN；未修改 IMU 底层驱动、Motor、TIM6/TIM8、UART 资源、GPIO/PWM/编码器映射或控制参数。

## 网页调试台迁移衔接文档（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`docs/AI_HANDOFF.md`、`docs/PROJECT_STATE.md`
原因：为迁移到另一个工程提供可直接接续的网页文件清单、构建方式、交互能力、ULog43 通道定义、运动学假设、限制和验证边界。
验证：`node viewer/build.cjs` PASS；临时使用 `field_assets/logs/log0_kart.csv` 运行 `node viewer/test.cjs` PASS；`git diff --check` PASS。
实机：NOT_RUN；本单元只新增迁移文档，没有修改固件或网页业务代码。
