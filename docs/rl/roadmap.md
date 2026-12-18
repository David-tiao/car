# HRL 研发安排与验收

设计基线见 [总入口](README.md)。负责人角色暂按机械/仿真/算法/嵌入式/联调划分，实际人员由所有者指定；不假定已分配。以下为依赖式计划而非日期承诺。

| ID | 工作包 | 依赖 | 交付及门槛 | 状态 |
| --- | --- | --- | --- | --- |
| RL-001 | 框架验证 | 无 | SB3 训练、模型保存加载、独立评估；见实验记录 | 链路 PASS；非物理策略验收 |
| RL-002A | CAD 资产 | 机械组交付 | Pack and Go + STEP；原始哈希、完整装配清单、无缺件 | BLOCKED：等待 CAD |
| RL-002B | 正式机器人描述 | 002A | URDF/Xacro + visual/collision meshes；真实质量/惯量、TF、关节轴、零位、限位；RViz 人工确认 | NOT_RUN |
| RL-002C | 物理仿真 | 002B | MJCF 整车、麦轮接触、场地、物料、执行器及传感器；前进/横移/旋转、制动、接触与夹持对照 | NOT_RUN |
| RL-003A | 技能合同/任务布局 | 可并行，规则待核验 | 合法 option、状态/动作/终止合同、错误路径、规则 FSM 专家基线 | OFFLINE UNIT PASS; integration pending |
| RL-003B | 导航训练 | 002C + 003A | 传统控制基线、PPO 主线、SAC 对照；同场景/种子、速度及碰撞指标 | NOT_RUN |
| RL-004 | 对位、抓放、码垛技能 | 002C + 003A | 先专家 FSM/BC 可选，再 RL 优化；前后观测和真实完成语义 | NOT_RUN |
| RL-005 | 高层 HRL | 003B + 004 | 冻结技能；高层合法 option 训练、完整两批任务和返航；与固定规则调度对照 | NOT_RUN |
| RL-006 | 域随机化/Sim2Real | 005，实测参数 | 摩擦、质量、延迟、传感噪声等基于测量的范围；独立随机种子与未见场景 | NOT_RUN |
| RL-007 | Pi5 部署 | 可提前做只读/推理，运动依赖 006 | 模型格式/观测一致性、延迟分布、shadow 日志；MCU 双向协议、独立安全及 HIL | NOT_RUN |
| RL-008 | 真实整车验收 | 006 + 007 + 用户授权 | 架空、低速、子技能、整车比赛逐级验收；安全门不可跳过 | NOT_RUN |

## 现在可并行推进

- 等 CAD 期间：确定任务图、技能合同和状态机；核对现有赛规、QR task plan、地图与传感接口；设计基线、固定种子及失败分类。不使用占位 URDF 训练正式模型。
- CAD 到达后：先视觉及运动学审核、再物理校准；不同模型版本必须分开记录。相机和雷达挂载由真实装配与实测确认。
- Pi5 可先读取真实传感数据和记录推理延迟，不发送任何电机命令；真实 UART/电平、资源、命令协议和授权另行确定。

## 实验矩阵与验收

建议起始实验：固定规则 + 传统控制（基线 A）；固定规则 + PPO 技能（B）；固定规则 + SAC 对照（C）；训练高层 + 冻结技能（D）；域随机化（E）。比较同一场地、物料布局、初始状态、控制预算与评分规则，记录计算资源、步数和 wall time。独立测试场景不参与训练、调参和模型选择；拟用至少 3 个训练种子，每个模型至少 100 个独立模拟回合，报告均值、分布/区间、失败分类，最终门槛在实际比赛规则、模型和资源核验后确定。不得用平均奖励代替任务正确性；碰撞、越界、顺序错误、超时、丢料与安全干预单独统计。全场任务必须记录扫码、两批顺序、同色码垛、放置稳定和返航；不允许通过缩短必要确认刷速度。

每次实验记录源码 SHA、CAD/MJCF 哈希、策略/配置版本、依赖、种子、环境类型、训练曲线、评估数据、失败原因与实际命令。复用 TensorBoard；产物留独立 artifact 目录。正式部署另记录 ARM64 推理 P50/P95/P99 延迟、观测年龄、通信丢包、故障注入、停车距离。高风险硬件验证需独立复核及用户授权；仿真不替代实车。

本次仅文档规划，未创建虚假的实现目录、未安装工具、未导入 CAD、未启动训练、未改固件。后续每个开发单元先核验依赖、变更和测试，再更新记录。

## RL-003A offline software increment

Added post-QR mission coordinator and skill request/feedback contract mirroring the firmware 30-action plan (not a physical controller). QR parser accepts color digits 1–6, position digits 1–3, distinct within each group and matching color sets between batches, consistent with Race_ParseTask. Navigation/align/pick/place/stack requests are mock-only; confirmed feedback must match current request. No hardware backend or learned high-level policy. The comparison runs traditional goal-seeking versus existing PPO on the unchanged SIM_SMOKE environment with matched evaluation seeds, records per-episode outcome, reward, steps, model SHA256 and summary JSON. This is a navigation comparison, not an HRL or physics result. Default comparison seed 20000 differs from earlier evaluation seed 10000; no training or comparison executed by this remote edit. Run `python algorithm/rl/dev.py mission-test` and `python algorithm/rl/dev.py compare --model PATH/policy.zip --episodes 100 --seed 20000 --out PATH/compare.json` (fresh output file; existing parent directory). Keep model metadata.json beside policy.zip. Source parity tests, complete skill execution and CAD/MuJoCo remain pending.

Validation: 9/9 standalone Python unit tests PASS and py_compile PASS for mission.py, comparison.py and test_mission.py in the assistant sandbox; their Git blob hashes and the unchanged robot_interface.py hash match the prepared remote tree. Includes 30 tasks/54 mock skill requests, same-color stacking, invalid QR, running/unconfirmed/stale/REAL feedback rejection, explicit stop and traditional action norm. The complete comparison and CLI integration remain NOT_RUN (Gymnasium/SB3 and the user's saved PPO model unavailable here); no physical tests. Firmware parity by source review only, not exhaustive C/Python equivalence testing.

## RL comparison frontend increment

Existing Sim2Real navigation links to `/rl_compare.html`; the page is a separate read-only static report viewer, not a fifth hardware run mode. Select a local compare JSON file (no upload). v2 comparison reports add field_size_m, dt_s, goal and per-step [x,y,yaw] trajectory without changing env or policy inputs/rewards. Legacy reports show metrics only. Same seed paired replay with common simulation time, outcome and aggregate success/steps/reward/outside/timeout. No synthetic results. Open via existing Sim2Real server (ensure it is the RL worktree, not original car), or open HTML directly in browser. No backend, ROS, serial or motor changes. Validation: six pure JavaScript report-parser/summary fixture tests executed successfully in assistant JS environment; actual browser, Python comparison with local PPO weights and full existing frontend regression NOT_RUN. Run `python algorithm/rl/dev.py compare --model PATH/policy.zip --episodes 100 --seed 20000 --out PATH/compare-v2.json` to generate report (new output path). Open `http://127.0.0.1:8080/rl_compare.html` if RL server uses port 8080. Both plots use recorded point pose, not physical footprint or collision geometry.

## RL local report catalog

`sim2real/rl_reports.py` supplies read-only GET /api/rl/reports and /api/rl/report?id=... via the existing server. Scans compare*.json one level below the workspace RL artifact root, newest modification first; skips symlinks and >64 MiB files. Loopback peer and local Host required, exact catalog ID lookup, no arbitrary path input, no upload or robot command. Frontend automatically loads newest and lets users switch history, refresh, or use manual import. Static file mode explains the need for HTTP; missing data has a clear empty state. Start from RL repository root: `python3 sim2real/server.py --host 127.0.0.1 --port 8081`; browse http://127.0.0.1:8081/rl_compare.html. Existing four modes unchanged; do not start another process on an occupied port. Six standalone catalog/handler unit tests PASS in sandbox, including missing folder, path traversal, symlinks, remote/Host rejection and malformed JSON. Browser integration and actual workstation artifact discovery NOT_RUN.

## Car RL Studio layout

The existing `/rl_compare.html` route now uses an isolated responsive stylesheet `rl_studio.css` with a compact experiment selector, core paired metrics, equal-size replay panels, reset and playback speed (0.5/1/2/4x), and collapsed experiment metadata/import, detailed statistics and rules. Clickable native disclosure info controls explain metric definitions and limitations; click outside or Escape closes help. Existing report parser, local-only catalog, source validation, legacy import, simulation trajectories and evaluation logic retained. No physics, new policy, dependency install, or hardware command. Frontend reference catalog in environment.md. Validation: all 22 static/dynamic DOM IDs match unique HTML IDs. Exact remote JS compiled and 10 mock-DOM tests PASS (catalog auto-selection, paired metrics/seed controls, playback, independent completion, speed change, end, reset, legacy report, cleared state, REAL rejection). Tested JS blob 3ca3c31e8d425292b0a53038e9de6ec8bca5cad4. Native disclosure behavior, CSS/layout in actual browser, real reports, and full frontend regression NOT_RUN. Run RL server `python3 sim2real/server.py --host 127.0.0.1 --port 8081` from RL root; browse http://127.0.0.1:8081/rl_compare.html and verify dropdown, collapse/help, replay and legacy reports.

## Sim2Real compact presentation

The shared SIM/TEST/REAL/KEYBOARD index and legacy direct keyboard feedback page load compact_console.css/js after existing modules. Map, main actions, status, warnings and keyboard stop remain visible; native details collapse task material flow, route report, settings directory, TEST panels and keyboard detail metrics/curves/pipeline. Explanations are moved as original DOM nodes into labelled information disclosures only when they have no interactive controls/live IDs/alerts. Existing settings quick link opens the enclosing disclosure; hash targets reveal their ancestors. All existing HTML IDs, server routes, algorithms, ROS2 and motor logic unchanged. CSS/JS are scoped to the legacy presentation and do not affect RL Studio. Actual browser, mobile layout, dynamic panels and full regression require local validation; no claim of physical verification.

Verification: 177 existing index HTML IDs retained exactly; JS syntax compiled. Exact compact_console.js blob 6a1a1e1dce033862787ce32934ee5fb6cc5929d2 passed 22 mock-DOM assertions across four mode fixtures: map-first layout, default folds, original explanation and live-node preservation, settings reveal, ROS quick link, TEST folds and keyboard stop not folded. No full browser or real data test performed. The standalone legacy keyboard page has a compact explanation disclosure, not a complete redesign; separate ULog43 debugger tool is unchanged.

## Compact workbench v2 (user layout feedback)

Replaces the stacked layout with desktop left visual / right data columns, stacked only at <=900px. Field map stays visible, ROS2 map, camera feeds, keyboard velocity graph and mechanism top/side figure are on the left and closed by default except the main field. Right: active keyboard/test control, compact live state and primary metrics; advanced feedback, mechanism controls, settings and reports are disclosures. TEST start/step/run/stop-reset now remain visible (not inside a folded workbench); only its parameters/log fold. Keyboard stop remains visible and is moved before key grid, all original live safety messages retained. No forced clipping or nested scrolling; target default page height <=2 viewport heights at 1440x900 / 1366x768, not a measured claim. Expanded sections and small/mobile displays may exceed this. Original dynamic nodes moved, no controller, API, topic or firmware changes. Browser visual/interaction regression and viewport height measurements pending. CSS/JS cache version incremented.

Validation: exact draft compact_console.js blob d000883ef21742442f9ff11a8b17f7bdadda5bff compiled and passed 34 mock-DOM assertions across SIM/TEST/REAL/KEYBOARD fixtures: column assignment, default closed visuals and settings, original live node preservation, navigation, settings shortcut, TEST reset visibility, and KEYBOARD graph/mechanism separation, primary/advanced metrics and stop visibility. HTML only changes asset query versions. Actual browser rendering and full regression NOT_RUN; remote source cannot be downloaded into the local browser-test container (network unavailable). Two-screen height remains a design target, not verified on user display.

## Linear-inspired shared theme

Canonical four Sim2Real routes and RL comparison now share original neutral design tokens and a quiet desktop navigation rail; existing left visual/right data layout preserved, RL metrics moved to right inspector. Responsive horizontal navigation below 900px. No proprietary Linear code, external assets, dependency or account required. Existing controls, data handlers, map semantics and disclosures retained. See [ui-design.md](ui-design.md). Actual full browser layout and control regression pending.

Validation: unchanged 177 legacy and 22 RL HTML IDs; exact studio_shell.js blob 753e2fa498ceb30d1372c9ac1b67c396dc418f3b compiled and passed 20 mock-DOM assertions (five routes, active navigation, live status node preservation, RL inspector placement, idempotent mount). Network DNS unavailable in the local browser container; complete browser rendering, desktop height and mobile visual regression NOT_RUN. No control backend or firmware changes.

BT10 Motion Telemetry v2: see [bluetooth.md](bluetooth.md) and [ui-design.md](ui-design.md). Archive, metrics, export and motion UI; firmware write/tuning and real validation pending.

Bento + Motion shared visual layer: six canonical workspaces; original presentation-only effects, local motion preference and OS reduced-motion support. See [ui-design.md](ui-design.md). Browser rendering and full regression NOT_RUN.

Verification: exact studio_motion.js blob b2f649db504a8247168923167d18f2735a578dcb compiled and passed 12 mock-DOM checks for default/persisted state, pointer bounds, leave, disable, touch/coarse input, OS override/restore, repeated mount and non-studio exclusion. Three HTML entries preserve IDs and load after studio_shell. Real browser rendering and full regression NOT_RUN.

Motion V2: tested exact new CSS in an isolated Chromium 144 fixture (not full app): animation values changed over time for background/header/nav/perimeter, mock stop geometry and click unchanged, no map tint, off and reduced-motion checks passed. CSS blob expected ac2447b354b3c1f16aa328dcd9d5695baf7e51fc. JS syntax compiled; full real six-page browser regression and hardware NOT_RUN.

## 2026-12-18 · PVM selective migration

Authorized source feat/mujoco-rl-mvp @ dcd45cba2d586def60278d5883995eca6b7c4bde
→ target dev/stm32-linux-rl @ f16ff0f64c4bb4846ceb4bf2e33bac8a93452e39. No
whole-branch merge; preserve target's firmware, ROS adapters, RL-001 contract,
BT10, report catalog and shared Studio theme. Add one local /rl workspace;
canonical 480 mm field nodes; one 2D/3D canvas; independent worker artifacts.
Target artifact root and default 8081 isolate original car. Existing cli
`python algorithm/rl/dev.py ui` preflights existing environment, never installs;
`ui --inspect-only` is explicitly read-only. See [UI](../../sim2real/mujoco_rl/UI.md).
SIL compatibility: single-thread host IRQ-mask shim updated to match target
servo code, target firmware bytes unchanged. Host C synthetic test PASS.
Physical simulator, GUI browser, full physical task, trained policy and hardware
remain NOT_RUN; no deployment or branch-merger acceptance.

Verification in isolated target fixture (Python 3 runtime + Node + host GCC):
97 original sim2real Python tests, 6 legacy report tests, 16 RL-001 contract/
mission tests, 12 MuJoCo HTTP/dummy-worker tests and 10 policy/benchmark/trace
unit tests all PASS (141 total; original four-mode tests included in 97).
Six original/shared JavaScript regression scripts and two new RL mock-DOM/
projection scripts PASS. Both inspect-only CLI entry points served all seven
workspaces and canonical map/report endpoints; training API returned 503.
Enabled server idle API returned 200; graceful SIGTERM PASS. Missing MuJoCo
dependency preflight rejected startup; no dependency installation performed.
SIL host compiler used actual verified target source blobs, 1000 synthetic ticks
and nested mask check PASS. Real browser/physical dynamics, full model training,
hardware, target board build and end-to-end deployment are NOT_RUN. No claim of
full acceptance; complete these gates before merging PVM variants.
