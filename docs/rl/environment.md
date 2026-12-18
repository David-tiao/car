# 开源工具与 CAD 转换工作流

## 工具选择（2026-12-01）

以下登记上游项目链接，不 vendoring、不安装、不自动运行外部脚本；正式引入前检查许可证、固定 tag/commit、依赖兼容、来源与可重复安装，记录实际验证结果。

| 工具 | 上游项目 | 角色与采用状态 |
| --- | --- | --- |
| FreeCAD | [FreeCAD/FreeCAD](https://github.com/FreeCAD/FreeCAD) | Linux STEP 导入、零件测量、网格导出；待安装/核验 |
| RobotCAD / OVERCROSS | [drfenixion/freecad.robotcad](https://github.com/drfenixion/freecad.robotcad) | FreeCAD ROS2 机器人描述工作台；优先候选，待实测 |
| SW2Robot | [jsk-ros-pkg/solidworks_urdf_exporter2](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2) | Windows SolidWorks 提取 graph.json 与网格；Linux 可编辑、build/export；备选 |
| 经典 SW2URDF | [ros/solidworks_urdf_exporter](https://github.com/ros/solidworks_urdf_exporter) | Windows SolidWorks 插件；备选 |
| SW2URDF Pro | [osrbot/solidworks_urdf_exporter_pro](https://github.com/osrbot/solidworks_urdf_exporter_pro) | 社区增强版，待核验实际兼容与许可证；备选 |
| FreeCAD SolidWorks plugin | [djbarrow/freecad_solidworks_plugin](https://github.com/djbarrow/freecad_solidworks_plugin) | 原生 SLDPRT/SLDASM 导入候选；必须核对零件缺失与装配位置 |
| sld2step | [dsandall/sld2step](https://github.com/dsandall/sld2step) | 无 SolidWorks 的离线 STEP 转换候选；不得假定完整兼容 |
| Stable-Baselines3 | [DLR-RM/stable-baselines3](https://github.com/DLR-RM/stable-baselines3) | 复用 PPO/SAC/DQN 等算法和模型接口；RL-001 已训练评估 |
| Gymnasium | [Farama-Foundation/Gymnasium](https://github.com/Farama-Foundation/Gymnasium) | 环境合同、spaces、reset/step；RL-001 已使用 |
| MuJoCo | [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) | 物理引擎；目标版本以现有环境实际核验为准 |
| PyTorch | [pytorch/pytorch](https://github.com/pytorch/pytorch) | SB3 计算与推理后端 |
| TensorBoard | [tensorflow/tensorboard](https://github.com/tensorflow/tensorboard) | 实验指标可视化，后续接入 |
| ROS2 / RViz | [ros2/ros2](https://github.com/ros2/ros2), [ros2/rviz](https://github.com/ros2/rviz) | 实车消息与机器人模型预览；复用已有 car_ws |
| Arena RosNav RL | [Arena-Rosnav/rosnav-rl](https://github.com/Arena-Rosnav/rosnav-rl) | 导航观测、奖励、全向移动策略参考；非整车 HRL 即插即用实现 |
| DRL Robotics SAC PPO | [Rishikesh0523/DRL_Robotics_SAC_PPO](https://github.com/Rishikesh0523/DRL_Robotics_SAC_PPO) | 麦轮 RL 参考候选，待许可证/源码核验 |
| ARGOS | [JorgeEspiau/argos-robot](https://github.com/JorgeEspiau/argos-robot) | 移动操作机器人集成参考，非完整 RL 框架 |

参考上游说明：[RobotCAD README](https://github.com/drfenixion/freecad.robotcad/blob/main/README.md)、[SW2Robot README](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2/blob/main/README.md)、[SB3 PPO](https://stable-baselines3.readthedocs.io/en/master/modules/ppo.html)、[MuJoCo modeling](https://mujoco.readthedocs.io/en/stable/modeling.html)。版本不是最新版本承诺。

## CAD 交付及转换

1. 机械组：SolidWorks Pack and Go 保存完整 SLDASM、SLDPRT、子装配与引用件；另导出保留装配层级的 STEP AP242/AP214。提供零件材料/质量属性、关节零位、实测行程与传感器安装位置。保留原始文件及哈希，不上传未经授权 CAD。
2. Linux 首选 STEP -> FreeCAD -> RobotCAD -> URDF/Xacro + visual/collision meshes。原生文件只通过候选插件或 sld2step 尝试，检查装配树、包络、缺件、变换与尺度；若不完整请机械组重导 STEP，或 Windows SW2Robot extract 后传 graph.json 和网格。不要把可读取文件等同于转换成功。
3. CAD 毫米转 URDF 米；统一 base_link +X 前、+Y 左、+Z 上；按刚体合并固定零件，手工校核关节轴、零位、旋向、限位、质心、惯量、网格比例和光学坐标。视觉高精网格与碰撞简化几何分别管理。闭链夹爪不能直接等同 URDF 树，按真实传动建立 mimic/约束并在物理引擎校验。
4. RViz2 人工确认装配、关节运动、TF；实际测量包络、质量、质心、制动、相机/雷达外参。现有 V0.1 是占位拓扑，不可作正式训练模型。
5. 由验收后的 URDF 派生 MJCF，补足 free base、地面、麦轮接触/滚子或验证过的等效接触模型、驱动限幅与延迟、摄像头、雷达、IMU、编码器、夹爪/物料接触和比赛场地；验证自由度与姿态对应。URDF 导入成功不等于物理正确。

## 环境和资产

复用 workplace 已登记的 dl_env（RL-001 要求 SB3 2.9.2、Gymnasium 1.4.0；真实安装版本仍需 doctor 记录），不修改第三方源码、不重复克隆、不盲目升级。ROS2 与 Conda 依赖隔离；Pi ARM64 单独核验推理运行时。新工具安装、系统升级单独授权。原始 CAD、解压目录、FreeCAD 工程、导出资产、训练权重、数据及日志存放独立 artifact 根下，CAD 子目录建议 original/extracted/freecad/exported。正式仓库只收经批准、可追溯的模型描述和必要网格；保留第三方许可，不提交私有设计或大模型。

当前只登记上游资源和流程；FreeCAD/RobotCAD 等未安装、未克隆、未实际转换。

## 前端开源参考与采用边界

- [Lichtblick](https://github.com/Lichtblick-Suite/lichtblick)：机器人工作台布局、可折叠面板、时间轴设计参考。
- [Rerun](https://github.com/rerun-io/rerun)：未来多模态记录与三维回放候选。
- [Three.js](https://github.com/mrdoob/three.js) / [URDF Loaders](https://github.com/gkjohnson/urdf-loaders)：真实 CAD 验收后浏览器模型渲染候选。
- [ECharts](https://github.com/apache/echarts)：未来多实验图表候选；TensorBoard 仍负责训练监控。
- [mjswan](https://mjswan.readthedocs.io/en/latest/)：浏览器 MuJoCo/策略推理参考；不假定与 SB3 权重直接兼容。
- [Viser](https://github.com/viser-project/viser)：Python 三维可视化备选。

Car RL Studio 当前为本仓库原创 HTML/CSS/JS 工作台，复用已有本地实验 API；上述仅设计参考与待评估依赖，未引入第三方源码、包、CDN、许可证或另建仓库。正式采用前按环境规范核验。现阶段无需新 Node/React 环境，避免为单一页面重复建立前端工程。

## Car Studio visual standard

User selected Linear-inspired restrained UI. See [ui-design.md](ui-design.md) for reference links, original design tokens, shared layout and validation requirements.
