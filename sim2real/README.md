# Sim2Real — Smart Transport Robot Digital Twin (V13)

**启动：** `car` · **工作目录：** `~/Desktop/car/sim2real` · **访问：** `http://127.0.0.1:8080/`

## 目录分工（保持原有启动命令）

- `server.py` / `launcher.py` / `web_mode_gateway.py` / `web_mode_runner.py`：网站、路由、TEST/REAL 数据隔离与启动总控；保持原路径。
- `start_*.sh` / `start_server_windows.bat`：原公开启动入口原地保留；内部指向对应模块。
- `keyboard/`：WASDQE、ROS2 本地回环、反馈、离线故障仿真及看门狗。
- `bridges/`：ROS2 里程计 / 可视化 / 键盘反馈 / TEST 数据桥接。
- `cameras/`：OpenMV USB、OpenMV 设备示例、Pi5 CSI 摄像头上传。
- `labs/`：任务码、FSM、地图和通信验收、ULog43 分析等试验工具。
- `tests/`：原有 Python / Node 回归用例；`web/`：所有四种模式共用的前端；`data/`：运行时状态与配置（未迁移）。
- `docs/`：四模式说明、键盘与 TEST 操作手册；`archive/`：旧 JS 与历史备份快照（内容原样保留，不参与运行）。

从仓库根目录运行 `bash algorithm/car_ws/bash/test_all_offline.sh` 进行无硬件回归；`car`、`bash sim2real/start_server.sh`、`bash sim2real/start_ros_visualization.sh` 等原有入口不变。历史文档 `docs/README_LEGACY.txt` 中的旧文件路径请以上面的分类为准。

## 设备状态

目前实体小车：STM32F4 + OpenMV H7 Plus。理想结构：STM32F4 + OpenMV + 树莓派 5（ROS2）+ 77° 摄像头 + 未来接入的激光雷达。**雷达和真实 `/odom` 通信尚需硬件联调**。

## 主要模式

- **模拟运行：** 5×5 蛇形编号、2 个障碍、A* / Dijkstra / D* Lite、二维码、转盘、抓取、伸缩机构、作业阶段动画。
- **实车实时运行：** ROS2 `/odom` 速度及轨迹、RViz 风格二维雷达地图、TF、Nav2 路径、OpenMV 和树莓派摄像头。没有反馈时显示离线。
- **人工训练（仅模拟）：** 开启后点击安全目标点行驶；W/A/S/D 平移、Q/E 转向、G 夹爪、R 伸缩、空格停车。不会将控制指令发给真正的车。

## 底盘调试与误差

在「实时轨迹误差 · 麦克纳姆完整调试台」中展开两大面板：

1. **实时偏差分析：** 利用已配准的 `/odom` 位置与规划折线，计算横向偏差 RMS、P95、最大值、航向偏差 RMS，并绘制曲线。参考速度差值不是闭环跟踪误差，也不能当作真实定位误差。
2. **完整 ULog43 调试台：** 原始 `kart_log_view_mecanum_v4(1).html` 的六个页面和工具均保留，支持历史 CSV 导入、回放、四轮、PID、波形、数据质量、通道标定、轨迹配准、停车分析；也可导入来自网页的具名列 `/odom` 记录。当前录制中没有的四轮或 PID 数据显示「未记录」，不补零伪造。

完整调试网页：`http://127.0.0.1:8080/tools/mecanum_debugger.html`。

## 理想数据流

```text
STM32F4 编码器/状态 → 树莓派 5 串口驱动（待对接）
  → ROS2 /odom + TF → 局域网 DDS → Ubuntu ROS2 桥接
  → /api/telemetry → 浏览器实车轨迹 / 误差分析 / CSV
OpenMV / Pi5 JPEG → HTTP 视频接口 → 浏览器实时双画面
雷达（后续） → /scan → ROS2 可视化桥接 → 网页激光图层
```

## Ubuntu 使用

```bash
# 终端 1：网页
car

# 终端 2：已接通 ROS2 后
cd ~/Desktop/car/sim2real
source /opt/ros/humble/setup.bash
bash start_ros_visualization.sh

# 状态检查
curl -s http://127.0.0.1:8080/api/build
curl -s http://127.0.0.1:8080/api/telemetry
```

**安全：** 实车模式为监控模式。网页人工训练不会向 STM32 或 `/cmd_vel` 发送控制；实体控制功能需后续审查硬件协议、紧急停止、通信失联自动停车、限速与赛事禁止遥控等要求。


## 四运行集（新增）

原 `car` 快捷命令保持不变：打开首页即纯模拟，页面导航可访问 `/sim`、`/test`、`/real`、`/keyboard`。
测试和实车通过不同的 `/api/test/*`、`/api/real/*` 传输数据；`keyboard` 使用原有 WASDQE 交互面板。Ubuntu 本机打开 `/keyboard` 时，网站自动启动现有的 PC ROS2 发布节点与网页反馈订阅节点，使用 `/car/teleop/local_test_twist`（`TwistStamped`），网页按实际 ROS2 回环数据渲染紫色 MOCK 小车，动画按浏览器刷新率更新。需要 ROS2 Humble，缺失时查询 `/api/keyboard/autostart`；可设置 `CAR_KEYBOARD_AUTOSTART=0` 禁用自动启动。**这不意味着 STM32 已连接，实体 UART TX/电机控制仍禁用。**

原 `/cmd_vel` 独立只读观察器保留为旧代码兼容，但**不再是 `/keyboard` 默认页面或默认通信路径**。
完整启动及验收步骤见 `sim2real/docs/FOUR_MODES.md`。

## RL 分支简洁界面

SIM / TEST / REAL / KEYBOARD 共用地图优先布局：核心状态与操作常显，设置、任务流程、诊断及 TEST 实验按需展开；点击 i 查看说明。Car RL Studio 仍从导航进入。仅表现层变化，原数据接口、模式隔离和安全约束保持不变。RL 本地启动：`python3 sim2real/server.py --host 127.0.0.1 --port 8081`（从 RL 仓库根目录执行），浏览 `/sim`、`/test`、`/real`、`/keyboard`、`/rl_compare.html`。不要将旧车的快捷命令误用于 RL 工作树。

### MuJoCo 强化学习工作区（PVM-001 正式 RL 变体）

在 `~/workspace/05_project_github/Car-linux-RL` 的 **dev/stm32-linux-rl** 分支，从仓库根目录以已有兼容 Python 执行：

```bash
"$HOME/miniconda3/envs/dl_env/bin/python" algorithm/rl/dev.py ui
```

打开 http://car.localhost:8081/rl（备用 http://127.0.0.1:8081/rl）。同一服务、Car Studio 灰色主题和七工作区导航：/sim、/test、/real、/keyboard、/rl、/rl_compare.html、/bluetooth.html。既有 RL-001 导航策略对比及 BT10 只读页面保留。8081 与原版 car 的 8080 隔离。若仅查看页面、不启动训练，使用 `ui --inspect-only`；普通本机 server 启动不会启用训练。训练/实车接口隔离，不允许公网代理。产物位于 `~/workspace/12_artifacts/Car-linux-RL/mujoco_ui`，既有 RL-001 报告路径不变。见 [MuJoCo UI](mujoco_rl/UI.md)。
