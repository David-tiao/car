# Car original branch disposition — owner-approved single main candidate (2026-12-18)

Formal hardware contract is main `02c1cd150bfd6cd4106b1bf6519d7ee6b3d17ce1`. The owner chose to preserve existing main hardware/control behavior and keep new RL/LiDAR/vision features offline or read-only. All 12 original branch tip snapshots are verified under `car-pre-unify-20261218/<branch>`. These tags must remain; they preserve all commits and omitted source. Branch cleanup is allowed only after release gates and final main validation.

## All source branch differences accounted for

Method: compare each source tree with the shared historical PVM base `4832d131608af300e98e84b211b7992c44ac1e82`, then check each changed leaf path (blob SHA + mode, including absent paths) against the candidate. It is a path-level snapshot disposition, not an ancestry or functionality claim. Counts overlap across branches. Exact means the source value is identical; retained main means the selected main value is unchanged (including absent old-only files), and integrated variant means candidate intentionally uses other reconciled or later code. Main/source tags, not mixed duplicate modules, preserve the omitted code.

| source branch | changed paths vs base | exact in candidate | main retained / tag-only | reconciled/superseded |
|---|---:|---:|---:|---:|
| `codex/prelim-openmv-stm32` | 328 | 297 | 27 | 4 |
| `dev/linux-bluetooth-video` | 249 | 189 | 51 | 9 |
| `dev/static-segment-review` | 303 | 298 | 0 | 5 |
| `dev/stm32-linux` | 249 | 189 | 51 | 9 |
| `dev/stm32-linux-rl` | 330 | 269 | 51 | 10 |
| `docs/arm-design-reference-20261214` | 297 | 292 | 0 | 5 |
| `feat/lidar-region-scan` | 347 | 294 | 46 | 7 |
| `feat/mujoco-rl-mvp` | 342 | 319 | 0 | 23 |
| `feat/pi-auto-deploy` | 306 | 301 | 0 | 5 |
| `feat/pi-source-sync` | 299 | 292 | 0 | 7 |
| `test/pi-csi-camera-demo` | 302 | 297 | 0 | 5 |

## Hardware contract verification

- 2915 union STM32 C/header/assembly/ioc/Keil project paths: 2913 identical to main; two include-case-only changes verified earlier: `STM32F4/Control/Motor.c`, `STM32F4/Control/mecanum_chassis.h`. CMake/toolchain/linker are separate compatibility build assets.
- All 4 tracked active OpenMV `openmv_all` files identical to main.
- Main USART2 logger maintained, no Pi motion bridge/adapter or alternate race/visual protocol integrated. Older tasks, direct-key alternatives, tests tied to those variants, and calibration documents remain in source tags; they are not accepted production behavior.
- Existing main native ROS and oneclick lifecycle retained; root deploy wrapper reuses main verified build and radar overlay. Source-branch cache-based wrappers and motion-start integrations archived instead of creating duplicate launch flows.
- MuJoCo UI feature differences superseded by the registered RL migration and unified Studio; PC/ARM, Pi lifecycle and static review preserved; OpenSLAM source restored; supplemental LiDAR scanner/fusion and provisional Gazebo changes use offline/SIM-only contracts.

## Non-identical source paths — explicit dispositions

### codex/prelim-openmv-stm32

Snapshot: `7115cf91452153ce67bdc692aea368bf43a619bd`. Rollback: `car-pre-unify-20261218/codex/prelim-openmv-stm32`.

Main retained (or not imported; full source remains in tag):

- `STM32F4/App/app_pick_fsm.c`
- `STM32F4/App/app_race.c`
- `STM32F4/App/app_race.h`
- `STM32F4/App/race_fsm.c`
- `STM32F4/App/race_fsm.h`
- `STM32F4/App/race_task_plan.c`
- `STM32F4/App/race_ui.c`
- `STM32F4/Config/race_config.h`
- `STM32F4/Hardware/vision.c`
- `STM32F4/Hardware/vision.h`
- `STM32F4/docs/HARDWARE_VERIFICATION.md`
- `STM32F4/tests/race/stubs/config.h`
- `STM32F4/tests/race/test_app.c`
- `STM32F4/tests/race/test_race.c`
- `STM32F4/tests/race/test_task_gate.c`
- `algorithm/car_ws/bash/test_stm32_host_all.sh`
- `algorithm/car_ws/src/car_rule_mission/STM32_FSM_REALVIEW_LAB.md`
- `algorithm/car_ws/src/car_rule_mission/test_stm32_fsm_realview.py`
- `algorithm/car_ws/src/car_stm32_bridge/src/ulog43_bridge_node.cpp`
- `algorithm/openmv/docs/README.md`
- `algorithm/openmv/openmv_all/config.py`
- `algorithm/openmv/openmv_all/main.py`
- `algorithm/openmv/openmv_all/tools.py`
- `algorithm/openmv/tests/test_v4_electrical_contract.py` — source-only archive
- `algorithm/openmv/tests/test_v4_qr_contract_http.py` — source-only archive
- `sim2real/labs/test_stm32_fsm_lab.py`
- `sim2real/web/test_stm32_fsm_workbench.js`

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `STM32F4/docs/CHANGELOG_AI.md`
- `STM32F4/docs/PROJECT_STATE.md`

### dev/linux-bluetooth-video

Snapshot: `1b80e0db3b1d96566cefd6586a9eaa13c66e3c0f`. Rollback: `car-pre-unify-20261218/dev/linux-bluetooth-video`.

Main retained (or not imported; full source remains in tag):

- `STM32F4/App/app_pick_fsm.c`
- `STM32F4/App/app_pick_fsm.h`
- `STM32F4/App/app_race.c`
- `STM32F4/App/race_fsm.c`
- `STM32F4/App/race_fsm.h`
- `STM32F4/App/race_task_plan.c`
- `STM32F4/App/race_ui.c`
- `STM32F4/App/race_ui.h`
- `STM32F4/Config/race_config.h`
- `STM32F4/Hardware/bsp_servo.c`
- `STM32F4/Hardware/bsp_servo.h`
- `STM32F4/Hardware/bsp_stepper.c`
- `STM32F4/Hardware/bsp_stepper.h`
- `STM32F4/Hardware/vision.c`
- `STM32F4/Hardware/vision.h`
- `STM32F4/README.md`
- `STM32F4/docs/ARCHITECTURE.md`
- `STM32F4/docs/CAR_LINUX_CALIBRATION.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_JOINT_TEST.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_RULE_REVIEW.md` — source-only archive
- `STM32F4/docs/RACE_QR_README.md`
- `STM32F4/docs/uart_protocol.md`
- `STM32F4/tests/race/stubs/board.h`
- `STM32F4/tests/race/stubs/config.h`
- `STM32F4/tests/race/test_app.c`
- `STM32F4/tests/race/test_race.c`
- `STM32F4/tests/race/test_task_gate.c`
- `STM32F4/tests/ulog/config.h`
- `algorithm/car_ws/bash/car_runtime.py` — source-only archive
- `algorithm/car_ws/bash/car_runtime.sh` — source-only archive
- `algorithm/car_ws/bash/competition_v6_viewer.py`
- `algorithm/car_ws/bash/lidar.sh`
- `algorithm/car_ws/bash/organize_web_ros.py`
- `algorithm/car_ws/bash/repair_car_ws_lidar.sh`
- `algorithm/car_ws/bash/web.sh`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/ai_manager.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/competition_v6_viewer.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/start_oneclick.sh`
- `algorithm/openmv/docs/CAR_LINUX_V4_PROTOCOL.md` — source-only archive
- `algorithm/openmv/docs/OpenMV_V4_电控协议对齐.md`
- `algorithm/openmv/docs/OpenMV_视觉算法与运行流程.md`
- `algorithm/openmv/docs/README.md`
- `algorithm/openmv/docs/STM32_V4_QR_TEST_WEB.md`
- `algorithm/openmv/openmv_all/config.py`
- `algorithm/openmv/openmv_all/main.py`
- `algorithm/openmv/openmv_all/serial.py`
- `algorithm/openmv/openmv_all/tools.py`
- `algorithm/openmv/tests/__init__.py`
- `algorithm/openmv/tests/servo_test.py` — source-only archive
- `docs/README.md`
- `sim2real/start_ros_bridge.sh`

Reconciled/superseded by integrated candidate:

- `.gitignore`
- `STM32F4/AGENTS.md`
- `STM32F4/CMakeLists.txt`
- `STM32F4/CMakePresets.json`
- `STM32F4/LINUX_BUILD.md`
- `STM32F4/cmake/arm-gcc.cmake`
- `STM32F4/docs/CHANGELOG_AI.md`
- `STM32F4/docs/PROJECT_STATE.md`
- `deploy.sh`

### dev/static-segment-review

Snapshot: `c2c46c5d22f52c900039a8f1924c6308e8e9c254`. Rollback: `car-pre-unify-20261218/dev/static-segment-review`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`

### dev/stm32-linux

Snapshot: `917fb303bc301adc274c494c18de6c91b8a68cbd`. Rollback: `car-pre-unify-20261218/dev/stm32-linux`.

Main retained (or not imported; full source remains in tag):

- `STM32F4/App/app_pick_fsm.c`
- `STM32F4/App/app_pick_fsm.h`
- `STM32F4/App/app_race.c`
- `STM32F4/App/race_fsm.c`
- `STM32F4/App/race_fsm.h`
- `STM32F4/App/race_task_plan.c`
- `STM32F4/App/race_ui.c`
- `STM32F4/App/race_ui.h`
- `STM32F4/Config/race_config.h`
- `STM32F4/Hardware/bsp_servo.c`
- `STM32F4/Hardware/bsp_servo.h`
- `STM32F4/Hardware/bsp_stepper.c`
- `STM32F4/Hardware/bsp_stepper.h`
- `STM32F4/Hardware/vision.c`
- `STM32F4/Hardware/vision.h`
- `STM32F4/README.md`
- `STM32F4/docs/ARCHITECTURE.md`
- `STM32F4/docs/CAR_LINUX_CALIBRATION.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_JOINT_TEST.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_RULE_REVIEW.md` — source-only archive
- `STM32F4/docs/RACE_QR_README.md`
- `STM32F4/docs/uart_protocol.md`
- `STM32F4/tests/race/stubs/board.h`
- `STM32F4/tests/race/stubs/config.h`
- `STM32F4/tests/race/test_app.c`
- `STM32F4/tests/race/test_race.c`
- `STM32F4/tests/race/test_task_gate.c`
- `STM32F4/tests/ulog/config.h`
- `algorithm/car_ws/bash/car_runtime.py` — source-only archive
- `algorithm/car_ws/bash/car_runtime.sh` — source-only archive
- `algorithm/car_ws/bash/competition_v6_viewer.py`
- `algorithm/car_ws/bash/lidar.sh`
- `algorithm/car_ws/bash/organize_web_ros.py`
- `algorithm/car_ws/bash/repair_car_ws_lidar.sh`
- `algorithm/car_ws/bash/web.sh`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/ai_manager.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/competition_v6_viewer.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/start_oneclick.sh`
- `algorithm/openmv/docs/CAR_LINUX_V4_PROTOCOL.md` — source-only archive
- `algorithm/openmv/docs/OpenMV_V4_电控协议对齐.md`
- `algorithm/openmv/docs/OpenMV_视觉算法与运行流程.md`
- `algorithm/openmv/docs/README.md`
- `algorithm/openmv/docs/STM32_V4_QR_TEST_WEB.md`
- `algorithm/openmv/openmv_all/config.py`
- `algorithm/openmv/openmv_all/main.py`
- `algorithm/openmv/openmv_all/serial.py`
- `algorithm/openmv/openmv_all/tools.py`
- `algorithm/openmv/tests/__init__.py`
- `algorithm/openmv/tests/servo_test.py` — source-only archive
- `docs/README.md`
- `sim2real/start_ros_bridge.sh`

Reconciled/superseded by integrated candidate:

- `.gitignore`
- `STM32F4/AGENTS.md`
- `STM32F4/CMakeLists.txt`
- `STM32F4/CMakePresets.json`
- `STM32F4/LINUX_BUILD.md`
- `STM32F4/cmake/arm-gcc.cmake`
- `STM32F4/docs/CHANGELOG_AI.md`
- `STM32F4/docs/PROJECT_STATE.md`
- `deploy.sh`

### dev/stm32-linux-rl

Snapshot: `be941b82ae1a698fca69a1946378edf4f57fbc6d`. Rollback: `car-pre-unify-20261218/dev/stm32-linux-rl`.

Main retained (or not imported; full source remains in tag):

- `STM32F4/App/app_pick_fsm.c`
- `STM32F4/App/app_pick_fsm.h`
- `STM32F4/App/app_race.c`
- `STM32F4/App/race_fsm.c`
- `STM32F4/App/race_fsm.h`
- `STM32F4/App/race_task_plan.c`
- `STM32F4/App/race_ui.c`
- `STM32F4/App/race_ui.h`
- `STM32F4/Config/race_config.h`
- `STM32F4/Hardware/bsp_servo.c`
- `STM32F4/Hardware/bsp_servo.h`
- `STM32F4/Hardware/bsp_stepper.c`
- `STM32F4/Hardware/bsp_stepper.h`
- `STM32F4/Hardware/vision.c`
- `STM32F4/Hardware/vision.h`
- `STM32F4/README.md`
- `STM32F4/docs/ARCHITECTURE.md`
- `STM32F4/docs/CAR_LINUX_CALIBRATION.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_JOINT_TEST.md` — source-only archive
- `STM32F4/docs/CAR_LINUX_RULE_REVIEW.md` — source-only archive
- `STM32F4/docs/RACE_QR_README.md`
- `STM32F4/docs/uart_protocol.md`
- `STM32F4/tests/race/stubs/board.h`
- `STM32F4/tests/race/stubs/config.h`
- `STM32F4/tests/race/test_app.c`
- `STM32F4/tests/race/test_race.c`
- `STM32F4/tests/race/test_task_gate.c`
- `STM32F4/tests/ulog/config.h`
- `algorithm/car_ws/bash/car_runtime.py` — source-only archive
- `algorithm/car_ws/bash/car_runtime.sh` — source-only archive
- `algorithm/car_ws/bash/competition_v6_viewer.py`
- `algorithm/car_ws/bash/lidar.sh`
- `algorithm/car_ws/bash/organize_web_ros.py`
- `algorithm/car_ws/bash/repair_car_ws_lidar.sh`
- `algorithm/car_ws/bash/web.sh`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/ai_manager.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/competition_v6_viewer.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/start_oneclick.sh`
- `algorithm/openmv/docs/CAR_LINUX_V4_PROTOCOL.md` — source-only archive
- `algorithm/openmv/docs/OpenMV_V4_电控协议对齐.md`
- `algorithm/openmv/docs/OpenMV_视觉算法与运行流程.md`
- `algorithm/openmv/docs/README.md`
- `algorithm/openmv/docs/STM32_V4_QR_TEST_WEB.md`
- `algorithm/openmv/openmv_all/config.py`
- `algorithm/openmv/openmv_all/main.py`
- `algorithm/openmv/openmv_all/serial.py`
- `algorithm/openmv/openmv_all/tools.py`
- `algorithm/openmv/tests/__init__.py`
- `algorithm/openmv/tests/servo_test.py` — source-only archive
- `docs/README.md`
- `sim2real/start_ros_bridge.sh`

Reconciled/superseded by integrated candidate:

- `.gitignore`
- `AGENTS.md`
- `STM32F4/AGENTS.md`
- `STM32F4/CMakeLists.txt`
- `STM32F4/CMakePresets.json`
- `STM32F4/LINUX_BUILD.md`
- `STM32F4/cmake/arm-gcc.cmake`
- `STM32F4/docs/CHANGELOG_AI.md`
- `STM32F4/docs/PROJECT_STATE.md`
- `deploy.sh`

### docs/arm-design-reference-20261214

Snapshot: `47b554f9b259f6dabd1e383cab0a51171eba35f3`. Rollback: `car-pre-unify-20261218/docs/arm-design-reference-20261214`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`

### feat/lidar-region-scan

Snapshot: `8fa5a7eb1f38bee62bcb6f6e54a961c9700b1688`. Rollback: `car-pre-unify-20261218/feat/lidar-region-scan`.

Main retained (or not imported; full source remains in tag):

- `STM32F4/App/app_race.c`
- `STM32F4/App/app_runtime.c`
- `STM32F4/App/motion_link.c` — source-only archive
- `STM32F4/App/motion_link.h` — source-only archive
- `STM32F4/App/pi_motion_adapter.c` — source-only archive
- `STM32F4/App/pi_motion_adapter.h` — source-only archive
- `STM32F4/App/race_fsm.c`
- `STM32F4/App/race_fsm.h`
- `STM32F4/Config/app_mode.h`
- `STM32F4/Core/Inc/stm32f4xx_it.h`
- `STM32F4/Core/Src/stm32f4xx_it.c`
- `STM32F4/Hardware/bsp_uart_router.c`
- `STM32F4/Hardware/pi_uart2_port.c` — source-only archive
- `STM32F4/Hardware/pi_uart2_port.h` — source-only archive
- `STM32F4/Hardware/vision.c`
- `STM32F4/Hardware/vision.h`
- `STM32F4/MDK-ARM/GongChuangSai.uvprojx`
- `STM32F4/tests/pi_motion/qr_gate.c` — source-only archive
- `STM32F4/tests/pi_motion/qr_gate.h` — source-only archive
- `STM32F4/tests/pi_motion/stubs/bsp_ulog.h` — source-only archive
- `STM32F4/tests/pi_motion/stubs/mecanum_chassis.h` — source-only archive
- `STM32F4/tests/pi_motion/stubs/race_config.h` — source-only archive
- `STM32F4/tests/pi_motion/test_mode_contract.py` — source-only archive
- `STM32F4/tests/pi_motion/test_motion_link.py` — source-only archive
- `STM32F4/tests/pi_motion/test_pi_adapter.c` — source-only archive
- `STM32F4/tests/pi_motion/test_pi_adapter.py` — source-only archive
- `STM32F4/tests/pi_motion/test_pi_session.py` — source-only archive
- `STM32F4/tests/race/test_app.c`
- `STM32F4/tests/race/test_race.c`
- `STM32F4/tests/race/test_uart.c`
- `algorithm/car_ws/bash/competition_v6_viewer.py`
- `algorithm/car_ws/bash/lidar.sh`
- `algorithm/car_ws/bash/preview.rviz`
- `algorithm/car_ws/bash/test_all_offline.sh`
- `algorithm/car_ws/maps/competition_v1/fusion_stage/MOTION_BRIDGE.md` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/motion_bridge_core.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/motion_bridge_node.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/motion_link.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/motion_serial.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/pi_session.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/test_c_peer.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/fusion_stage/test_motion_bridge.py` — source-only archive
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/main.py`
- `algorithm/car_ws/maps/competition_v1/oneclick_stage/oneclick_preview.rviz`
- `algorithm/openmv/openmv_all/config.py`
- `algorithm/openmv/openmv_all/main.py`

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/maps/competition_v1/fusion_stage/README.md`
- `algorithm/car_ws/maps/competition_v1/lidar_stage5/REGION_SCAN.md`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`

### feat/mujoco-rl-mvp

Snapshot: `dcd45cba2d586def60278d5883995eca6b7c4bde`. Rollback: `car-pre-unify-20261218/feat/mujoco-rl-mvp`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`
- `sim2real/README.md`
- `sim2real/docs/FOUR_MODES.md`
- `sim2real/mujoco_rl/README.md`
- `sim2real/mujoco_rl/UI.md`
- `sim2real/mujoco_rl/run.py`
- `sim2real/mujoco_rl/run.sh`
- `sim2real/mujoco_rl/sil/controller.c`
- `sim2real/mujoco_rl/sil/stm32f4xx_hal.h`
- `sim2real/mujoco_rl/sil_bridge.py`
- `sim2real/mujoco_rl/test_ui.py`
- `sim2real/mujoco_rl/ui/index.html`
- `sim2real/mujoco_rl/ui/scene3d.js`
- `sim2real/mujoco_rl/ui/ui.css`
- `sim2real/mujoco_rl/ui/ui.js`
- `sim2real/mujoco_rl/ui_server.py`
- `sim2real/server.py`
- `sim2real/web/index.html`
- `sim2real/web/mode_router.js`

### feat/pi-auto-deploy

Snapshot: `fd5f728fdf28798e8ec03b27f9e3e3d1e4158757`. Rollback: `car-pre-unify-20261218/feat/pi-auto-deploy`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`

### feat/pi-source-sync

Snapshot: `6922222f4b3892b00b450667293be1d23930a377`. Rollback: `car-pre-unify-20261218/feat/pi-source-sync`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`
- `algorithm/pi/SOURCE_SYNC.md`
- `sync_pi.sh`

### test/pi-csi-camera-demo

Snapshot: `8bef94a8ea7d0dee83747ec7318eb23417a7a06c`. Rollback: `car-pre-unify-20261218/test/pi-csi-camera-demo`.

Reconciled/superseded by integrated candidate:

- `.github/workflows/offline_keyboard_stm32.yml`
- `.gitignore`
- `algorithm/car_ws/src/car_gazebo/launch/sim_nav.launch.py`
- `algorithm/car_ws/src/car_gazebo/scripts/follow_locked_route.py`
- `algorithm/car_ws/src/car_gazebo/tests/test_scene.py`

