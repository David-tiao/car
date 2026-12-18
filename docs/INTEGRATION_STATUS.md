# Car unified integration — draft (2026-12-18)

Owner approved exiting Car PVM-001, with main as the final sole remote branch.
All original branch heads and local worktrees remain intact during integration.
The private workplace project registry records authorization and transition.
Do not merge this draft to main, close source PRs as merged, delete refs, change
hardware resources, flash or command motion before the applicable review/gates.

## Phase 1: verified independent source snapshots

Base: main `02c1cd150bfd6cd4106b1bf6519d7ee6b3d17ce1`.
Merge Git histories of `feat/pi-auto-deploy` at `fd5f728fdf28798e8ec03b27f9e3e3d1e4158757`
(includes CSI demo and source sync) and `dev/static-segment-review` at
`c2c46c5d22f52c900039a8f1924c6308e8e9c254`. The 9 + 6 added or modified paths
are disjoint from each other and RL-only changes. Their exact Git blob SHA
values were verified. No other source paths modified in phase 1.

Hardware-free isolated fixture results (not a clean full-repository run):
- Pi auto lifecycle: 1/1 PASS (mock SSH/SCP/systemctl; 10 scenarios).
- CSI demo: 7/7 PASS (mock camera).
- Segment executor: 31/31 PASS (no motor authorization).
- 3 shell syntax checks and 6 Python AST checks PASS.
- Actual Pi SSH/CSI, ROS2 topics, full CI, firmware builds and physical
  deployment: NOT_RUN.

## Phase 2: partial — RL/UI staged, runtime/firmware held

Source: `dev/stm32-linux-rl` at
`be941b82ae1a698fca69a1946378edf4f57fbc6d`. Common ancestor
`4832d131608af300e98e84b211b7992c44ac1e82`. Linux and Bluetooth branches
are ancestors. Main-only 120 changed paths, RL-only 153, jointly changed
177 of which 171 already identical and 6 different (path + mode + blob).
Six divergent paths:
- .gitignore
- algorithm/car_ws/bash/competition_v6_viewer.py
- algorithm/car_ws/bash/lidar.sh
- algorithm/car_ws/bash/repair_car_ws_lidar.sh
- algorithm/car_ws/bash/web.sh
- sim2real/start_ros_bridge.sh

Preserve main's proven native deployment/environment, ELF verification,
Gazebo, path overrides, and source safety. RL's cache bootstrap currently
auto-builds when no cache exists and chooses a different runtime; reconcile
explicit build and start behavior before integrating it. Preserve RL UI and
legacy reports/BT10. Review the 38 RL-only STM32 paths against the existing
Keil project, Linux CMake manifest, calibration/safety gates, and host tests.
No blanket ours/theirs on firmware or runtime. The 45 MuJoCo feature paths
were previously migrated into RL; review differences and avoid duplicate edits.

## Phase 3: pending — LiDAR and preliminary OpenMV/STM32

Review PR #19's actual firmware/motion-link changes, not merely its read-only
title. Review codex/prelim-openmv-stm32 separately for overlaps with RL and
hardware/protocol compatibility. Camera-based obstacle mapping remains
the selected primary design; no unapproved actuator behavior. The arm-doc
branch has no net source changes and remains historical.

## Release and cleanup gates

Rollback tags for all 12 original heads are planned, not created yet; the
available GitHub connector does not expose a tag-write endpoint. Stage
non-destructive candidates only. Before main cutover, create and verify
all exact tags, resolve and review all source conflicts, run full clean
checkout CI and acceptance including native x86_64/ARM64, ROS/Gazebo,
both STM32 toolchains, real MuJoCo training/UI, and relevant hardware tests
under owner control. Only then merge main and verify remote, close/retire
old PRs appropriately, and remove the redundant remote branches after
confirming tags. No local worktree removal, reset, clean, force push, or
artifact migration in this task. NOT_RUN is not ACCEPTED.

## Phase 2A: selective RL/UI source checkpoint (2026-12-18)

80 exact paths from the registered RL source (algorithm/rl, docs/rl,
Sim2Real) now staged on the draft branch. Preserve all main ROS startup
scripts, host telemetry/keyboard autostart fixes, Gazebo, and every byte
of existing STM32F4 firmware in this checkpoint. No other variant-history
merge claim yet; the Linux runtime/firmware and six divergent paths remain
pending. Existing artifact paths and port 8081 retained during transition;
no local migration or system change. The unified UI remains offline-only
for training; /rl and original /rl_compare.html and BT10 share Studio.

Cross-check in a separate limited source fixture: 188 files from the prior
RL fixture, relevant differences replaced with exact main blob bytes;
all 80 phase 2A paths already exact. The baseline main Motor.c source
was reconstructed from connector UTF-8 into GB18030 and Git SHA-1 verified
against `43ec425986910259c5607c30e09aaf5de9603c2c`. No repo firmware bytes changed.

- 97 original Sim2Real, 16 RL-001, 6 legacy reports, 12 HTTP/dummy worker,
  10 benchmark/policy/trace Python tests: 141/141 PASS.
- 8 JavaScript regression scripts: PASS.
- Host SIL with MAIN firmware Motor.c and bsp_servo.c: 1000 synthetic ticks
  and nested interrupt-mask check PASS; not a real board test.
- MuJoCo/Gymnasium/SB3/Torch absent, arm-none-eabi-gcc/ROS2 absent.
  Chromium executable wrapper present but actual binary missing. Real
  training, GUI browser, full clean-checkout CI, dual firmware build and
  physical validation: NOT_RUN. No dependency installation.
