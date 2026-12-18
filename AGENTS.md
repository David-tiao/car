# Car unified integration — development instructions

Follow [workplace](https://github.com/David-tiao/workplace) and
[AI_Dev_Standards](https://github.com/David-tiao/AI_Dev_Standards), including
AI_scripts and AI_self_verification when applicable. Owner authorized Car-only
PVM-001 exit on 2026-12-18. `integration/car-unified` is a temporary **draft**
for reviewed integration; `main` will be the sole permanent remote branch
only after all gates. See [integration status](docs/INTEGRATION_STATUS.md).
Do not merge main, delete refs, force push, reset/clean user worktrees, or
claim acceptance while required checks are outstanding. Verify exact source
SHAs, rollback tags, scope, and branch head before remote write.

## Modules and boundaries

- STM32F4: existing Keil firmware and planned compatible GCC build; follow
  [firmware AGENTS](STM32F4/AGENTS.md). Preserve hardware resource maps,
  calibration, TIM6 1/10 ms, PID, safety gates and single motion owner. Any
  hardware/protocol resource change, flashing or physical motion requires
  separate explicit authorization and target validation.
- algorithm/car_ws: native ROS2 Humble, Pi5 and PC deployment, Gazebo
  Fortress/Harmonic, camera-based obstacle map, radar and planner. ROS
  simulation, test and real data isolated. See [project README](README.md).
- algorithm/rl + sim2real/mujoco_rl: offline agent and physics experiment,
  not a validated physical robot/CAD. Reuse existing dl_env for compatible
  Python/SB3/Gymnasium/MuJoCo; no install/update without permission. Keep
  weights, data, log and proprietary CAD outside repo. Preserve
  [RL constraints and roadmap](docs/rl/README.md).
- sim2real: common Car Studio UI, 2D/3D canonical map, original planner,
  test/real/keyboard, RL report workspace and read-only BT10;
  `python algorithm/rl/dev.py ui` (port 8081) or `ui --inspect-only`,
  as documented in [RL UI](sim2real/mujoco_rl/UI.md). RL worker is local and
  isolated, not a motor or ROS publisher. Do not relax origin, token,
  loopback or process safety.
- algorithm/pi: standalone CSI test and versioned source deployment;
  no automatic execution/actuator access. [Source sync](algorithm/pi/SOURCE_SYNC.md).
- [Static segment review](algorithm/car_ws/src/car_rule_mission/car_segment_review/README.md):
  simulation-only isolated test, not hardware authorization.

## Verification
Main native deployment remains authoritative. `bash deploy.sh doctor` is
its compatibility entry plus the separately verified LiDAR overlay. Explicit
`build` then `verify` is required before `exec`; no implicit builds.
Use project test commands and verified toolchain, no new environments by
default. Review merge conflicts and changed files in three passes; run
full applicable clean CI, dual architecture/firmware, actual UI, simulator
and hardware gates before release. Record PASS/FAIL/NOT_RUN truthfully;
never treat offline tests as physical validation. Keep current and legacy
artifact roots unchanged until owner approves local migration. 
