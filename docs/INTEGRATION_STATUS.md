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

## Phase 2: partial — RL/UI staged, runtime/build reconciliation in progress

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

All 12 original branch heads have been backed up with exact, verified
lightweight tags under `car-pre-unify-20261218/`. Stage non-destructive
candidates only. Reverify these tags and unchanged source heads immediately
before main cutover, resolve and review all source conflicts, run full clean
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


## Verified rollback refs (12/12)

- `car-pre-unify-20261218/codex/prelim-openmv-stm32` → `7115cf91452153ce67bdc692aea368bf43a619bd`
- `car-pre-unify-20261218/dev/linux-bluetooth-video` → `1b80e0db3b1d96566cefd6586a9eaa13c66e3c0f`
- `car-pre-unify-20261218/dev/static-segment-review` → `c2c46c5d22f52c900039a8f1924c6308e8e9c254`
- `car-pre-unify-20261218/dev/stm32-linux` → `917fb303bc301adc274c494c18de6c91b8a68cbd`
- `car-pre-unify-20261218/dev/stm32-linux-rl` → `be941b82ae1a698fca69a1946378edf4f57fbc6d`
- `car-pre-unify-20261218/docs/arm-design-reference-20261214` → `47b554f9b259f6dabd1e383cab0a51171eba35f3`
- `car-pre-unify-20261218/feat/lidar-region-scan` → `8fa5a7eb1f38bee62bcb6f6e54a961c9700b1688`
- `car-pre-unify-20261218/feat/mujoco-rl-mvp` → `dcd45cba2d586def60278d5883995eca6b7c4bde`
- `car-pre-unify-20261218/feat/pi-auto-deploy` → `fd5f728fdf28798e8ec03b27f9e3e3d1e4158757`
- `car-pre-unify-20261218/feat/pi-source-sync` → `6922222f4b3892b00b450667293be1d23930a377`
- `car-pre-unify-20261218/main` → `02c1cd150bfd6cd4106b1bf6519d7ee6b3d17ce1`
- `car-pre-unify-20261218/test/pi-csi-camera-demo` → `8bef94a8ea7d0dee83747ec7318eb23417a7a06c`

## Phase 2B: Linux build and runtime entry checkpoint (2026-12-18)

Preserve the five divergent main ROS/web startup paths; resolve .gitignore by
restoring the RL OpenSLAM source log exceptions (15 tracked source files),
while retaining generated artifact exclusions. Add a root deployment entry
that delegates the verified native main core and separate radar build; exec
only verifies existing artifacts and sources them; explicit build is separate.
Keep the existing main oneclick lifecycle and migration utility unchanged for
now; porting the old RL wrappers requires native integration tests. Add GCC
CMake/preset/toolchain/linker files matching all 51 Keil C paths; only two
Motor.h case corrections, no control parameters or firmware logic changed.
Root wrapper isolation tests: 4/4 PASS using mock ROS/build commands. Static
C source manifest: 51/51 matched. Ignore/unignore fixture: PASS; host SIL
with exact case-only Motor.c change: 1000 ticks and nested IRQ check PASS.
Linux and MuJoCo smoke CI added; results
pending. Main ROS/Keil/hardware gate and firmware/OpenMV/LiDAR differences
remain under review. No physical launch, firmware flash, shared dependency
changes or local worktree changes.


## Phase 2B clean-checkout CI evidence (2026-12-18)

Exact candidate `5d1bf6cb0877b55b54c56e38885441d2c278adb4`:
- Native PC/ARM64 workflow [50263445204](https://github.com/David-tiao/car/actions/runs/50263445204): SUCCESS on both architectures.
- Offline/ARM GCC/RL workflow [50263445381](https://github.com/David-tiao/car/actions/runs/50263445381): overall FAIL. Original offline job SUCCESS; 53/53 ARM GCC build and link, ARM ELF, no undefined symbols, ELF/HEX/BIN/MAP artifacts PASS (text 141924, data 2628, bss 12304 bytes). No flash.
- RL job dependency install and regression step SUCCESS: 4+1+7+31+97+16+6+25 Python tests (187), 8 JS tests, and 1000 host SIL ticks PASS. MuJoCo physics check did not run: EGL import failed because runner lacks libEGL. Fix CI-only by disabling graphics for physics-only smoke, not changing simulation or lowering test criteria. Re-run required. Keil target and GUI still NOT_RUN.

## Phase 3A: LiDAR read-only preview checkpoint

Select four exact Python blobs from `feat/lidar-region-scan` at
`8fa5a7eb1f38bee62bcb6f6e54a961c9700b1688`: scan_regions.py, fusion_core.py,
preview.py, test_fusion.py. Adapt two documentation files to the current
standalone entrypoints; retain existing main lidar.sh, launch, RViz and
camera-primary policy. No UART, motion bridge or firmware changes.
In isolated fixture: four scanner self-test groups PASS (geometry including
21 ray casts, extrinsic calculation, full-field startup, scene join and
stale/motion gates); 28/28 fusion unittest PASS; synthetic mission ended
READY_PICK with navigation_authorized=false and hardware_authorized=false.
Add tests to full CI. ROS2 runtime, physical scanning and calibration NOT_RUN.
The branch's bidirectional motion link, USART2 change and OpenMV/STM32 mode
contracts remain held for explicit compatible design selection and validation.


## Owner-approved hardware selection (2026-12-18)

Owner selected the existing main hardware and control contract. Retain
main STM32/OpenMV firmware, USART2 logging, USART3 vision, existing motor/PID,
real-time scheduling, calibration and direct-button behavior. Do not activate
RL mission variants, preliminary QR/task gate changes, Pi motion/USART2 mode,
or new serial interfaces. All source versions remain recoverable from the
verified rollback tags, and only selected reviewed offline/read-only code is
integrated. This is a selective integration, not an indiscriminate merge of
all source histories. The separate main Keil project remains the authority.
See [branch audit](INTEGRATION_BRANCH_AUDIT.md) for exact dispositions.

## Phase 3A CI confirmation

Exact candidate `6e2ef3ab2f0e43efcbd592bca0386aba03d7d7e8`:
[offline/GCC/RL workflow](https://github.com/David-tiao/car/actions/runs/50264085463)
SUCCESS for all three jobs; actual MuJoCo scripted 10/10 checks PASS, 2048
PPO timesteps and policy.zip creation PASS on CPU. Short-run execution is not
policy-quality validation. [Native PC/ARM64 workflow](https://github.com/David-tiao/car/actions/runs/50264085439)
SUCCESS for both. [Gazebo Fortress/Harmonic runtime](https://github.com/David-tiao/car/actions/runs/50264085472)
was still running when checked. No physical launch or firmware flash.

## Phase 3B: preliminary SIM-only compatibility and actual browser gate

Select three exact preliminary Gazebo source blobs supporting independent
expected obstacle counts (default 2 unchanged; 1/3 are additional tested SIM
cases); local fixture 14/14 static tests PASS. Existing dedicated loopback
ROS domain 84, simulated time, and /car_gz command namespaces retained.
No STM32 or OpenMV changes from this branch. Add actual Chromium CI smoke
(loopback, blocks all non-read HTTP), checks 7 shared Studio routes,
2D/3D toggle and 7 RL tabs, screenshots; not yet executed at this checkpoint.


## Browser check refinement

Candidate `041285f91f0840243a4471795a9d551950f49934` first real Chromium run
[50264899168](https://github.com/David-tiao/car/actions/runs/50264899168)
failed because the test expected the optional ROS canvas to be visible
while the existing UI intentionally folds its ROS2 details panel. The main
map is `fieldSvg`. Retain the UI; update the browser test to require visible
main map, open the optional panel through its actual summary and require
visible ROS canvas, then close it. No production JavaScript or safety
behavior is modified; rerun the complete browser gate.


Candidate `179b2bf51b2d4350a5747e07f41d93a69bdd16eb` real-browser run
[50265253116](https://github.com/David-tiao/car/actions/runs/50265253116)
completed seven route, 2D/3D, seven RL tab and no-page-error assertions, but
failed the overbroad zero-POST assertion: TEST auto-queries geometry using
POST action=preview and keyboard blur/pagehide emits action=stop. All were
blocked. Source review confirms TEST preview only calls geometry/status under
lock, not start/step/reset. Refine the network guard to permit only that exact
read-only TEST request shape and require HTTP 200. Continue to block every
keyboard intent (including neutral STOP), RL start/stop, scene mutations and
all other non-read actions, and fail on any unexpected attempt. No production
UI, firmware, or safety behavior changes. Rerun actual browser.
