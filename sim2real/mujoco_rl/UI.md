# CAR RL · Sim2Real fifth mode / V0.9

The RL workspace is now part of the original Sim2Real console, not a
standalone website. The page shares the original mode router, topbar and
Car Studio studio_theme.css tokens and shared studio_shell.js rail. Existing Python environment; no
Qt, CDN, npm, camera or ROS dependency for the RL workspace.
Normative references: workplace main f4fb0d95256f65e7d0398a4720485004d36e1fde
and AI_Dev_Standards main 0c70f868e30ccc45f30e959842195f7122782b1f.

From repository root (existing compatible RL interpreter, clean non-ROS shell):
```bash
python algorithm/rl/dev.py ui
```
Open http://car.localhost:8081/rl locally (fallback http://127.0.0.1:8081/rl). Start explicitly, stop via UI or Ctrl+C
in the server terminal. No auto-install, no automatic training on launch.
Interactive browser 3D uses actual MuJoCo geom_xpos/geom_xmat, sizes and RGBA;
CPU perspective projection of boxes/cylinders (not the native MuJoCo renderer).
Native MuJoCo 3D remains a separate window. Training checks prior
baseline, then PPO; only completed training publishes a usable policy.
Training upper budget 2,048–1,000,000 transitions (round down to whole
rollouts); CPU, seed and 1–100 evaluation episodes configurable. Evaluation
uses seed 1000 onward, separate from default training seed 42; overlap with the recorded training seed is rejected. No automatic acceptance.
No pause/resume or checkpoint recovery in V0.1. Stop discards incomplete
policy but preserves logs and telemetry. A single UI instance per artifact
directory and one owned worker; local-only HTTP port 8081 (override with --port), origin and session
token checks on POST; no shell commands or arbitrary model paths from UI.

Local output: ~/workspace/12_artifacts/Car-linux-RL/mujoco_ui/run-<id>/ (config, log, telemetry,
training monitor, completed policy or evaluation). Last 100 run entries;
actual training episode returns, recent-100 success, rolling-20 success and
sampled simulator pose. Before data exists, show missing values, not mock
metrics. CLI artifacts remain separate. State: IDLE → RUNNING → COMPLETE /
FAILED, or STOPPING → STOPPED. Stop requests SIGTERM, escalates after 8s to
owned process group only; host lifecycle/graphics testing pending.

Test: `python sim2real/mujoco_rl/test_ui.py` for stdlib session guards and owned dummy-worker lifecycle;
`node --check sim2real/mujoco_rl/ui/ui.js` for JS syntax;
`bash sim2real/mujoco_rl/run.sh check` for existing simulator baseline.
Acceptance: start console without training; reject invalid budget and double
start; run check; train and observe genuine pose/reward curves; stop; train
to completion and select the produced policy; evaluate 100 episodes, play in
3D, switch pages without changing worker, close and verify no owned process
remains; original CLI, Gazebo and web modes unaffected. Host execution,
rendering, full lifecycle and RL convergence: NOT_RUN at authoring.

## Interactive 3D and grasp replay (V0.2)

Left-drag orbits; right-drag/Shift-drag pans; scroll zooms; follow and focus
operate on the real base position. No camera interaction changes physics.
Explicit scripted demo uses CarPickEnv.step at 20 Hz wall-clock pacing and
publishes all simulation states (initial frame + <=240 steps); successful and
failed demonstrations are both replayable with a slider, pause and 0.25–2x
speed after completion. Choose a completed learned policy to run the same
3D demo; source labels distinguish scripted from policy and live training.
Live training publishes sampled geometry up to about 10 Hz plus terminal
success frames (not every step); fast training may skip transient motions.
A demo is the appropriate mode for inspecting the whole grasp sequence.
Replay is current-run only, stored locally in replay.json; no external data.
The model still uses visual wheels and gated virtual weld, no force closure.
Scene geometry comes from MuJoCo, not from an independent animation.
A sampled success flag is not a learned policy acceptance result.

Additional checks: node sim2real/mujoco_rl/test_scene3d.js; stdlib test_ui.py
includes demo routing and scene availability. Host orbit, replay, native view,
MuJoCo feasibility and PPO convergence remain NOT_RUN until actual tests.

Source checks at 4ae23e4: executed exact scene3d.js in a JS runtime: 4/4 geometry assertions and mocked canvas draw/focus/reset passed. ui.js parsed and all directly referenced DOM IDs exist (not a browser E2E test). Native viewer starts near the robot and holds the final state for five seconds. Python/runtime/GUI acceptance remains NOT_RUN.

## Paired algorithm benchmark (V0.3)

New algorithm comparison page, explicit launch only; select an existing UI PPO
policy and set 1–100 episodes per controller/profile plus start seed. Four
fixed stress profiles: nominal, independent Gaussian relative-position noise
sigma=10mm per axis, 0.8 velocity command gain + 2 policy-step (100ms) delay,
and combined. Delay applies to all five commands; gain to base commands only.
Same per-pair reset and separate deterministic noise RNG stream for scripted
and PPO. Scripted uses the same perturbed observation as PPO, not privileged
true positions; it is a proportional/FSM baseline, NOT the real STM32 PID.
These hypothetical perturbations do not emulate actual roller friction or
sensor calibration. No domain-randomized training or real hardware added.

Report: all successes/failures, Wilson 95% intervals per controller/profile,
mean successful duration, first virtual grasp horizontal error conditional on
having a grasp, and mean return. No statistical superiority claim from
interval overlap. Seed ranges differ from the recorded training seed, but
this is same-distribution held-out seed evaluation, not guaranteed independent
real data. Default 100 episodes per cell = 800 episodes total. No automatic
training or model changes. Saved per-run benchmark.json, benchmark_samples.json
and SHA-256 of policy/model/env/benchmark plus dependency versions; partial
reports retain progress. Stop requests handled by existing worker. No change
to existing training or native/demo controls.

Tests: python sim2real/mujoco_rl/test_benchmark.py (NumPy for disturbance
checks), test_ui.py (stdlib lifecycle/guard), node --check UI JS. Host MuJoCo
benchmark, UI E2E, convergence and real robot remain NOT_RUN.

V0.3 report guard: active benchmark never shows a prior run while loading; report identifies policy run and hash; cancellation/error flushes completed individual samples. JS syntax and direct DOM references verified; Python tests supplied but not executed in the authoring environment.

## Model and deployment lab V0.4

Explicit inspect/infer/export jobs share the existing single worker lifecycle.
Select a trusted completed local UI training run, no uploaded checkpoints or
arbitrary paths. Inspection reads actual actor/critic/other tensors, reports
counts/statistics and displays a selectable matrix heatmap. Offline inference
uses an editable named 19-element simulation state, deterministic PPO predict,
then maps the five clipped actions into body-frame simulation targets. The
virtual latch and true cube state cannot be assumed available on real CAR.

Export follows SB3 2.6 export documentation (https://stable-baselines3.readthedocs.io/en/v2.6.0/guide/export.html)
and PyTorch torch.onnx.export docs, with explicit action clipping and legacy
exporter selection where supported. Optional requirements-export.txt: review
resolver plan and shared environment impact before any install; no automatic
install. Fixed float32 [1,19] -> [1,5], opset 17; graph check, CPU ORT parity
against deterministic SB3 over up to 256 actual simulated states and 64
synthetic vectors; max absolute error <=1e-5. Exported model is only considered
verified when manifest.json is written. Timings are local inference calls,
not Pi5 latency or an end-to-end control cycle. Bundle contains policy.onnx,
contract.json, vectors.json, manifest.json, offline_infer.py, policy_contract.py.
Copy a verified bundle to Pi5 via an operator-controlled transfer, then run
in an existing compatible NumPy/ORT environment:
`python /actual/bundle/offline_infer.py /actual/bundle`.
No ROS publication, GPIO, serial, auto-copy or physical movement. Hash checks
are local integrity, not cryptographic authentication; only use trusted bundles.
No full closed-loop ONNX validation or actual deployment acceptance yet.

Verification: python test_policy_contract.py, python test_ui.py, node --check
ui/ui.js; inspect trusted trained model, run offline inference, export and
repeat vector verification on x86 and ARM64. Actual SB3/ONNX and browser E2E
NOT_RUN at authoring. Reports and bundles remain in local per-run output.

V0.4 review: offline verifier requires exact file inventory, fixed error threshold, input/output names, dimensions and FP32 types, and validates vector count; rejects nonfinite/oversized observations. Model page reports current session jobs only, not a historical report browser. Source JS syntax/DOM checks PASS; Python tests and real export NOT_RUN.

## Domain randomization V0.5 (simulation only)

Training, browser demo and policy evaluation can choose nominal, mild or
stress. Nominal uses unchanged CarPickEnv. DomainEnv samples every reset;
actual mass and diagonal inertia scaled jointly, damping and floor/cube
sliding friction scaled, and world-plane external force applied to base.
MuJoCo documentation on runtime body_mass/body_inertia and mj_setConst:
https://mujoco.readthedocs.io/en/stable/programming/simulation.html#model-changes
Derived constants recomputed using scratch MjData. Original arrays restored
before each reset; no accumulated scaling. Physical floor friction is relevant
to cube contact, not visual wheels. Drive/lateral gains and command FIFO are
effective response perturbations, not a rolling-contact model. Observation
noise on delta/velocity/yaw and per-episode delta bias affect policy inputs
only; success/reward still use simulator truth. Latch remains privileged.

Ranges are centralized in domain_config.py; hypothetical, uncalibrated. UI
selects a preset (locked during jobs). Sampled values shown live; configuration
and completed training episode samples stored in domain_config.json and
domain_samples.jsonl; demo samples in domain_demo.json; evaluation results
include per-episode samples. No new dependencies, no ONNX contract change.
Existing fixed four-profile benchmark unchanged and usable across trained
policies (run separately); no direct two-policy paired report yet. No camera
rendering noise, occlusion, sensor dropout, wheel rollers, force closure,
obstacles, hardware, or SysID added. Domain randomization is not real fidelity.

Test: python test_domain.py plus test_ui.py and prior check; actual randomized
physics and convergence NOT_RUN. Source JS parse and DOM IDs checked.

## STM32F4 offline actuator trace V0.6

Firmware reference at 4b81e93: App/app_runtime.c, Control/Motor.c and
mecanum_chassis.c, Config/race_config.h, Hardware/bsp_servo.c/.h. Read
STM32F4/AGENTS.md and architecture/state/decisions: its authorized firmware
remote/branch differs from this CAR feature branch. No edits under STM32F4,
Keil project, timers, PID, UART or flashing. This is an offline fixture only,
not actual STM32 execution, SIL closed loop or HIL.

A completed browser demo records native 5 ms MuJoCo qvel/ctrl/position,
reconstructs 1 ms signed encoder ticks by interpolation and quantization,
16-bit wrapping, 5 ms speed window and 0.35 low-pass as in Motor.c. LF RF LB
RB; radius .04 m, L=.203 m, 440 pulses/rev, enc_dir + - + -. Wheel speed
is inferred from equivalent chassis motion, not real wheel dynamics. Target
pps is the simulated drive target transformed into body frame, not firmware
ramped target_speed. No actual motor PWM, current or independently measured
encoder. Servo1 target PWM follows 500–2500 us/0–359 deg and provisional
linear jaw-to-0–140 deg conversion, not firmware Servo_Poll trajectory.
Servo2 holder and Servo3 tray absent; no fabricated data. Lift relative
steps -800/12 mm, not actual step count or homing. CSV has 1 ms rows, C header
contains compact 50 ms snapshots for offline host fixtures (not 1 ms input).
UI plots completed latest demo; report paths local. No generated data committed.
Tests: python test_stm32_trace.py, source JS checks, MuJoCo demo acceptance
and host integration pending. No dependencies added.

V0.6 trace metadata identifies run, controller source, profile and seed. PWM target has its own plot; current run only. No historical result silently substituted. Source JS parse and DOM checks passed; local Python/Keil/MuJoCo tests not run.

## Original-C software in the loop (V0.7)

Host-only, explicit scripted or trusted PPO demonstration. Build the original
STM32F4/Control/Motor.c and Hardware/bsp_servo.c from this worktree into a
per-run shared library using cc, with isolated mock HAL registers and a
case-sensitive Motor.h adapter. No target firmware files changed. Fixed
firmware config guard, source hashes, compiler version and synthetic self-test
before physics. Motor_Update at 1 ms; target updates at 10 ms after motor tick;
Servo_Poll at 1 ms (host scheduling choice, not real measured main-loop rate).
Encoder feedback estimated from planar velocity and integrated/quantized at
native 1 ms, original C filter, ramp, PID and CCR output drive an equivalent
wrench. Original ideal base velocity gains/bias disabled. Plant assumption:
2 N per wheel at unit duty minus 2 N/(m/s) resistance, limited to ±2 N; no
identified wheel rotor, back-EMF electrical or contact model. Servo1 actual
C command CCR maps to provisional linear jaw actuator. Stepper equivalent
lift rate 75 mm/s; no original stepper driver, PC7 waveform timing or Servo2/3
mechanics. Virtual weld still used. No domain randomization for SIL yet.

Use '原始 STM32 C 闭环演示' or PPO + STM32 C in policy evaluation; 3D replay
and native 1 ms CSV with original C feedback/ramp/duty/CCR; preview 10 ms.
A successful worker exit is not necessarily successful grasp. Existing PPO
training remains nominal/domain ideal-drive; no SIL training enabled until
feasibility validated. No target hardware connection, ROS, UART, flashing,
physical PWM, firmware branch edits or hardware-in-loop.

Standalone synthetic firmware kernel check (does not need MuJoCo):
`bash sim2real/mujoco_rl/run.sh sil-check`. Requires host cc, original source
and Python stdlib. Acceptance: compile with -Werror, verify sign/5 ms window,
PWM saturation, servo ramp and endpoint; then run a nominal 3D demo and inspect
C PWM, encoder and servo data; compare actual success and trajectory against
ideal drive. Target MCU timing and physical plant remain unvalidated.

## Field and rules (V0.8)

The former separate map page is now a collapsible rules section within training.
The 2D orthographic and 3D perspective views share one canvas, frame and camera controls.
Both legacy planning and RL use the existing installed V5 coordinates from algorithm/car_ws/maps/competition_v1/zones.json;
no duplicate geometry file, new dependency, or backend control mode. The map
shows four yellow keepouts, two start areas, raw disk, storage/processing rings.
The rules are deliberately concise, derived from STM32F4/docs/DECISIONS.md D012
and competition_v1/README.md, not a newly verified official scoring rulebook.
Original PDF item/rule/item.pdf is not decoded in this authoring session.
QR and random obstacles not positioned; field station geometry provisional.
3D overview is a visual-only reference layer, cleared by focus/reset/follow.
It does not add physical obstacles, alter reset/start location or reward, or
implement rule enforcement. Existing single-cube training is unchanged.

## Unified server and map (V0.9, 2026-12-18)

One process, RL variant default port 8081 (original car stays on 8080), seven
workspaces /sim, /test, /real, /keyboard, /rl, /rl_compare.html and /bluetooth.html.
Start from an existing RL environment with the command above; stop only the
known old RL service if port 8081 is occupied. Legacy ui_server.py and run.sh ui
delegate to algorithm/rl/dev.py ui, which verifies actual imports and pip check,
then execs server.py with --enable-rl. ui --inspect-only does not enable a worker. CAR_RL_PYTHON selects the existing
interpreter; no dependency installation. Keep legacy navigation and prior experimental artifacts in place; new MuJoCo
UI runs default to 12_artifacts/Car-linux-RL/mujoco_ui. Explicit --out remains accepted.
Ordinary server startup shows the disabled training work area locally;
launch the registered RL worktree rather than original car. RL-enabled server must bind 127.0.0.1; do not put it
behind a public or LAN reverse proxy. GET requires loopback and an exact
local Host; POST additionally requires same Origin and a session token.
RL task endpoints are /api/rl/*; original /api/rl/reports and /api/rl/report
remain read-only, and legacy /api/scene and ROS feeds are untouched.
The shared field script /assets/field-config.js loads the canonical JSON
directly, not duplicated positional literals. The original planner uses it
for fixed zones and raw disk defaults; adjustable fixtures and obstacles
remain planner-only. The reference map's 480 mm / 5×5 lattice is shared.
The MuJoCo chassis/visual geometry and original planner's conservative
290 × 260 mm envelope remain distinct; no physical parameters, reward,
policy contract, trained model or STM32 firmware were changed.
RL map reference is not a collision model or competition-task simulator.

Offline validation: run test_ui.py, tests/test_four_modes.py,
tests/test_mode_router.js, test_scene3d.js, test_rl_ui.js and JS/Python
syntax checks. Dummy worker tests exercise HTTP start, duplicate rejection,
stop, disabled service, Host/Origin/token rejection and legacy routes.
Actual MuJoCo/PPO, native viewer, hardware, and browser rendering must be
verified in the user's installed environment; no simulated mock metrics
are supplied as real results.

### PVM migration validation

Source dcd45cba2d586def60278d5883995eca6b7c4bde (feat/mujoco-rl-mvp), target base
f16ff0f64c4bb4846ceb4bf2e33bac8a93452e39 (dev/stm32-linux-rl). Selective
source migration; retain all target firmware, Linux, navigation-smoke, report,
BT10, compact UI and design assets. Source feature is not merged into target.
The target servo implementation uses __set_PRIMASK; only the host SIL shim
tracks mask state, including nested restoration, not real interrupt timing.
Target Motor.c and Motor.h exact GBK Git blobs verified before host compilation.
Original-C synthetic 1000-tick check and nested mask restoration PASS; no
physical or firmware flash test. MuJoCo dynamics, training, CAD and hardware
remain NOT_RUN in the assistant environment.
