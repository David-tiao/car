# Car-linux-RL / RL-001

Status: initial **offline-only** training smoke test; not an authorized real-robot controller.
Base: David-tiao/car `917fb303bc301adc274c494c18de6c91b8a68cbd`, branch `dev/stm32-linux-rl`.

## Reuse

- Stable-Baselines3 (DLR-RM, MIT): PPO, model serialization and prediction; no local algorithm fork.
- Gymnasium (Farama, MIT): environment API and spaces.
- Reuse workplace `dl_env` (recorded SB3 2.9.2, Gymnasium 1.4.0). No installation or environment upgrade is performed by this module. MuJoCo 3.3.7 is planned for physics modeling, not used in this smoke test.
- Firmware reference: `STM32F4/Control/mecanum_chassis.h`, `Mecanum_SetBodySpeed` (body x forward, y left, positive yaw CCW). Existing 1 ms / 10 ms scheduling, PID, safety gates and mechanism FSM remain untouched. The current ROS2 telemetry is not evidence of a working bidirectional motor interface.

## One entry point

From the repository root, use the existing environment (or set PY to its actual Python path):

```bash
PY="$HOME/miniconda3/envs/dl_env/bin/python"
OUT="$HOME/workspace/12_artifacts/Car-linux-RL/rl/smoke-$(date +%Y%m%d-%H%M%S)"
"$PY" algorithm/rl/dev.py doctor
"$PY" algorithm/rl/dev.py test
"$PY" algorithm/rl/dev.py train --out "$OUT" --steps 10000 --seed 42
"$PY" algorithm/rl/dev.py eval --model "$OUT/policy.zip" --episodes 20
```

`doctor` reports required versions and importability; `test` runs the pure contract tests and SB3 `check_env`. `train` refuses to reuse an existing output directory and never writes to a default output inside the repository. `eval` uses fixed seeds distinct from the training seed. Load only trusted locally created models. The model and its metadata are local artifacts; do not commit them. CLI exit 0 denotes successful completion of that command; nonzero denotes failure. Use `--help` for arguments. No command opens a serial device, connects to ROS or emits physical commands.

## Smoke contract (not the final real-robot schema)

`car-nav-smoke-v0`: observation `[body_dx/(2.4*sqrt(2)), body_dy/(2.4*sqrt(2)), cos(yaw), sin(yaw)]`; continuous normalized action `[ax,ay,aw]` in [-1,1]. Decode to body twist with planar norm <= 0.2 m/s and angular magnitude <= 0.5 rad/s (simulation constants, not approved real limits). A nominal 2.4 m square uses ideal planar integration at 0.1 s, a 0.5 m target offset, 0.05 m success radius and 200-step cap. Reward = 10 * distance reduction - 0.01 + 5 for success - 5 for crossing the nominal square. No actual wheel contact, footprint, obstacle, camera, lidar, QR, gripper, slip or latency model. This is a framework/contract smoke test, not a competition simulator or deployable policy. Do not deploy its weights to real hardware.

## Verification and handoff (2026-12-01)

- Pure Python contract: seven unit tests PASS in the assistant sandbox (Python 3.13.5); `py_compile` PASS. Covered frame signs, planar norm, nonfinite/out-of-range action, zero motion, observation bounds and outside rejection.
- `doctor`: FAIL in sandbox (SB3, Gymnasium and MuJoCo missing); existing user's `dl_env` not accessible. Gymnasium checker, PPO training/evaluation, firmware build, real sensors, communication, and hardware NOT_RUN. No firmware changes. No claim of training performance.
- Next: verify actual existing ROS2/simulation source and read-only telemetry on Pi, collect calibrated chassis geometry and timestamped sensor samples, build MuJoCo/ROS physics adapter, then compare traditional and PPO policy under matched seeds and safety constraints. Design and independently validate the STM32 communication/watchdog/authorization contract before real motion. Do not relax the firmware calibration gate, change UART resources or enable automatic motion.
- RL source only belongs to the isolated RL branch; no cross-variant merge, no forced push, no firmware flash. Existing STM32 AGENTS.md remains authoritative for the inherited firmware; these offline files do not alter firmware rules.

## First local PPO run (user terminal evidence, 2026-12-01)

- Training reached 10,240 timesteps (requested 10,000, PPO rollout granularity 512); final rollout mean reward 1.05, mean episode length 189, success rate 0.241, throughput 2,663 steps/s. Final explained variance -0.16.
- Independent deterministic evaluation: 20 episodes, 8 successes (40%), mean return 4.660508171500333, schema `car-nav-smoke-v0`, source `SIM_SMOKE`. Model save/load and train/eval chain demonstrated on the user's workstation. Exact local Git HEAD, dependency versions and separate doctor/test logs were not provided; do not mark those as independently verified.
- Decision: offline training integration smoke PASS based on user output; policy quality not accepted, MuJoCo physics and all physical deployment checks remain NOT_RUN. Preserve this run as a baseline, not a deployable model. Next compare fixed-seed traditional and RL policies, and inspect real sensor/telemetry interfaces before defining the physics adapter.

## Second local PPO run (user terminal evidence, 2026-12-01)

- Requested 100,000 steps; completed 100,352 (196 rollouts). Final rollout: success rate 1.0, mean return 9.18, mean episode length 38.2, 2,529 steps/s, reported elapsed time 39 s, explained variance 0.203, action std 0.645.
- Deterministic evaluation: 95/100 successes, mean return 8.598848910173308, `car-nav-smoke-v0`, `SIM_SMOKE`. Compared with first run (8/20 successes), the point estimate is 55 percentage points higher; episode counts differ and only one training seed per run is evidenced. Five failures remain; failure categories are not reported. The user's exact local HEAD, dependency versions, model hash and full logs were not independently verified.
- Decision: RL-001 offline integration is demonstrated and this is the initial 100k-step reference, sufficient to proceed with RL-002 design; no formal policy-quality acceptance or physical deployment authorization. Do not train longer solely to optimize this simplified task. Next: matched-seed traditional goal-seeking comparison, failure diagnostics, inspect/reuse existing robot geometry and simulator assets, then validate a physics/sensor environment and independently verify the real feedback and safety contract. Keep the original model and outputs locally. Hardware, MuJoCo and Pi deployment remain NOT_RUN.
