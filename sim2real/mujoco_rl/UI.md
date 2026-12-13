# CAR RL Console / V0.1

Design reference (visual inspiration, independently written):
David-tiao/digital_twin dev/tremor-ui @ ebbd622a7fb9101ac8131ec1792d7e9655a9b0d0,
handlab/theme.qss and docs/ui-preview.md. Dark Tremor layout, 224px sidebar,
status header, metric cards and chart panels. Browser UI reuses the project's
existing Python environment; no Qt, CDN, npm, camera or ROS dependency.
Normative references: workplace main f4fb0d95256f65e7d0398a4720485004d36e1fde
and AI_Dev_Standards main 0c70f868e30ccc45f30e959842195f7122782b1f.

From repository root (existing compatible RL interpreter, clean non-ROS shell):
```bash
bash sim2real/mujoco_rl/run.sh ui
```
Open http://127.0.0.1:8765/ locally. Start explicitly, stop via UI or Ctrl+C
in the server terminal. No auto-install, no automatic training on launch.
Native 3D playback is a separate MuJoCo window; the live canvas is a 2D
projection of real simulator state, not a video. Training checks prior
baseline, then PPO; only completed training publishes a usable policy.
Training upper budget 2,048–1,000,000 transitions (round down to whole
rollouts); CPU, seed and 1–100 evaluation episodes configurable. Evaluation
uses seed 1000 onward, separate from default training seed 42; overlap with the recorded training seed is rejected. No automatic acceptance.
No pause/resume or checkpoint recovery in V0.1. Stop discards incomplete
policy but preserves logs and telemetry. A single UI instance per artifact
directory and one owned worker; local-only HTTP port 8765, origin and session
token checks on POST; no shell commands or arbitrary model paths from UI.

Local output: ~/.local/state/car/mujoco_ui/run-<id>/ (config, log, telemetry,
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
