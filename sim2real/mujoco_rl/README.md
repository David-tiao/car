# CAR MuJoCo RL MVP (simulation only)

Purpose: train a first policy for approach → close → lift one cube. The existing target firmware, Nav2 and navigation-smoke interfaces are untouched; the Car Studio frontend is integrated. No ROS topics, serial, motor outputs,
or real hardware permissions are used.

Model: 2.4 m square field; nominal body 240×180×50 mm, wheel radius 40 mm,
wheelbase 186 mm, track 220 mm (reference geometry from the source feature branch; Gazebo package is not imported into this PVM variant); four visual
wheels, planar x/y/yaw velocity actuators, lift and two sliding jaws, free cube.
Wheel contact/rollers and true jaw friction are deliberately NOT modeled.
A virtual weld is activated only near the cube, near the low lift pose, and
with both jaws closed. It aligns the cube to the grasp center; it is not
a physical grasp or validated Sim2Real. Masses and mechanism travel are
provisional. No transport/place, obstacle avoidance or full competition task.

Actions: normalized [body vx, body vy, yaw rate, lift position, jaw position].
Translation norm ≤ 0.2 m/s, yaw command ≤ 0.5 rad/s, lift 0–0.15 m.
Physics step 5 ms; policy step 50 ms; horizon 240 actions. Success: virtual
grasp active and cube center ≥0.12 m; boundary failure terminates separately.

From the repo root, in a clean shell with a compatible existing environment
(e.g. dl_env if present and checked):
```bash
bash sim2real/mujoco_rl/run.sh doctor
bash sim2real/mujoco_rl/run.sh check
bash sim2real/mujoco_rl/run.sh view
bash sim2real/mujoco_rl/run.sh train --steps 300000 --seed 42
bash sim2real/mujoco_rl/run.sh evaluate --model /actual/run/policy.zip --seed 1000 --episodes 100
bash sim2real/mujoco_rl/run.sh view --model /actual/run/policy.zip
```
Use CAR_RL_PYTHON to explicitly select an existing interpreter. Do not activate
ROS in this shell. If packages are missing, review dependency resolver plan
and shared-env impact before installing. No automatic install or new env.
Check includes SB3 check_env, deterministic reset, remote-grasp rejection and
10 scripted feasibility episodes (must all succeed before training). Default
training outputs are outside the repo under ~/workspace/12_artifacts/Car-linux-RL/mujoco_cli.
PPO training budget is experimental; no learned success rate promised.
Evaluate on unseen seeds and compare to scripted controller; target ≥90/100
successful lifts before extending to transport. View without --model is
scripted, not trained RL. GUI requires a working local display.
Runtime acceptance pending: authoring environment lacks MuJoCo/Gymnasium/SB3.

## Training UI

Run `python algorithm/rl/dev.py ui` with the verified existing RL interpreter and open http://car.localhost:8081/rl (fallback http://127.0.0.1:8081/rl). The same Car Studio serves the four Sim2Real modes, legacy navigation strategy comparison and BT10 workspace; if port 8081 is occupied, close only the known old RL service. `ui --inspect-only` enables read-only UI without simulation dependencies.
See [UI design, lifecycle and acceptance](UI.md). No automatic training or install.
