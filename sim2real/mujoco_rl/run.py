"""Headless check, PPO train, evaluation, or GUI playback. No ROS/serial I/O."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.monitor import Monitor
from env import CarPickEnv

def episode(env, seed, policy=None, viewer=None):
    obs, _ = env.reset(seed=seed)
    if viewer is not None:
        with viewer.lock():
            viewer.cam.lookat[:] = env.data.body("base").xpos + np.array([.12, 0, .10])
            viewer.cam.distance = 1.05
            viewer.cam.azimuth = 140
            viewer.cam.elevation = -30
        viewer.sync()
    total = 0.
    for _ in range(env.horizon):
        a = env.scripted_action() if policy is None else policy.predict(obs, deterministic=True)[0]
        obs, reward, done, truncated, info = env.step(a)
        total += reward
        if viewer is not None:
            if not viewer.is_running():
                return None
            viewer.sync()
            time.sleep(.05)
        if done or truncated:
            # Geometry is consumed by the UI, not the scalar evaluation report.
            return {"seed": seed, "return": total, "steps": env.steps,
                    **{k: v for k, v in info.items() if k != "terminal_scene"}}
    raise RuntimeError("episode exceeded horizon")

def check():
    env = CarPickEnv()
    check_env(env, warn=True)
    obs, _ = env.reset(seed=7)
    assert np.array_equal(obs, env.reset(seed=7)[0])
    for _ in range(20):
        env.step([0, 0, 0, -1, 1])
    assert not env.latched(), "remote grasp must fail"
    results = [episode(env, i) for i in range(10)]
    assert all(r["is_success"] for r in results), results
    assert not env.reset(seed=7)[0][14], "reset must release latch"
    print(json.dumps({"check": "PASS", "scripted": results}, indent=2))

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["check", "train", "evaluate", "view"])
    p.add_argument("--steps", type=int, default=300000)
    p.add_argument("--episodes", type=int, default=30)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--out", type=Path, default=Path.home()/"workspace/12_artifacts/Car-linux-RL/mujoco_cli")
    p.add_argument("--model", type=Path)
    args = p.parse_args()
    if args.steps <= 0 or args.episodes <= 0:
        p.error("steps and episodes must be positive")
    if args.mode == "check":
        check()
        return
    env = CarPickEnv()
    if args.mode == "train":
        check()
        # Unique output directory; never overwrite an existing experiment.
        out = args.out / time.strftime("run-%Y%m%d-%H%M%S")
        out.mkdir(parents=True, exist_ok=False)
        monitored = Monitor(env, str(out/"train"), info_keywords=("is_success",))
        agent = PPO("MlpPolicy", monitored, seed=args.seed, device="cpu",
                    n_steps=2048, batch_size=64, verbose=1)
        agent.learn(total_timesteps=args.steps)
        agent.save(out/"policy")
        print("MODEL:", out/"policy.zip")
        return
    agent = PPO.load(args.model, device="cpu") if args.model else None
    if args.mode == "view":
        import mujoco.viewer
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            result = episode(env, args.seed, agent, viewer)
            print(result, flush=True)
            # Hold the final pose briefly; mouse camera controls still work.
            until = time.monotonic() + 5
            while result is not None and viewer.is_running() and time.monotonic() < until:
                viewer.sync()
                time.sleep(.05)
        return
    results = [episode(env, args.seed+i, agent) for i in range(args.episodes)]
    print(json.dumps({"policy": str(args.model) if agent else "scripted",
                      "episodes": len(results),
                      "success_rate": float(np.mean([r["is_success"] for r in results])),
                      "mean_return": float(np.mean([r["return"] for r in results])),
                      "results": results}, indent=2))

if __name__ == "__main__":
    main()
