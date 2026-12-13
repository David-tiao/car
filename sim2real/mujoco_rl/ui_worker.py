"""Bounded simulation worker. No web, ROS, serial or hardware dependencies."""
import argparse
import json
import signal
import time
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from env import CarPickEnv
from run import check, episode

class Telemetry(BaseCallback):
    def __init__(self, env, directory, budget, stopped):
        super().__init__()
        self.env, self.directory, self.budget = env, directory, budget
        self.stopped = stopped
        self.history = []
        self.episodes = 0
        self.last = 0.0
        self.started = time.monotonic()

    def publish(self, force=False):
        now = time.monotonic()
        if not force and now - self.last < .25:
            return
        self.last = now
        d = self.env.data
        samples = self.history[-100:]
        snapshot = {
            "version": 1, "source": "MUJOCO_SIM", "steps": self.num_timesteps,
            "budget": self.budget, "episodes": self.episodes,
            "fps": self.num_timesteps / max(now-self.started, .001),
            "mean_return": float(np.mean([x["r"] for x in samples])) if samples else None,
            "success_rate": float(np.mean([x["success"] for x in samples])) if samples else None,
            "sample_count": len(samples), "history": self.history[-200:],
            "pose": {"base": d.body("base").xpos.tolist(),
                     "yaw": float(d.qpos[self.env.q["yaw"]]),
                     "hand": d.site("grasp_center").xpos.tolist(),
                     "cube": d.body("cube").xpos.tolist(),
                     "jaw": float(d.qpos[self.env.q["jaw_l"]]),
                     "latched": self.env.latched()}
        }
        write_json(self.directory/"telemetry.json", snapshot)

    def _on_step(self):
        for info in self.locals.get("infos", []):
            if "episode" in info:
                self.episodes += 1
                self.history.append({"step": self.num_timesteps,
                    "r": float(info["episode"]["r"]),
                    "success": bool(info.get("is_success", False))})
                self.history = self.history[-200:]
        self.publish()
        return not self.stopped[0] and self.num_timesteps < self.budget

    def _on_training_end(self):
        self.publish(force=True)

def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False), encoding="utf-8")
    temporary.replace(path)

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["train", "evaluate"])
    p.add_argument("--directory", required=True, type=Path)
    p.add_argument("--steps", type=int, default=300000)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--episodes", type=int, default=100)
    p.add_argument("--model", type=Path)
    a = p.parse_args()
    if not 2048 <= a.steps <= 1000000 or not 0 <= a.seed <= 2147483647 or not 1 <= a.episodes <= 100:
        p.error("resource budget out of range")
    stopped = [False]
    signal.signal(signal.SIGTERM, lambda *_: stopped.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda *_: stopped.__setitem__(0, True))
    directory = a.directory
    if a.mode == "train":
        check()
        if stopped[0]:
            return 130
        env = CarPickEnv()
        monitored = Monitor(env, str(directory/"train"), info_keywords=("is_success",))
        try:
            agent = PPO("MlpPolicy", monitored, seed=a.seed, device="cpu",
                        n_steps=2048, batch_size=64, verbose=1)
            # Whole rollout budget: never exceed the selected upper bound.
            budget = a.steps // 2048 * 2048
            callback = Telemetry(env, directory, budget, stopped)
            # Use SB3's whole-rollout stopping for normal completion; only stop
            # callback early on explicit cancellation.
            callback.budget = budget + 1
            agent.learn(total_timesteps=budget, callback=callback)
            callback.budget = budget
            callback.publish(force=True)
            if stopped[0]:
                return 130
            agent.save(directory/"policy")
            write_json(directory/"result.json", {"status": "TRAINED_NOT_ACCEPTED",
                       "steps": agent.num_timesteps, "seed": a.seed, "policy": "policy.zip"})
        finally:
            monitored.close()
        return 0
    if a.model is None:
        p.error("evaluation requires an explicit local policy")
    agent = PPO.load(a.model, device="cpu")
    env = CarPickEnv()
    results = []
    try:
        for i in range(a.episodes):
            if stopped[0]:
                return 130
            results.append(episode(env, a.seed+i, agent))
            write_json(directory/"evaluation.json", {"completed": len(results),
                "requested": a.episodes, "success_rate": float(np.mean([r["is_success"] for r in results])),
                "mean_return": float(np.mean([r["return"] for r in results])),
                "results": results})
    finally:
        env.close()
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
