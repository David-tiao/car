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
from scene import capture_scene, write_json
from domain_env import make_env
from domain_config import PROFILES, config as domain_config

class Telemetry(BaseCallback):
    def __init__(self, env, directory, budget, stopped):
        super().__init__()
        self.env, self.directory, self.budget = env, directory, budget
        self.stopped = stopped
        self.history = []
        self.episodes = 0
        self.last = 0.0
        self.started = time.monotonic()
        self.last_scene = 0.0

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
            "domain_profile": getattr(self.env,"profile","nominal"),
            "active_domain": getattr(self.env,"domain",{}),
            "pose": {"base": d.body("base").xpos.tolist(),
                     "yaw": float(d.qpos[self.env.q["yaw"]]),
                     "hand": d.site("grasp_center").xpos.tolist(),
                     "cube": d.body("cube").xpos.tolist(),
                     "jaw": float(d.qpos[self.env.q["jaw_l"]]),
                     "latched": self.env.latched()}
        }
        write_json(self.directory/"telemetry.json", snapshot)

    def _on_step(self):
        infos = self.locals.get("infos", [])
        now = time.monotonic()
        terminal = next((i["terminal_scene"] for i in infos if "terminal_scene" in i), None)
        if now - self.last_scene >= .10 or (terminal and terminal["success"]):
            write_json(self.directory/"scene.json", terminal or capture_scene(self.env, "MUJOCO_TRAIN"))
            self.last_scene = now
        for info in infos:
            if "episode" in info:
                self.episodes += 1
                with (self.directory/"domain_samples.jsonl").open("a",encoding="utf-8") as log:
                    log.write(json.dumps({"episode":self.episodes,"step":self.num_timesteps,
                        "domain":info.get("domain",{}),"success":bool(info.get("is_success",False))},allow_nan=False)+"\n")
                self.history.append({"step": self.num_timesteps,
                    "r": float(info["episode"]["r"]),
                    "success": bool(info.get("is_success", False))})
                self.history = self.history[-200:]
        self.publish()
        return not self.stopped[0]

    def _on_training_end(self):
        self.publish(force=True)

def demonstrate(directory, seed, stopped, model_path=None, profile="nominal"):
    """Record one complete, paced episode; distinguish scripted and learned policy."""
    env = make_env(profile)
    try:
        agent = PPO.load(model_path, device="cpu") if model_path else None
        source = "MUJOCO_POLICY_DEMO" if agent else "MUJOCO_SCRIPTED_DEMO"
        obs, _ = env.reset(seed=seed)
        from benchmark import baseline
        write_json(directory/"domain_demo.json",{"profile":profile,"sample":getattr(env,"domain",{})})
        from stm32_trace import snapshot, save_trace
        samples = [snapshot(env)]
        env.physics_observer = lambda e: samples.append(snapshot(e))
        frames = [capture_scene(env, source)]
        write_json(directory/"scene.json", frames[-1])
        start = time.monotonic()
        total = 0.0
        for i in range(env.horizon):
            if stopped[0]:
                return 130
            action = agent.predict(obs, deterministic=True)[0] if agent else baseline(obs)
            obs, reward, done, truncated, info = env.step(action)
            total += reward
            frame = capture_scene(env, source, info["is_success"])
            frames.append(frame)
            write_json(directory/"scene.json", frame)
            if done or truncated:
                save_trace(directory,samples,source,profile,seed)
                write_json(directory/"replay.json", {"version": 1, "source": source,
                           "dt": env.model.opt.timestep * env.frame_skip,
                           "frames": frames, "success": info["is_success"],
                           "domain_profile":profile,"domain":getattr(env,"domain",{}),
                           "return": total})
                print(json.dumps({"source": source, "success": info["is_success"],
                                  "steps": env.steps, "height": info["cube_height"]}), flush=True)
                return 0
            time.sleep(max(0, start+(i+1)*.05-time.monotonic()))
        raise RuntimeError("episode exceeded horizon")
    finally:
        env.close()

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["train", "evaluate", "demo", "benchmark"])
    p.add_argument("--directory", required=True, type=Path)
    p.add_argument("--steps", type=int, default=300000)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--episodes", type=int, default=100)
    p.add_argument("--model", type=Path)
    p.add_argument("--domain",choices=tuple(PROFILES),default="nominal")
    a = p.parse_args()
    if not 2048 <= a.steps <= 1000000 or not 0 <= a.seed <= 2147483647 or not 1 <= a.episodes <= 100:
        p.error("resource budget out of range")
    stopped = [False]
    signal.signal(signal.SIGTERM, lambda *_: stopped.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda *_: stopped.__setitem__(0, True))
    directory = a.directory
    write_json(directory/"domain_config.json",domain_config(a.domain))
    if a.mode == "benchmark":
        if a.model is None:
            p.error("benchmark requires a local trained policy")
        from benchmark import run_benchmark
        return run_benchmark(directory, a.model, a.seed, a.episodes, lambda: stopped[0])
    if a.mode == "demo":
        return demonstrate(directory, a.seed, stopped, a.model, a.domain)
    if a.mode == "train":
        check()
        if stopped[0]:
            return 130
        env = make_env(a.domain)
        monitored = Monitor(env, str(directory/"train"), info_keywords=("is_success",))
        try:
            agent = PPO("MlpPolicy", monitored, seed=a.seed, device="cpu",
                        n_steps=2048, batch_size=64, verbose=1)
            # Whole rollout budget: never exceed the selected upper bound.
            budget = a.steps // 2048 * 2048
            callback = Telemetry(env, directory, budget, stopped)
            # Use SB3's whole-rollout stopping for normal completion; only stop
            # callback early on explicit cancellation.
            agent.learn(total_timesteps=budget, callback=callback)
            callback.publish(force=True)
            if stopped[0]:
                return 130
            agent.save(directory/"policy")
            write_json(directory/"result.json", {"status": "TRAINED_NOT_ACCEPTED",
                       "steps": agent.num_timesteps, "seed": a.seed, "policy": "policy.zip",
                       "domain_profile":a.domain})
        finally:
            monitored.close()
        return 0
    if a.model is None:
        p.error("evaluation requires an explicit local policy")
    agent = PPO.load(a.model, device="cpu")
    env = make_env(a.domain)
    results = []
    try:
        for i in range(a.episodes):
            if stopped[0]:
                return 130
            result = episode(env, a.seed+i, agent)
            results.append({**result,"domain":getattr(env,"domain",{})})
            write_json(directory/"evaluation.json", {"completed": len(results),
                "requested": a.episodes, "domain_profile":a.domain,"policy_run":a.model.parent.name, "success_rate": float(np.mean([r["is_success"] for r in results])),
                "mean_return": float(np.mean([r["return"] for r in results])),
                "results": results})
    finally:
        env.close()
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
