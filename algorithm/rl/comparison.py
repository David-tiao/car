"""Matched-seed comparison on the original SIM_SMOKE environment, not HRL performance."""
import hashlib
import json
import math
from pathlib import Path
import statistics

from robot_interface import FIELD, SCHEMA, DT


def traditional(obs):
    # Goal-seeking controller uses exactly the same four observed floats as PPO.
    x, y = float(obs[0]), float(obs[1])
    norm = math.hypot(x, y)
    if norm == 0:
        return (0., 0., 0.)
    # Fixed gain: slow near the target. No privileged simulator state.
    scale = min(1.0, norm * FIELD * math.sqrt(2) / 0.1) / norm
    return (x * scale, y * scale, 0.)


def compare(make_env, model_path, episodes, seed, out):
    if episodes <= 0 or seed < 0:
        raise ValueError("positive episodes and nonnegative seed required")
    import numpy as np
    from stable_baselines3 import PPO
    path = Path(model_path)
    metadata = json.loads((path.parent / "metadata.json").read_text())
    if (metadata.get("schema") != SCHEMA or metadata.get("source") != "SIM_SMOKE"
            or metadata.get("real_motion") is not False):
        raise ValueError("only matching offline smoke model supported")
    # Only load trusted local model files; SB3 serialization is not sandboxed.
    model = PPO.load(path, device="cpu")
    if model.observation_space.shape != (4,) or model.action_space.shape != (3,):
        raise ValueError("model spaces do not match smoke contract")
    results = []
    for name in ("traditional", "ppo"):
        env = make_env()
        try:
            for i in range(episodes):
                obs, _ = env.reset(seed=seed+i)
                total = 0.
                steps = 0
                goal = list(env.goal)
                trace = [[env.pose.x, env.pose.y, env.pose.yaw]]
                while True:
                    action = traditional(obs) if name == "traditional" else model.predict(obs, deterministic=True)[0]
                    obs, reward, terminated, truncated, info = env.step(np.asarray(action, dtype=np.float32))
                    total += reward
                    steps += 1
                    trace.append([env.pose.x, env.pose.y, env.pose.yaw])
                    if terminated or truncated:
                        results.append(dict(policy=name, seed=seed+i, steps=steps, reward=total,
                                            goal=goal, trajectory=trace,
                                            outcome="success" if info["is_success"] else
                                            "outside" if info["outside"] else "timeout"))
                        break
        finally:
            env.close()
    summary = {}
    for name in ("traditional", "ppo"):
        rows = [r for r in results if r["policy"] == name]
        successes = [r for r in rows if r["outcome"] == "success"]
        summary[name] = dict(successes=len(successes), success_rate=len(successes)/episodes,
                             outside=sum(r["outcome"] == "outside" for r in rows),
                             timeouts=sum(r["outcome"] == "timeout" for r in rows),
                             mean_steps=statistics.mean(r["steps"] for r in rows),
                             mean_success_steps=statistics.mean(r["steps"] for r in successes) if successes else None,
                             mean_return=statistics.mean(r["reward"] for r in rows))
    report = dict(schema=SCHEMA, source="SIM_SMOKE", real_motion=False,
                  report_version=2, field_size_m=FIELD, dt_s=DT,
                  model_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  episodes_per_policy=episodes, seed_start=seed, summary=summary, episodes=results)
    with Path(out).open("x", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(summary, indent=2))
    return 0
