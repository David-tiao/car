"""Offline SB3 entry point. No serial, ROS publisher, or real motor backend."""
import argparse
import importlib.metadata as metadata
import json
import math
import os
import subprocess
from pathlib import Path
import sys

from robot_interface import FIELD, SCHEMA, Pose, observation, integrate


def doctor():
    required = {"stable-baselines3": "2.9.2", "gymnasium": "1.4.0"}
    ok = True
    print("python:", sys.version.split()[0], sys.executable)
    for name in (*required, "numpy", "torch", "mujoco"):
        try:
            version = metadata.version(name)
        except metadata.PackageNotFoundError:
            version = "MISSING"
        print(name, version)
        if name in required and version != required[name]:
            ok = False
        if name in ("numpy", "torch") and version == "MISSING":
            ok = False
    if ok:
        import gymnasium  # noqa: F401
        import stable_baselines3  # noqa: F401
    return 0 if ok else 1


def make_env():
    import gymnasium as gym
    import numpy as np

    class NavSmoke(gym.Env):
        metadata = {"render_modes": []}
        observation_space = gym.spaces.Box(-1, 1, (4,), dtype=np.float32)
        action_space = gym.spaces.Box(-1, 1, (3,), dtype=np.float32)

        def obs(self):
            return np.asarray(observation(self.pose, self.goal), dtype=np.float32)

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            self.pose = Pose(1.2, 1.2, float(self.np_random.uniform(-math.pi, math.pi)))
            angle = float(self.np_random.uniform(-math.pi, math.pi))
            self.goal = (1.2 + 0.5 * math.cos(angle), 1.2 + 0.5 * math.sin(angle))
            self.steps = 0
            self.finished = False
            return self.obs(), {"schema": SCHEMA, "source": "SIM_SMOKE"}

        def step(self, action):
            if self.finished:
                raise RuntimeError("reset required")
            before = math.dist((self.pose.x, self.pose.y), self.goal)
            proposed = integrate(self.pose, action)
            self.steps += 1
            outside = not (0 <= proposed.x <= FIELD and 0 <= proposed.y <= FIELD)
            if not outside:
                self.pose = proposed
            after = math.dist((self.pose.x, self.pose.y), self.goal)
            success = not outside and after <= 0.05
            terminated = outside or success
            truncated = self.steps >= 200 and not terminated
            self.finished = terminated or truncated
            reward = 10 * (before - after) - 0.01 + 5 * success - 5 * outside
            return self.obs(), float(reward), terminated, truncated, {
                "is_success": success, "outside": outside, "source": "SIM_SMOKE"}

    return NavSmoke()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("doctor")
    sub.add_parser("test")
    comp = sub.add_parser("compare")
    comp.add_argument("--model", type=Path, required=True)
    comp.add_argument("--episodes", type=int, default=100)
    comp.add_argument("--seed", type=int, default=20000)
    comp.add_argument("--out", type=Path, required=True)
    sub.add_parser("mission-test")
    ui = sub.add_parser("ui", help="Start the shared local Car Studio MuJoCo workspace")
    ui.add_argument("--port", type=int, default=8081)
    ui.add_argument("--out", type=Path, default=Path.home()/"workspace/12_artifacts/Car-linux-RL/mujoco_ui")
    ui.add_argument("--inspect-only", action="store_true", help="Read-only UI without MuJoCo worker or dependencies")
    train = sub.add_parser("train")
    train.add_argument("--out", type=Path, required=True)
    train.add_argument("--steps", type=int, default=10000)
    train.add_argument("--seed", type=int, default=42)
    evaluate = sub.add_parser("eval")
    evaluate.add_argument("--model", type=Path, required=True)
    evaluate.add_argument("--episodes", type=int, default=20)
    args = parser.parse_args()
    if args.command == "ui":
        if not 1 <= args.port <= 65535:
            parser.error("invalid port")
        if not args.inspect_only:
            if os.environ.get("ROS_DISTRO"):
                parser.error("use an existing compatible non-ROS RL environment")
            # Read-only, bounded dependency checks; never install or upgrade.
            try:
                subprocess.run([sys.executable, "-c",
                    "import mujoco, gymnasium, stable_baselines3, numpy, torch; print('MuJoCo RL imports: PASS')"],
                    check=True, timeout=60)
                subprocess.run([sys.executable, "-m", "pip", "check"], check=True, timeout=60)
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                print(f"RL environment preflight failed: {exc}; no server started.", file=sys.stderr)
                return 1
        server = Path(__file__).resolve().parents[2]/"sim2real/server.py"
        cmd = [sys.executable, str(server), "--host", "127.0.0.1", "--port", str(args.port)]
        if not args.inspect_only:
            cmd.extend(["--enable-rl", "--rl-out", str(args.out.expanduser().resolve())])
        os.execv(sys.executable, cmd)
    if args.command == "mission-test":
        import unittest
        from test_mission import MissionTests
        result = unittest.TextTestRunner(verbosity=2).run(
            unittest.defaultTestLoader.loadTestsFromTestCase(MissionTests))
        return 0 if result.wasSuccessful() else 1
    if args.command == "compare":
        from comparison import compare
        return compare(make_env, args.model, args.episodes, args.seed, args.out)
    if args.command == "doctor":
        return doctor()
    if args.command == "test":
        import unittest
        from test_robot_interface import ContractTests
        result = unittest.TextTestRunner(verbosity=2).run(
            unittest.defaultTestLoader.loadTestsFromTestCase(ContractTests))
        if not result.wasSuccessful():
            return 1
        from stable_baselines3.common.env_checker import check_env
        check_env(make_env())
        print("Gymnasium/SB3 environment check PASS")
        return 0
    from stable_baselines3 import PPO
    import torch
    torch.set_num_threads(2)
    env = make_env()
    try:
        if args.command == "train":
            if args.steps <= 0:
                parser.error("--steps must be positive")
            args.out.mkdir(parents=True, exist_ok=False)
            model = PPO("MlpPolicy", env, seed=args.seed, device="cpu",
                        n_steps=512, batch_size=64, verbose=1)
            model.learn(total_timesteps=args.steps)
            model.save(args.out / "policy")
            (args.out / "metadata.json").write_text(json.dumps({
                "schema": SCHEMA, "source": "SIM_SMOKE", "real_motion": False,
                "seed": args.seed, "steps": model.num_timesteps}, indent=2))
        else:
            if args.episodes <= 0:
                parser.error("--episodes must be positive")
            # Only load locally produced, trusted model archives.
            model = PPO.load(args.model, env=env, device="cpu")
            successes, returns = 0, []
            for i in range(args.episodes):
                obs, _ = env.reset(seed=10000 + i)
                total = 0.0
                while True:
                    action, _ = model.predict(obs, deterministic=True)
                    obs, reward, terminated, truncated, info = env.step(action)
                    total += reward
                    if terminated or truncated:
                        successes += int(info["is_success"])
                        returns.append(total)
                        break
            print(json.dumps({"schema": SCHEMA, "source": "SIM_SMOKE",
                              "episodes": args.episodes, "successes": successes,
                              "mean_return": sum(returns) / len(returns)}))
    finally:
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
