"""Paired simulation-only robustness evaluation, independent of training."""
from dataclasses import asdict, dataclass
import hashlib
import math
from pathlib import Path

@dataclass(frozen=True)
class Profile:
    noise_m: float = 0.
    gain: float = 1.
    delay_steps: int = 0

PROFILES = {
    "nominal": Profile(),
    "noise": Profile(noise_m=.01),
    "response": Profile(gain=.8, delay_steps=2),
    "combined": Profile(noise_m=.01, gain=.8, delay_steps=2),
}
CONTROLLERS = ("scripted", "ppo")

def wilson(successes, n):
    if not n:
        return None
    z = 1.959963984540054
    p = successes/n
    d = 1+z*z/n
    center = (p+z*z/(2*n))/d
    half = z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return [max(0.,center-half), min(1.,center+half)]

def summarize(rows):
    n = len(rows)
    if not n:
        return {"n":0, "success_rate":None, "ci95":None, "mean_success_s":None,
                "mean_return":None, "mean_grasp_error_mm":None, "grasp_n":0}
    successes = [r for r in rows if r["success"]]
    errors = [r["grasp_error_mm"] for r in rows if r["grasp_error_mm"] is not None]
    return {"n":n, "success_rate":len(successes)/n, "ci95":wilson(len(successes),n),
            "mean_success_s":sum(r["duration_s"] for r in successes)/len(successes) if successes else None,
            "mean_return":sum(r["return"] for r in rows)/n,
            "mean_grasp_error_mm":sum(errors)/len(errors) if errors else None, "grasp_n":len(errors)}

def baseline(obs):
    """Same noisy observation contract as PPO; not a physical PID implementation."""
    import numpy as np
    if obs[14] > .5:
        return np.array([0,0,0,1,1], dtype=np.float32)
    d = obs[:3]
    return np.array([*np.clip(12*d[:2],-1,1),0,-1,
                     1 if np.linalg.norm(d[:2]) < .012 else -1], dtype=np.float32)

class Disturbance:
    def __init__(self, profile, seed):
        import numpy as np
        from collections import deque
        self.profile = profile
        self.rng = np.random.default_rng(np.random.SeedSequence([seed, 91827]))
        self.queue = deque([np.array([0,0,0,-1,-1], dtype=np.float32)
                            for _ in range(profile.delay_steps)])
    def observe(self, obs):
        result = obs.copy()
        if self.profile.noise_m:
            result[:3] += self.rng.normal(0,self.profile.noise_m,3)
        return result
    def command(self, action):
        import numpy as np
        a = np.asarray(action,dtype=np.float32).copy()
        if self.profile.delay_steps:
            self.queue.append(a)
            a = self.queue.popleft()
        a[:3] *= self.profile.gain
        return a

def trial(env, controller, profile, seed, agent, stopped):
    import numpy as np
    obs,_ = env.reset(seed=seed)
    disturbance = Disturbance(profile,seed)
    dt = env.model.opt.timestep*env.frame_skip
    total = 0.
    grasp_error = None
    for _ in range(env.horizon):
        if stopped():
            return None
        observed = disturbance.observe(obs)
        action = baseline(observed) if controller == "scripted" else agent.predict(observed,deterministic=True)[0]
        was = env.latched()
        obs,reward,done,truncated,info = env.step(disturbance.command(action))
        total += reward
        if not was and env.latched() and grasp_error is None:
            grasp_error = float(np.linalg.norm(env.delta()[:2])*1000)
        if done or truncated:
            return {"seed":seed,"success":bool(info["is_success"]),"return":float(total),
                    "duration_s":env.steps*dt,"grasp_error_mm":grasp_error,
                    "height_mm":float(info["cube_height"])*1000}
    raise RuntimeError("episode exceeded horizon")

def run_benchmark(directory, model_path, seed, episodes, stopped):
    from env import CarPickEnv
    from scene import write_json
    from stable_baselines3 import PPO
    import mujoco
    import stable_baselines3
    import gymnasium
    agent = PPO.load(model_path,device="cpu")
    here = Path(__file__).resolve().parent
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    meta = {"version":1,"source":"MUJOCO_SIM","policy_sha256":digest(model_path),
            "model_sha256":digest(here/"model.xml"),"env_sha256":digest(here/"env.py"),
            "benchmark_sha256":digest(here/"benchmark.py"),
            "versions":{"mujoco":mujoco.__version__,"sb3":stable_baselines3.__version__,
                        "gymnasium":gymnasium.__version__},
            "seed_start":seed,"episodes_per_controller":episodes,"policy_run":model_path.parent.name,
            "profiles":{k:asdict(v) for k,v in PROFILES.items()},
            "total":len(PROFILES)*len(CONTROLLERS)*episodes}
    rows = {(name,c):[] for name in PROFILES for c in CONTROLLERS}
    raw = []
    def publish(state):
        cases = [{"profile":name,"controller":c,**summarize(rows[name,c])}
                 for name in PROFILES for c in CONTROLLERS]
        write_json(directory/"benchmark_samples.json",raw)
        write_json(directory/"benchmark.json",{**meta,"state":state,"completed":len(raw),"cases":cases})
    env = CarPickEnv()
    try:
        publish("RUNNING")
        for name,profile in PROFILES.items():
            for i in range(episodes):
                for controller in CONTROLLERS:
                    result = trial(env,controller,profile,seed+i,agent,stopped)
                    if result is None:
                        publish("STOPPED")
                        return 130
                    rows[name,controller].append(result)
                    raw.append({"profile":name,"controller":controller,**result})
                # Preserve each completed pair, including failed grasps.
                publish("RUNNING")
        publish("COMPLETE")
        return 0
    except Exception:
        publish("FAILED")
        raise
    finally:
        env.close()
