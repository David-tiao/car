"""Optional per-episode randomization of the existing MuJoCo environment."""
from collections import deque
from dataclasses import asdict
import math
import mujoco
import numpy as np
from env import CarPickEnv
from domain_config import PROFILES, validate_profile

class DomainEnv(CarPickEnv):
    def __init__(self, profile):
        super().__init__()
        self.profile = validate_profile(profile)
        self.ranges = PROFILES[self.profile]
        self.nominal = {n:getattr(self.model,n).copy() for n in
                        ("body_mass","body_inertia","dof_damping","geom_friction")}
        self.base = self.model.body("base").id
        self.cube = self.model.body("cube").id
        self.floor = self.model.geom("floor").id
        self.cube_geoms = np.flatnonzero(self.model.geom_bodyid == self.cube)
        self.scratch = mujoco.MjData(self.model)
        self.domain = {}
        self.queue = deque()

    def reset(self, *, seed=None, options=None):
        # Restore original arrays before every reset; never multiply previous draws.
        for name,values in self.nominal.items():
            getattr(self.model,name)[:] = values
        obs,info = super().reset(seed=seed,options=options)
        self.rng = np.random.default_rng(int(self.np_random.integers(0,2**63)))
        values = {}
        for name,(low,high) in asdict(self.ranges).items():
            values[name] = int(self.rng.integers(low,high+1)) if name=="delay_steps" else float(self.rng.uniform(low,high))
        self.domain = values
        for body,key in ((self.base,"base_mass_scale"),(self.cube,"cube_mass_scale")):
            self.model.body_mass[body] *= values[key]
            self.model.body_inertia[body] *= values[key]
        self.model.dof_damping[:] *= values["damping_scale"]
        self.model.geom_friction[self.floor,0] *= values["floor_friction_scale"]
        self.model.geom_friction[self.cube_geoms,0] *= values["floor_friction_scale"]
        # Recompute derived inertial constants using separate scratch data.
        mujoco.mj_setConst(self.model,self.scratch)
        mujoco.mj_forward(self.model,self.data)
        self.bias = self.rng.uniform(-1,1,3)*values["position_bias_m"]
        angle = self.rng.uniform(-math.pi,math.pi)
        self.force = np.array([math.cos(angle),math.sin(angle)])*values["force_n"]
        self.queue = deque(np.array([0,0,0,-1,-1],dtype=np.float32)
                           for _ in range(values["delay_steps"]))
        self.domain.update(position_bias_xyz_m=self.bias.tolist(),force_xy_n=self.force.tolist())
        return self.perturb(self.observation()), {**info,"domain":dict(self.domain)}

    def perturb(self, obs):
        x = obs.copy()
        d = self.domain
        x[:3] += self.bias + self.rng.normal(0,d["position_noise_m"],3)
        x[3:5] += self.rng.normal(0,d["velocity_noise_m_s"],2)
        yaw = math.atan2(float(x[6]),float(x[7])) + self.rng.normal(0,d["yaw_noise_rad"])
        x[6:8] = [math.sin(yaw),math.cos(yaw)]
        # No fabricated grasp sensing: virtual latch remains privileged.
        return x

    def step(self, action):
        a = np.asarray(action,dtype=np.float64).copy()
        if a.shape!=(5,) or not np.isfinite(a).all():
            raise ValueError("expected five finite actions")
        a = np.clip(a,-1,1)
        if self.domain["delay_steps"]:
            self.queue.append(a)
            a = self.queue.popleft().copy()
        a[:3] *= self.domain["drive_gain"]
        a[1] *= self.domain["lateral_gain"]
        self.data.xfrc_applied[self.base,:2] = self.force
        obs,reward,done,truncated,info = super().step(a)
        info["domain"] = dict(self.domain)
        return self.perturb(obs),reward,done,truncated,info

def make_env(profile="nominal"):
    return CarPickEnv() if validate_profile(profile)=="nominal" else DomainEnv(profile)
