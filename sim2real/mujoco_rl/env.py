"""Simulation only. Planar drive and virtual grasp are explicit approximations."""
from pathlib import Path
import gymnasium as gym
import mujoco
import numpy as np

class CarPickEnv(gym.Env):
    metadata = {"render_modes": []}
    def __init__(self):
        super().__init__()
        self.model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("model.xml")))
        self.data = mujoco.MjData(self.model)
        self.action_space = gym.spaces.Box(-1, 1, (5,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (19,), dtype=np.float32)
        names = ("x", "y", "yaw", "lift", "jaw_l", "jaw_r", "cube_free")
        self.q = {n: int(self.model.jnt_qposadr[self.model.joint(n).id]) for n in names}
        self.v = {n: int(self.model.jnt_dofadr[self.model.joint(n).id]) for n in names}
        self.eq = self.model.equality("virtual_grasp").id
        self.frame_skip = 10
        self.horizon = 240
        self.steps = 0
        self.physics_observer = None  # optional offline trace hook

    def rotation(self):
        yaw = self.data.qpos[self.q["yaw"]]
        c, s = np.cos(yaw), np.sin(yaw)
        return np.array([[c, -s], [s, c]])

    def delta(self):
        d = self.data.body("cube").xpos - self.data.site("grasp_center").xpos
        return np.r_[self.rotation().T @ d[:2], d[2]]

    def latched(self):
        return bool(self.data.eq_active[self.eq])

    def observation(self):
        q, v = self.data.qpos, self.data.qvel
        yaw = q[self.q["yaw"]]
        base_vel = self.rotation().T @ v[[self.v["x"], self.v["y"]]]
        cube_vel = v[self.v["cube_free"]:self.v["cube_free"]+3]
        return np.r_[self.delta(), base_vel, v[self.v["yaw"]], np.sin(yaw),
                     np.cos(yaw), q[self.q["lift"]], v[self.v["lift"]],
                     q[self.q["jaw_l"]], q[self.q["jaw_r"]],
                     v[self.v["jaw_l"]], v[self.v["jaw_r"]],
                     float(self.latched()), cube_vel,
                     self.data.body("cube").xpos[2]].astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.steps = 0
        self.data.qpos[self.q["x"]] = .4
        self.data.qpos[self.q["y"]] = .4
        a = self.q["cube_free"]
        self.data.qpos[a:a+3] = [.4 + self.np_random.uniform(.30, .48),
                                 .4 + self.np_random.uniform(-.13, .13), .025]
        self.data.qpos[a+3:a+7] = [1, 0, 0, 0]
        self.data.eq_active[self.eq] = 0
        mujoco.mj_forward(self.model, self.data)
        return self.observation(), {}

    def potential(self):
        if self.latched():
            return 1.0 + 10 * float(self.data.body("cube").xpos[2])
        return -6 * float(np.linalg.norm(self.delta()))

    def advance_physics(self):
        mujoco.mj_step(self.model, self.data)

    def step(self, action):
        a = np.asarray(action, dtype=np.float64)
        if a.shape != (5,) or not np.isfinite(a).all():
            raise ValueError("expected five finite actions")
        a = np.clip(a, -1, 1)
        before = self.potential()
        was_latched = self.latched()
        xy = a[:2] / max(1., np.linalg.norm(a[:2])) * .2
        world = self.rotation() @ xy
        lift = .15 * (a[3]+1)/2
        jaw = .024 * (a[4]+1)/2
        self.data.ctrl[:] = [*world, .5*a[2], lift, jaw, jaw]
        if a[4] < -.5:
            self.data.eq_active[self.eq] = 0
        for _ in range(self.frame_skip):
            self.advance_physics()
            if self.physics_observer is not None:
                mujoco.mj_forward(self.model, self.data)
                self.physics_observer(self)
        mujoco.mj_forward(self.model, self.data)
        d = self.delta()
        # Latch only at the low pose with both jaws closed and the cube nearby.
        if (not self.latched() and a[4] > .5 and
                np.linalg.norm(d[:2]) <= .018 and abs(d[2]) <= .012 and
                self.data.qpos[self.q["lift"]] < .02 and
                min(self.data.qpos[self.q["jaw_l"]], self.data.qpos[self.q["jaw_r"]]) > .019):
            self.data.eq_active[self.eq] = 1
            mujoco.mj_forward(self.model, self.data)
        self.steps += 1
        height = float(self.data.body("cube").xpos[2])
        success = self.latched() and height >= .12
        p = self.data.body("base").xpos[:2]
        cube = self.data.body("cube").xpos
        failed = bool(np.any(p < .16) or np.any(p > 2.24) or
                      np.any(cube[:2] < 0) or np.any(cube[:2] > 2.4))
        success = bool(success and not failed)
        reward = self.potential() - before - .01 - .002*float(a[:3] @ a[:3])
        if not self.latched() and not was_latched:
            reward -= .02 * float(np.linalg.norm(d))
        if success:
            reward += 10.
        if failed:
            reward -= 10.
        info = {"is_success": success, "latched": self.latched(), "cube_height": height,
                "grasp_distance": float(np.linalg.norm(d))}
        # Preserve terminal pose before SB3's vector environment auto-resets.
        if success or failed or self.steps >= self.horizon:
            from scene import capture_scene
            info["terminal_scene"] = capture_scene(self, "MUJOCO_TRAIN", success)
        return self.observation(), float(reward), bool(success or failed), self.steps >= self.horizon, info

    def scripted_action(self):
        """Non-learning feasibility baseline, not an RL result."""
        if self.latched():
            return np.array([0, 0, 0, 1, 1], dtype=np.float32)
        d = self.delta()
        xy = np.clip(12*d[:2], -1, 1)
        return np.array([*xy, 0, -1, 1 if np.linalg.norm(d[:2]) < .012 else -1], dtype=np.float32)
