"""Native 1 ms MuJoCo + original C motor and servo closed-loop demo only."""
import argparse
import csv
import json
import math
from pathlib import Path
import signal
import time
import mujoco
import numpy as np
from env import CarPickEnv
from scene import capture_scene,write_json
from stm32_trace import WHEELS,ENC_DIR,PULSE_PER_M,L,R,wheel_linear
from sil_bridge import build,self_test
from benchmark import baseline

class SilEnv(CarPickEnv):
    def __init__(self,bridge):
        super().__init__()
        self.bridge=bridge
        self.model.opt.timestep=.001
        self.frame_skip=50
        # Disable original ideal velocity drives. The ONLY base actuation is PWM-derived wrench.
        self.model.actuator_gainprm[:3,:]=0
        self.model.actuator_biasprm[:3,:]=0
        self.base_dofs=[self.v[n] for n in ("x","y","yaw")]
        self.rows=[]
    def reset(self,**kwargs):
        obs,info=super().reset(**kwargs)
        self.bridge.reset()
        self.count=np.zeros(4)
        self.rows=[]
        self.lift_cmd=0.
        self.request=np.array([0.,0.,0.,-1.,-1.])
        return obs,info
    def step(self,action):
        a=np.asarray(action,dtype=float)
        if a.shape!=(5,) or not np.isfinite(a).all():raise ValueError("Invalid action")
        self.request=np.clip(a,-1,1)
        return super().step(self.request)
    def advance_physics(self):
        a=self.request
        rot=self.rotation()
        v=self.data.qvel
        vx,vy=rot.T@v[self.base_dofs[:2]]
        wheels=np.array(wheel_linear(vx,vy,v[self.v["yaw"]]))
        # Encoder phase integrated from previous solved velocity, one count per edge.
        # No independent wheel slip/rotor states yet.
        counts=[int(round(x))%65536 for x in self.count]
        xy=.2*a[:2]/max(1.,np.linalg.norm(a[:2]))
        targets=np.array(wheel_linear(*xy,.5*a[2]))*PULSE_PER_M
        servo_target=70*(a[4]+1)
        out=self.bridge.tick(counts,targets.tolist(),servo_target)
        duty=np.array(out[:4])
        # Hypothetical effective motor plant: bounded traction at full duty and
        # linear back-EMF-like resistance. Not an identified electrical model.
        force=np.clip(2*duty-2*wheels,-2,2)
        wrench=np.array([sum(force),-force[0]+force[1]+force[2]-force[3],
                         L*(-force[0]+force[1]-force[2]+force[3])])
        self.data.qfrc_applied[self.base_dofs]=[* (rot@wrench[:2]),wrench[2]]
        jaw=.024*np.clip((out[22]-500)*359/2000/140,0,1)
        self.data.ctrl[4:6]=jaw
        # Stepper rate equivalent only: 5000 pulse/s * 12mm/800 = 75mm/s.
        lift_target=.15*(a[3]+1)/2
        self.lift_cmd+=float(np.clip(lift_target-self.lift_cmd,-.000075,.000075))
        self.data.ctrl[3]=self.lift_cmd
        row={"time_ms":len(self.rows)+1,"servo1_target_deg":servo_target,
             "servo1_command_deg":out[20],"servo1_target_pwm_us":int(out[22]),
             "servo1_equivalent_deg":140*float(np.clip((self.data.qpos[self.q["jaw_l"]]+self.data.qpos[self.q["jaw_r"]])/.048,0,1)),
             "lift_relative_mm":float(self.data.qpos[self.q["lift"]]*1000),
             "lift_target_relative_mm":lift_target*1000}
        for i,n in enumerate(WHEELS):
            row.update({n+"_counter_u16":counts[i],n+"_feedback_pps":out[4+i],
                        n+"_target_pps":float(targets[i]),n+"_ramp_pps":out[8+i],
                        n+"_duty":out[i],n+"_ccr1":int(out[12+i]),n+"_ccr2":int(out[16+i]),
                        n+"_force_n":float(force[i])})
        super().advance_physics()
        # Integrate new state over the next tick with trapezoidal quadrature.
        v=self.data.qvel
        xy=self.rotation().T@v[self.base_dofs[:2]]
        end=np.array(wheel_linear(*xy,v[self.v["yaw"]]))
        self.count+=(wheels+end)*.0005*PULSE_PER_M*np.array(ENC_DIR)
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError("Nonfinite MuJoCo state")
        self.rows.append(row)

def save(directory,env,meta,source,seed,success):
    rows=env.rows
    if not rows: return
    path=directory/"stm32_sil_trace.csv"
    with path.open("w",newline="",encoding="utf-8") as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    preview=rows[::10]
    if preview[-1] is not rows[-1]:preview.append(rows[-1])
    write_json(directory/"stm32_trace.json",{"source":"ORIGINAL_C_SIL","scope":"OFFLINE_ONLY",
        "controller_source":source,"seed":seed,"rows":len(rows),"physics_ms":1,
        "preview_ms":10,"csv":str(path),"success":success,"preview":preview,
        "plant":{"full_duty_n":2,"back_emf_equivalent_n_per_m_s":2,"lift_rate_m_s":.075},
        "build":meta,"limitations":["Original Motor.c and bsp_servo.c on host; not target binary",
          "Planar wrench and estimated encoders; no independent wheels, physical motor constants or HIL",
          "Servo1 command PWM drives provisional linkage; virtual grasp retained",
          "Servo2/3 physical motion and stepper firmware not coupled; lift rate only"]})

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--directory",type=Path,required=True)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--model",type=Path)
    a=p.parse_args()
    stopped=[False]
    signal.signal(signal.SIGTERM,lambda *_:stopped.__setitem__(0,True))
    signal.signal(signal.SIGINT,lambda *_:stopped.__setitem__(0,True))
    bridge,meta=build(a.directory)
    meta["self_test"]=self_test(bridge)
    write_json(a.directory/"sil_build.json",meta)
    env=SilEnv(bridge)
    source="MUJOCO_C_SIL_POLICY" if a.model else "MUJOCO_C_SIL_SCRIPTED"
    agent=None
    if a.model:
        from stable_baselines3 import PPO
        agent=PPO.load(a.model,device="cpu")
    success=False
    try:
        obs,_=env.reset(seed=a.seed)
        frames=[capture_scene(env,source)]
        write_json(a.directory/"scene.json",frames[-1])
        start=time.monotonic()
        total=0.
        for i in range(env.horizon):
            if stopped[0]:
                save(a.directory,env,meta,source,a.seed,False)
                return 130
            action=agent.predict(obs,deterministic=True)[0] if agent else baseline(obs)
            obs,r,done,trunc,info=env.step(action);total+=r
            success=bool(info["is_success"])
            frames.append(capture_scene(env,source,success))
            write_json(a.directory/"scene.json",frames[-1])
            if done or trunc:
                save(a.directory,env,meta,source,a.seed,success)
                write_json(a.directory/"replay.json",{"version":1,"source":source,
                    "dt":.05,"frames":frames,"success":success,"return":total})
                print(json.dumps({"success":success,"steps":env.steps,"source":source}))
                return 0
            time.sleep(max(0,start+(i+1)*.05-time.monotonic()))
        raise RuntimeError("Episode horizon mismatch")
    finally:
        env.close()
if __name__=="__main__":
    raise SystemExit(main())
