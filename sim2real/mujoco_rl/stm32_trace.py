"""Offline STM32-format estimates from MuJoCo states. Never writes hardware."""
import csv
import math
from pathlib import Path

WHEELS=("lf","rf","lb","rb")
ENC_DIR=(1,-1,1,-1)
R=.04
L=.093+.11
PULSE_PER_M=440/(2*math.pi*R)
# Provenance: STM32F4/App/app_runtime.c, Config/race_config.h,
# Hardware/bsp_servo.h/.c, Control/Motor.c, Control/mecanum_chassis.c
SOURCE_REV="4b81e934b5120e823bc6bc8b064da8b7c474d4cd"

def wheel_linear(vx,vy,w):
    return (vx-vy-L*w,vx+vy+L*w,vx+vy-L*w,vx-vy+L*w)

def pulse_us(deg):
    return int(500+max(0,min(359,deg))*2000/359+.5)

def jaw_angle(left,right):
    # Provisional linear linkage, not a measured calibration.
    return 140*max(0,min(1,(left+right)/(.024*2)))

def wrapped_delta(now,prev):
    return (now-prev+32768)%65536-32768

class Encoder:
    def __init__(self):
        self.integral=[0.]*4
        self.count=[0]*4
        self.window=[0]*4
        self.filtered=[0.]*4
        self.tick=0
    def step(self, speeds):
        self.tick+=1
        out={}
        for i,n in enumerate(WHEELS):
            self.integral[i]+=speeds[i]*PULSE_PER_M*.001*ENC_DIR[i]
            count=round(self.integral[i])%65536
            delta=wrapped_delta(count,self.count[i])
            self.count[i]=count
            self.window[i]+=delta
            if self.tick%5==0:
                raw=self.window[i]*ENC_DIR[i]/.005
                self.filtered[i]=.65*self.filtered[i]+.35*raw
                self.window[i]=0
            out.update({n+"_counter_u16":count,n+"_delta_raw":delta,
                        n+"_feedback_pps":self.filtered[i],
                        n+"_estimated_rpm":speeds[i]/(2*math.pi*R)*60})
        return out

def snapshot(env):
    d=env.data
    v=d.qvel
    vx,vy=env.rotation().T@v[[env.v["x"],env.v["y"]]]
    cmd=env.rotation().T@d.ctrl[:2]
    return {"t":float(d.time),"wheel":wheel_linear(vx,vy,v[env.v["yaw"]]),
            "target":wheel_linear(cmd[0],cmd[1],d.ctrl[2]),
            "jaw_actual":jaw_angle(d.qpos[env.q["jaw_l"]],d.qpos[env.q["jaw_r"]]),
            "jaw_target":jaw_angle(d.ctrl[4],d.ctrl[5]),
            "lift_mm":float(d.qpos[env.q["lift"]])*1000,
            "lift_target_mm":float(d.ctrl[3])*1000}

def interpolate(a,b,f):
    return {k:tuple(x+(y-x)*f for x,y in zip(a[k],b[k])) if isinstance(a[k],tuple)
            else a[k]+(b[k]-a[k])*f for k in a}

def build_rows(samples):
    """1 ms reconstructed timer counters, not native 1 kHz physics."""
    enc=Encoder()
    rows=[]
    if len(samples)<2:
        return rows
    for a,b in zip(samples,samples[1:]):
        dt=b["t"]-a["t"]
        if abs(dt-.005)>1e-7:
            raise ValueError("Expected native 5 ms physics samples")
        for k in range(1,6):
            s=interpolate(a,b,k/5)
            row={"time_ms":enc.tick+1,**enc.step(s["wheel"])}
            # Control inputs held over each physics interval, not interpolated.
            row.update({n+"_target_pps":float(b["target"][i]*PULSE_PER_M) for i,n in enumerate(WHEELS)})
            row.update(servo1_target_deg=float(b["jaw_target"]),servo1_equivalent_deg=float(s["jaw_actual"]),
                       servo1_target_pwm_us=pulse_us(b["jaw_target"]),
                       lift_relative_mm=float(s["lift_mm"]),
                       lift_target_relative_mm=float(b["lift_target_mm"]),
                       lift_equivalent_steps=round(-s["lift_mm"]*800/12))
            rows.append(row)
    return rows

def save_trace(directory,samples,controller_source,profile,seed):
    from scene import write_json
    rows=build_rows(samples)
    if not rows:
        raise ValueError("Empty trace")
    path=directory/"stm32_sim_trace.csv"
    with path.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    # Compact 20 Hz summary for browser/host C fixture; full CSV retains 1 ms ticks.
    preview=[rows[i] for i in range(49,len(rows),50)]
    if not preview or preview[-1]["time_ms"]!=rows[-1]["time_ms"]:
        preview.append(rows[-1])
    header=directory/"stm32_sim_fixture.h"
    with header.open("w",encoding="ascii") as stream:
        stream.write("/* SIMULATION ONLY. 50 ms snapshots; not for actuator output. */\n#ifndef CAR_SIM_FIXTURE_H\n#define CAR_SIM_FIXTURE_H\n#include <stdint.h>\n")
        stream.write("typedef struct { uint32_t t_ms; uint16_t encoder[4]; int32_t lift_steps; uint16_t servo1_target_us; } CarSimFrame;\nstatic const CarSimFrame car_sim_frames[] = {\n")
        for row in preview:
            counts=",".join(str(row[n+"_counter_u16"]) for n in WHEELS)
            stream.write("{%d,{%s},%d,%d},\n"%(row["time_ms"],counts,row["lift_equivalent_steps"],row["servo1_target_pwm_us"]))
        stream.write("};\n#define CAR_SIM_FRAME_COUNT (sizeof(car_sim_frames)/sizeof(car_sim_frames[0]))\n#endif\n")
    result={"source":"MUJOCO_SIM_ESTIMATED","scope":"OFFLINE_ONLY","firmware_reference":SOURCE_REV,
            "run":directory.name,"controller_source":controller_source,"domain_profile":profile,"seed":seed,
            "rows":len(rows),"physics_ms":5,"encoder_reconstruction_ms":1,"preview_ms":50,
            "pulse_per_m":PULSE_PER_M,"wheel_order":WHEELS,"encoder_direction":ENC_DIR,
            "csv":str(path),"fixture":str(header),"preview":preview,
            "limitations":["No independent wheel rotation/slip or measured motor PWM/current",
                           "Servo1 linkage is provisional; target PWM is not measured PWM or Servo_Poll profile",
                           "Servo2 holder and Servo3 tray are not modeled",
                           "Lift steps are relative geometric estimates, not actual issued pulses or homing"]}
    write_json(directory/"stm32_trace.json",result)
    return result
