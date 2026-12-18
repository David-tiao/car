"""CAR simulation policy contract v1. Pure Python, no robot I/O."""
import math
OBSERVATIONS = (
    ("target_dx","m"),("target_dy","m"),("target_dz","m"),
    ("base_vx","m/s"),("base_vy","m/s"),("yaw_rate","rad/s"),
    ("sin_yaw","1"),("cos_yaw","1"),("lift","m"),("lift_velocity","m/s"),
    ("jaw_left","m"),("jaw_right","m"),("jaw_left_velocity","m/s"),
    ("jaw_right_velocity","m/s"),("virtual_latch","0/1"),
    ("cube_vx_world","m/s"),("cube_vy_world","m/s"),("cube_vz_world","m/s"),
    ("cube_height_world","m"),
)
EXAMPLE = [.2,0,-.005,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,.025]

def vector(values, size):
    if not isinstance(values,(list,tuple)) or len(values)!=size:
        raise ValueError(f"Expected {size} numeric values")
    if any(type(x) not in (int,float) for x in values):
        raise ValueError("Numeric values required")
    if any(abs(x)>1000 for x in values):
        raise ValueError("Out-of-contract value")
    out = [float(x) for x in values]
    if not all(math.isfinite(x) and abs(x)<=1000 for x in out):
        raise ValueError("Nonfinite or out-of-contract value")
    return out

def commands(actions):
    a = [max(-1.,min(1.,x)) for x in vector(actions,5)]
    norm=max(1.,math.hypot(a[0],a[1]))
    return {"vx_body_m_s":.2*a[0]/norm,"vy_body_m_s":.2*a[1]/norm,
            "yaw_rate_rad_s":.5*a[2],"lift_target_m":.15*(a[3]+1)/2,
            "jaw_each_target_m":.024*(a[4]+1)/2}

def schema():
    return {"version":1,"scope":"SIMULATION_ONLY","input":"float32[1,19]",
            "output":"float32[1,5]","observation_order":[{"name":n,"unit":u} for n,u in OBSERVATIONS],
            "action_order":["vx","vy","yaw_rate","lift","jaw"],
            "coordinates":"target delta and base xy velocity in body frame; cube linear velocity in world frame",
            "period_s":.05,"normalized_action_range":[-1,1],
            "warning":"Virtual latch and simulator observations are not verified real sensor inputs. Commands are simulation targets only."}
