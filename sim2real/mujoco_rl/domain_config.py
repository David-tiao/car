"""Versioned hypothetical training ranges, not measured real-car parameters."""
from dataclasses import dataclass, asdict

@dataclass(frozen=True)
class Range:
    base_mass_scale: tuple = (1.,1.)
    cube_mass_scale: tuple = (1.,1.)
    damping_scale: tuple = (1.,1.)
    floor_friction_scale: tuple = (1.,1.)
    drive_gain: tuple = (1.,1.)
    lateral_gain: tuple = (1.,1.)
    delay_steps: tuple = (0,0)
    position_noise_m: tuple = (0.,0.)
    position_bias_m: tuple = (0.,0.)
    velocity_noise_m_s: tuple = (0.,0.)
    yaw_noise_rad: tuple = (0.,0.)
    force_n: tuple = (0.,0.)

PROFILES = {
    "nominal": Range(),
    "mild": Range((.9,1.1),(.8,1.2),(.8,1.2),(.8,1.2),(.9,1.),(.9,1.),
                  (0,1),(0,.003),(0,.003),(0,.005),(0,.01),(0,.1)),
    "stress": Range((.8,1.2),(.5,1.5),(.6,1.4),(.7,1.3),(.8,1.),(.8,1.),
                    (0,2),(0,.01),(0,.005),(0,.02),(0,.035),(0,.3)),
}
def validate_profile(name):
    if not isinstance(name,str) or name not in PROFILES:
        raise ValueError("Unknown domain profile")
    return name

def config(name):
    return {"version":1,"profile":validate_profile(name),"ranges":asdict(PROFILES[name]),
            "scope":"HYPOTHETICAL_SIMULATION_ONLY"}
