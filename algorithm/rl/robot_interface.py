"""Car RL v0: offline-only body-frame observation and action contract."""
from dataclasses import dataclass
import math

SCHEMA = "car-nav-smoke-v0"
FIELD = 2.4  # nominal field, not a validated driving envelope
MAX_V = 0.20  # simulation only, m/s (planar norm)
MAX_W = 0.50  # simulation only, rad/s
DT = 0.1


def finite(values, size):
    values = tuple(float(v) for v in values)
    if len(values) != size or not all(math.isfinite(v) for v in values):
        raise ValueError("invalid vector")
    return values


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


def observation(pose, goal):
    x, y, yaw = finite((pose.x, pose.y, pose.yaw), 3)
    gx, gy = finite(goal, 2)
    if not all(0 <= v <= FIELD for v in (x, y, gx, gy)):
        raise ValueError("outside nominal simulation field")
    dx, dy = gx - x, gy - y
    c, s = math.cos(yaw), math.sin(yaw)
    return ((c * dx + s * dy) / (FIELD * math.sqrt(2)),
            (-s * dx + c * dy) / (FIELD * math.sqrt(2)), c, s)


def candidate_twist(action):
    x, y, w = finite(action, 3)
    if max(abs(x), abs(y), abs(w)) > 1.0:
        raise ValueError("normalized action outside [-1, 1]")
    norm = max(1.0, math.hypot(x, y))
    return MAX_V * x / norm, MAX_V * y / norm, MAX_W * w


def integrate(pose, action):
    """Ideal kinematic smoke test, not wheel dynamics or a safety monitor."""
    vx, vy, w = candidate_twist(action)
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return Pose(pose.x + DT * (c * vx - s * vy),
                pose.y + DT * (s * vx + c * vy),
                math.atan2(math.sin(pose.yaw + DT * w),
                           math.cos(pose.yaw + DT * w)))
