from dataclasses import dataclass
from math import pi, sin, cos, isfinite

RADIUS = 0.22
WHEEL = 0.06
TRACK = 0.36


def wrap(angle: float) -> float:
    return (angle + pi) % (2*pi) - pi


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    theta: float = 0.0

    @property
    def xy(self):
        return self.x, self.y


def advance(p: Pose, left: float, right: float, dt: float):
    """Wheel inputs in radians/sec. Return candidate pose and body speeds."""
    if dt <= 0 or not all(map(isfinite, (left, right, dt))):
        raise ValueError("Need finite rates and a positive time step")
    vl, vr = WHEEL*left, WHEEL*right
    v, w = (vr+vl)/2, (vr-vl)/TRACK
    return Pose(p.x+dt*v*cos(p.theta), p.y+dt*v*sin(p.theta),
                wrap(p.theta+dt*w)), v, w
