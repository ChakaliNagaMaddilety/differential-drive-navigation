from math import atan2, dist
from .drive import wrap, TRACK, WHEEL

DT = .1


def command(p, target, forward):
    error = wrap(atan2(target[1]-p.y, target[0]-p.x)-p.theta)
    w = max(-2., min(2., error/DT))
    # Turn in place before translating. Slow down near a forward return.
    speed = .5 if forward < 1.1 else 1.
    v = min(speed, dist(p.xy, target)/DT) if abs(error) < 1e-8 else 0.
    return (v-w*TRACK/2)/WHEEL, (v+w*TRACK/2)/WHEEL
