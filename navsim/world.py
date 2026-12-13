from math import dist
from .drive import RADIUS

WIDTH, HEIGHT = 12, 8
START, GOAL = (1, 4), (11, 4)
# Each circle is (center x, center y, radius), in meters.
MAPS = {
    1: [(3, 2, .8), (6, 6, 1), (9, 2, .9)],
    2: [(3, 4, 1), (5, 2, 1), (6, 5, 1), (9, 4, .8), (9, 7, .55)],
    3: [(x, y, .96) for x, base in [(3, 1), (6, 3), (9, 1)]
        for y in (base, base+1.75, base+3.5)]
}


def clear(a, b, circles, margin=RADIUS):
    """Sweep a disk along segment ab. The inset map is convex."""
    for x, y in (a, b):
        if not (margin < x < WIDTH-margin and margin < y < HEIGHT-margin):
            return False
    dx, dy = b[0]-a[0], b[1]-a[1]
    for x, y, r in circles:
        projection = ((x-a[0])*dx + (y-a[1])*dy)/(dx*dx+dy*dy or 1)
        t = min(1, max(0, projection))
        if dist((x, y), (a[0]+t*dx, a[1]+t*dy)) <= r+margin:
            return False
    return True
