import numpy as np
from .world import WIDTH, HEIGHT


def scan(p, circles, reach=2.2, beams=36):
    """Return unit directions, capped distances and nearest object IDs.
    -1 means no return, -2 means boundary.
    """
    if not np.isfinite(reach) or reach <= 0 or not isinstance(beams, int) or beams < 1:
        raise ValueError("Invalid range or beam count")
    angles = p.theta + np.arange(beams)*2*np.pi/beams
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    with np.errstate(divide='ignore'):
        walls = np.where(rays > 0, ([WIDTH, HEIGHT]-np.array(p.xy))/rays,
                         -np.array(p.xy)/rays)
    lengths = np.where(rays == 0, np.inf, walls).min(axis=1)
    ids = np.full(beams, -2)
    for i, (x, y, r) in enumerate(circles):
        offset = np.array([x-p.x, y-p.y])
        along = rays @ offset
        discriminant = along**2 - offset @ offset + r*r
        near = along - np.sqrt(np.maximum(0, discriminant))
        hit = (discriminant >= 0) & (near >= 0) & (near < lengths)
        lengths[hit], ids[hit] = near[hit], i
    ids[lengths > reach] = -1
    return rays, np.minimum(lengths, reach), ids
