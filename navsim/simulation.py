from dataclasses import dataclass
from math import dist
from .world import MAPS, START, GOAL, clear
from .drive import Pose, advance
from .sensor import scan
from .planner import plan
from .controller import command, DT


@dataclass
class Frame:
    pose: Pose
    v: float
    w: float
    status: str


def length(points):
    return sum(map(dist, points, points[1:]))


def run(case: int, limit=2000):
    circles = MAPS[case]
    path = plan(circles)
    p = Pose(*START)
    history, seen = [], set()
    index = 1
    for tick in range(limit+1):
        _, ranges, ids = scan(p, circles)
        seen.update(ids[ids >= 0])
        if dist(p.xy, GOAL) <= 1e-6:
            status = "Arrived"
            break
        if tick == limit:
            status = "Timeout"
            break
        if dist(p.xy, path[index]) <= 1e-6:
            index += 1
        left, right = command(p, path[index], ranges[0])
        candidate, v, w = advance(p, left, right, DT)
        if not clear(p.xy, candidate.xy, circles):
            status = "Blocked"
            break
        history.append(Frame(p, v, w, "Turning" if w else "Driving"))
        p = candidate
    history.append(Frame(p, 0., 0., status))
    travel = length([f.pose.xy for f in history])
    direct = dist(START, GOAL)
    metrics = dict(status=status, seconds=tick*DT, travel_m=travel,
                   initial_m=direct, remaining_m=dist(p.xy, GOAL),
                   detected=len(seen), collisions=sum(
                       not clear(f.pose.xy, f.pose.xy, circles) for f in history),
                   blocked_steps=int(status == "Blocked"), planned_m=length(path),
                   efficiency_pct=100*direct/travel if status == "Arrived" else None)
    return path, history, metrics
