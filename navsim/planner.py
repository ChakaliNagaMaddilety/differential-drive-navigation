from heapq import heappush, heappop
from math import dist
from itertools import product
from .world import clear, WIDTH, HEIGHT, RADIUS, START, GOAL

STEP = .25
BUFFER = RADIUS + .12


def plan(circles, start=START, goal=GOAL):
    free = {(x*STEP, y*STEP) for x in range(int(WIDTH/STEP)+1)
            for y in range(int(HEIGHT/STEP)+1)
            if clear((x*STEP, y*STEP), (x*STEP, y*STEP), circles, BUFFER)}
    if start not in free or goal not in free:
        raise ValueError("Endpoints must be free grid points")
    queue = [(dist(start, goal), 0, start)]
    cost, parent = {start: 0}, {}
    while queue:
        _, g, a = heappop(queue)
        if g > cost[a]:
            continue
        if a == goal:
            path = [a]
            while a != start:
                a = parent[a]
                path.append(a)
            return path[::-1]
        for dx, dy in product((-STEP, 0, STEP), repeat=2):
            b = a[0]+dx, a[1]+dy
            new = g+dist(a, b)
            if b not in free or new >= cost.get(b, float('inf')):
                continue
            if dx and dy and ((a[0], b[1]) not in free or (b[0], a[1]) not in free):
                continue
            if clear(a, b, circles, BUFFER):
                cost[b], parent[b] = new, a
                heappush(queue, (new+dist(b, goal), new, b))
    raise ValueError("No traversable route")
