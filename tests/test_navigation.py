import unittest
from math import pi, dist
from navsim.drive import Pose, advance, WHEEL, TRACK, wrap
from navsim.world import clear, START, GOAL, MAPS
from navsim.planner import plan, STEP
from navsim.sensor import scan
from navsim.controller import command, DT
from navsim.simulation import run


class NavigationTests(unittest.TestCase):
    def test_straight(self):
        p, v, w = advance(Pose(0, 1, pi/2), 1/WHEEL, 1/WHEEL, .5)
        self.assertAlmostEqual(p.y, 1.5)
        self.assertAlmostEqual(p.x, 0)
        self.assertEqual((v, w), (1, 0))

    def test_turn(self):
        p, v, w = advance(Pose(1, 2), -1, 1, .3)
        self.assertEqual(p.xy, (1, 2))
        self.assertAlmostEqual(p.theta, .3*2*WHEEL/TRACK)
        self.assertAlmostEqual(wrap(pi+.1), -pi+.1)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            advance(Pose(0, 0), 1, 1, 0)
        with self.assertRaises(ValueError):
            scan(Pose(1, 1), [], beams=0)

    def test_nearest_and_miss(self):
        _, d, ids = scan(Pose(4, 4), [(6, 4, .5), (5, 4, .2)], beams=4)
        self.assertEqual(ids.tolist(), [1, -1, -1, -1])
        self.assertAlmostEqual(d[0], .8)
        self.assertEqual(d[1], 2.2)

    def test_wall(self):
        _, d, ids = scan(Pose(1, 4, pi), [])
        self.assertEqual(ids[0], -2)
        self.assertAlmostEqual(d[0], 1)

    def test_slowdown(self):
        p = Pose(*START)
        self.assertLess(command(p, GOAL, .9)[0], command(p, GOAL, 2)[0])

    def test_tunneling_and_bounds(self):
        self.assertFalse(clear(START, GOAL, [(5, 4, .1)]))
        self.assertFalse(clear(START, (.2, 3), []))
        self.assertTrue(clear(START, GOAL, []))

    def test_no_route(self):
        with self.assertRaisesRegex(ValueError, 'No traversable'):
            plan([(6, 4, 4)])
        with self.assertRaises(ValueError):
            plan([(1, 4, .2)])

    def test_route(self):
        for circles in MAPS.values():
            path = plan(circles)
            self.assertEqual((path[0], path[-1]), (START, GOAL))
            for a, b in zip(path, path[1:]):
                self.assertLessEqual(dist(a, b), STEP*2**.5)
                self.assertTrue(clear(a, b, circles))

    def test_timeout(self):
        _, frames, m = run(3, 1)
        self.assertEqual(m['status'], 'Timeout')
        self.assertIsNone(m['efficiency_pct'])

    def test_all_runs(self):
        for case, circles in MAPS.items():
            path, frames, m = run(case)
            self.assertEqual(m['status'], 'Arrived')
            self.assertEqual((frames[-1].v, frames[-1].w), (0, 0))
            self.assertLessEqual(dist(frames[-1].pose.xy, GOAL), 1e-6)
            self.assertEqual(m['collisions']+m['blocked_steps'], 0)
            self.assertAlmostEqual(m['seconds'], (len(frames)-1)*DT)
            total = sum(f.v*DT for f in frames)
            self.assertAlmostEqual(total, m['travel_m'])
            self.assertAlmostEqual(total, m['planned_m'])
            self.assertAlmostEqual(m['efficiency_pct'], 1000/total)
            for a, b in zip(frames, frames[1:]):
                self.assertTrue(clear(a.pose.xy, b.pose.xy, circles))
                # Independent dense sample of the swept footprint.
                for j in range(11):
                    point = tuple(x+(y-x)*j/10 for x, y in zip(a.pose.xy, b.pose.xy))
                    for x, y, r in circles:
                        self.assertGreater(dist(point, (x, y)), r+.22)
