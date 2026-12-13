import math
import unittest

import numpy as np
import frontier as fr


def room(w=60, h=60, res=0.1, known_cols=30):
    """60x60 cells, walls round the border, left half known free, right half unknown."""
    a = np.full((h, w), -1, dtype=np.int16)
    a[:, :known_cols] = 0
    a[0, :] = a[-1, :] = 100
    a[:, 0] = 100
    return fr.Grid(a.ravel(), w, h, res, 0.0, 0.0)


class FrontierTest(unittest.TestCase):
    def test_finds_the_frontier_on_the_known_unknown_boundary(self):
        g = room()
        cl = fr.find_frontiers(g, (1.0, 3.0))
        self.assertEqual(len(cl), 1)
        x, y = cl[0]['xy']
        self.assertAlmostEqual(x, 2.95, delta=0.2)
        self.assertAlmostEqual(y, 3.0, delta=0.6)
        self.assertGreater(cl[0]['size'], 40)

    def test_fully_known_room_has_no_frontier(self):
        g = room(known_cols=60)
        self.assertEqual(fr.find_frontiers(g, (1.0, 3.0)), [])

    def test_blacklist_skips_a_goal(self):
        g = room()
        cl = fr.find_frontiers(g, (1.0, 3.0))
        self.assertIsNone(fr.choose_frontier(cl, (1.0, 3.0), [tuple(cl[0]['xy'])]))
        self.assertIsNotNone(fr.choose_frontier(cl, (1.0, 3.0), []))

    def test_unreachable_free_pocket_is_ignored(self):
        g = room()
        g.a[:, 15] = 100                       # wall splits the known half; robot on the left
        g.a[30:40, 20:25] = 0
        cl = fr.find_frontiers(g, (0.7, 3.0))
        self.assertEqual(cl, [])               # the far side cannot be reached

    def test_approach_pose_faces_the_object_with_right_side(self):
        g = room(known_cols=60)
        obj, robot = (3.0, 3.0), (5.0, 3.0)
        x, y, yaw = fr.approach_pose(g, obj, robot, standoff=0.65)
        self.assertAlmostEqual(math.hypot(x - obj[0], y - obj[1]), 0.65, places=3)
        self.assertGreater(x, obj[0])          # nearest side to the robot
        # arm direction in map = R(yaw) * (0,-1) ; must point at the object
        ax, ay = math.sin(yaw), -math.cos(yaw)
        tx, ty = obj[0] - x, obj[1] - y
        self.assertAlmostEqual((ax * tx + ay * ty) / math.hypot(tx, ty), 1.0, places=3)

    def test_approach_pose_avoids_walls_and_returns_none_when_boxed_in(self):
        g = room(known_cols=60)
        x, y, _ = fr.approach_pose(g, (1.0, 3.0), (5.0, 3.0), standoff=0.65)
        self.assertGreater(x, 1.0)             # west side is the wall, so it stands east
        self.assertIsNone(fr.approach_pose(g, (1.0, 3.0), (5.0, 3.0), standoff=3.0, footprint=3.0))


if __name__ == '__main__':
    unittest.main()
