"""Tests for articulated_skills.py against a small fake robot (no ROS, no simulator).

    python3 -m unittest test_articulated_skills -v        (run from this folder)

The fake follows the frame conventions in articulated_skills.py: arm toward
base_link -y, extension 1:1, grasp centre 0.22 m past the wrist yaw joint and
0.08 m below the lift height.  A drawer slides along its normal; a door swings
about its hinge (numbers copied from handle_ground_truth.py output for your
scene).  This proves the sequencing and the signs.  It does NOT prove how the
real fingers behave on a 2 cm bar -- that needs the simulator.
"""
import math
import unittest

import articulated_skills as sk
from articulated_skills import ArticulatedSkills, SkillError

REACH, LIFT_OFFSET, WRIST_Y0 = 0.22, -0.08, -0.10


class FakeRobot(ArticulatedSkills):
    def __init__(self, base, handle, kind='drawer', normal=(0.0, -1.0, 0.0), stuck=False,
                 hinge=None, door_sign=None):
        self.p = dict(sk.DEFAULTS)
        self.base = list(base)                    # x, y, yaw in map
        self.j = {'joint_lift': 0.6, 'wrist_extension': 0.0, 'joint_wrist_yaw': 0.0,
                  'joint_wrist_pitch': 0.0, 'joint_wrist_roll': 0.0,
                  'joint_gripper_finger_left': 0.5}
        self.h0, self.handle = tuple(handle), tuple(handle)
        self.kind, self.normal, self.stuck = kind, normal, stuck
        self.hinge, self.door_sign = hinge, door_sign
        self.holding = False
        self.events, self.messages = [], []

    # ---- frames
    def _to_map(self, xb, yb, z):
        c, s = math.cos(self.base[2]), math.sin(self.base[2])
        return (self.base[0] + xb * c - yb * s, self.base[1] + xb * s + yb * c, z)

    def point_in_base(self, m):
        dx, dy = m[0] - self.base[0], m[1] - self.base[1]
        c, s = math.cos(self.base[2]), math.sin(self.base[2])
        return (dx * c + dy * s, -dx * s + dy * c, m[2])

    def wrist_in_base(self):
        return (0.0, WRIST_Y0 - self.j['wrist_extension'], self.j['joint_lift'])

    def grasp_in_base(self):
        w, yaw = self.wrist_in_base(), self.j['joint_wrist_yaw']
        return (w[0] + REACH * math.sin(yaw), w[1] - REACH * math.cos(yaw),
                self.j['joint_lift'] + LIFT_OFFSET)

    def grasp_in_map(self):
        return self._to_map(*self.grasp_in_base())

    # ---- primitives
    def joint(self, name):
        if name == 'joint_gripper_finger_left' and self.holding:
            return -0.20                           # fingers stalled on the bar
        return self.j[name]

    def shift_base(self, offset):
        self.base[0] += offset * math.cos(self.base[2])
        self.base[1] += offset * math.sin(self.base[2])
        return True

    def log(self, text):
        self.messages.append(text)

    def move(self, targets, secs=3.0):
        old = dict(self.j)
        limits = {'joint_lift': (0.0, 1.1), 'wrist_extension': (0.0, 0.52),
                  'joint_wrist_yaw': (-1.5, 1.5)}
        for name, value in targets.items():
            lo, hi = limits.get(name, (-10, 10))
            self.j[name] = min(hi, max(lo, value))
        if 'joint_gripper_finger_left' in targets:
            if targets['joint_gripper_finger_left'] > 0.2:
                if self.holding:
                    self.events.append(('released', self.grasp_in_map()))
                self.holding = False
            else:
                self.holding = self._fingers_on_handle()
        if self.holding:
            self._drag_handle(old)
        elif self.kind == 'drawer' and 'wrist_extension' in targets:
            self._push_handle()
        return True

    def _push_handle(self):
        g, n = self.grasp_in_map(), self.normal
        # fingers on the robot side of the bar; once the grasp centre passes it, the bar goes along
        d_fingers = (g[0] - self.h0[0]) * n[0] + (g[1] - self.h0[1]) * n[1]
        d_handle = (self.handle[0] - self.h0[0]) * n[0] + (self.handle[1] - self.h0[1]) * n[1]
        if abs(g[2] - self.handle[2]) < 0.04 and abs((g[0] - self.handle[0])) < 0.04 and d_fingers < d_handle:
            self.handle = (self.h0[0] + n[0] * max(0.0, d_fingers), self.h0[1] + n[1] * max(0.0, d_fingers), self.h0[2])

    def _fingers_on_handle(self):
        g, h = self.grasp_in_map(), self.handle
        near = math.hypot(g[0] - h[0], g[1] - h[1]) < 0.03 and abs(g[2] - h[2]) < 0.04
        roll = self.j['joint_wrist_roll']
        right_roll = abs(math.sin(roll)) > 0.7 if self.kind == 'drawer' else abs(math.cos(roll)) > 0.7
        return near and right_roll

    def _drag_handle(self, old):
        g = self.grasp_in_map()
        if self.kind == 'drawer':
            n = self.normal
            d = (g[0] - self.h0[0]) * n[0] + (g[1] - self.h0[1]) * n[1]
            if self.stuck and d > 0.005:
                self.j['wrist_extension'] = old['wrist_extension']      # arm cannot move
                return
            d = max(0.0, min(0.6, d))
            self.handle = (self.h0[0] + n[0] * d, self.h0[1] + n[1] * d, self.h0[2])
        else:
            hx, hy, _ = self.hinge
            r = math.hypot(self.h0[0] - hx, self.h0[1] - hy)
            a0 = math.atan2(self.h0[1] - hy, self.h0[0] - hx)
            a = math.atan2(g[1] - hy, g[0] - hx)
            theta = max(0.0, min(math.pi / 2, (a - a0) * self.door_sign))
            a = a0 + theta * self.door_sign
            self.handle = (hx + r * math.cos(a), hy + r * math.sin(a), self.h0[2])
            if math.hypot(g[0] - self.handle[0], g[1] - self.handle[1]) > 0.05:
                self.holding = False                                    # pulled off the arc

    def door_angle_deg(self):
        hx, hy, _ = self.hinge
        a0 = math.atan2(self.h0[1] - hy, self.h0[0] - hx)
        a = math.atan2(self.handle[1] - hy, self.handle[0] - hx)
        return math.degrees((a - a0) * self.door_sign)


DRAWER_HANDLE = {'kind': 'drawer', 'position': [1.2, -0.635, 0.365], 'normal': [0.0, -1.0, 0.0]}
LEFT_DOOR = {'kind': 'door', 'position': [4.149, -0.635, 0.47], 'normal': [0.0, -1.0, 0.0],
             'hinge_world': [3.715, -0.6, 0.47], 'door_open_sign': -1}
RIGHT_DOOR = {'kind': 'door', 'position': [4.252, -0.635, 0.47], 'normal': [0.0, -1.0, 0.0],
              'hinge_world': [4.685, -0.6, 0.47], 'door_open_sign': 1}
STAND = (1.35, -1.335, math.pi)       # 15 cm off to the side of the handle, facing along -x


class DrawerTest(unittest.TestCase):
    def robot(self, **kw):
        return FakeRobot(kw.pop('base', STAND), tuple(DRAWER_HANDLE['position']), **kw)

    def test_open_drawer(self):
        r = self.robot()
        msg = r.open_drawer(DRAWER_HANDLE)
        print('\n  ', msg)
        self.assertAlmostEqual(r.handle[1], -0.635 - 0.30, delta=0.03)       # pulled toward the robot
        self.assertAlmostEqual(r.handle[0], 1.2, delta=0.01)                 # straight out
        self.assertAlmostEqual(r.base[0], 1.2, delta=0.012)                  # base slid sideways to line up
        self.assertEqual(r.j['wrist_extension'], 0.0)                        # arm stowed afterwards
        self.assertFalse(r.holding)
        drop = r.last_open['drop_point']
        self.assertAlmostEqual(drop[0], 1.2, delta=0.03)
        self.assertAlmostEqual(drop[1], -0.935 + 0.20, delta=0.04)           # inside the exposed drawer
        self.assertAlmostEqual(drop[2], 0.365 + 0.15, delta=0.01)

    def test_close_drawer_pushes_it_back(self):
        r = self.robot()
        r.open_drawer(DRAWER_HANDLE)
        self.assertLess(r.handle[1], -0.9)
        # The open drawer is 0.30 m closer to the robot: closing from here must be refused...
        with self.assertRaisesRegex(SkillError, 'too close'):
            r.close_drawer()
        # ...so back the base off (Nav2 does this in real life) and try again.
        r.base[1] -= 0.10
        r.h0 = r.handle
        r.h0 = (r.handle[0], -0.635, r.handle[2])      # the drawer's closed position, the push target
        r.base[1] -= 0.20                      # too far away to push it all the way
        with self.assertRaisesRegex(SkillError, 'move the base closer'):
            r.close_drawer()
        r.base[1] += 0.20
        r.close_drawer()
        self.assertIsNone(r.last_open)
        self.assertAlmostEqual(r.handle[1], -0.635, delta=0.03)

    def test_too_far_and_too_close_say_which_way_to_move(self):
        with self.assertRaisesRegex(SkillError, 'too far.*closer'):
            self.robot(base=(1.2, -1.75, math.pi)).open_drawer(DRAWER_HANDLE)
        with self.assertRaisesRegex(SkillError, 'too close.*further back'):
            self.robot(base=(1.2, -0.95, math.pi)).open_drawer(DRAWER_HANDLE)

    def test_stuck_drawer_is_reported(self):
        with self.assertRaisesRegex(SkillError, 'stuck'):
            self.robot(stuck=True).open_drawer(DRAWER_HANDLE)

    def test_wrong_wrist_roll_is_reported_not_ignored(self):
        r = self.robot()
        r.p['bar_roll'] = 0.0                  # fingers side by side: cannot straddle a horizontal bar
        with self.assertRaisesRegex(SkillError, 'let go'):
            r.open_drawer(DRAWER_HANDLE)
        self.assertTrue(any('nothing between the fingers' in m for m in r.messages))

    def test_handle_without_normal_is_rejected(self):
        with self.assertRaisesRegex(SkillError, 'normal'):
            self.robot().open_drawer({'kind': 'drawer', 'position': [1.2, -0.635, 0.365]})

    def test_handle_too_low_for_the_arm(self):
        low = dict(DRAWER_HANDLE, position=[1.2, -0.635, -0.5])
        with self.assertRaisesRegex(SkillError, 'outside the arm'):
            FakeRobot(STAND, tuple(low['position'])).open_drawer(low)


class DoorTest(unittest.TestCase):
    def door(self, spec, base_x):
        return FakeRobot((base_x, -1.335, math.pi), tuple(spec['position']), kind='door',
                         hinge=tuple(spec['hinge_world']), door_sign=spec['door_open_sign'])

    def test_left_and_right_doors_swing_open_the_right_way(self):
        for name, spec, base_x in (('left', LEFT_DOOR, 4.20), ('right', RIGHT_DOOR, 4.20)):
            with self.subTest(door=name):
                r = self.door(spec, base_x)
                r.open_door(spec)
                print(f'\n   {name} door opened {r.door_angle_deg():.0f} degrees; handle now at '
                      f'({r.handle[0]:.2f}, {r.handle[1]:.2f})')
                self.assertAlmostEqual(r.door_angle_deg(), 40.0, delta=8.0)
                self.assertLess(r.handle[1], -0.80)                     # swung toward the robot
                self.assertEqual(r.j['wrist_extension'], 0.0)

    def test_door_without_hinge_info_still_opens_a_little(self):
        spec = {k: v for k, v in LEFT_DOOR.items() if k not in ('hinge_world', 'door_open_sign')}
        r = self.door(LEFT_DOOR, 4.20)
        r.open_door(spec)
        self.assertTrue(any('no hinge info' in m for m in r.messages))


class ReleaseTest(unittest.TestCase):
    def test_release_over_the_sink(self):
        # Robot east of the sink basin, arm pointing -x (yaw = -pi/2).
        r = FakeRobot((1.0, -1.90, -math.pi / 2), (0, 0, 0))
        r.holding = True                                   # pretend it carries the bottle
        target = (0.305, -1.98, 1.05)
        r.release_over(target)
        kind, where = r.events[-1]
        self.assertEqual(kind, 'released')
        self.assertAlmostEqual(where[0], target[0], delta=0.03)
        self.assertAlmostEqual(where[1], target[1], delta=0.03)
        self.assertAlmostEqual(where[2], target[2], delta=0.05)

    def test_unreachable_drop_point_says_how_to_fix_it(self):
        r = FakeRobot((2.5, -1.90, -math.pi / 2), (0, 0, 0))
        with self.assertRaisesRegex(SkillError, 'closer'):
            r.release_over((0.305, -1.98, 1.05))


if __name__ == '__main__':
    unittest.main()
