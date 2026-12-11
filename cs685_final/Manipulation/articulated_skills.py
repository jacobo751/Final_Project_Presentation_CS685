"""Drawer / door / release skills for the Stretch, written against a few primitives.

No ROS imports here.  articulated.py supplies the primitives with real ROS
calls; test_articulated_skills.py supplies a fake robot, so the sequencing and
the sign conventions can be checked without the simulator.

Frame conventions (taken from grabJam.py in this repo):
  base_link: x = sideways (fixed by base translation or wrist yaw),
             y = along the arm; the arm extends toward -y, 1:1 with wrist_extension,
             z = up.
  The robot stands with its right side to the cabinet, so a handle is at negative y.
  A handle dict looks like the /handles/json entries (or handle_ground_truth.py rows):
      {"kind": "drawer"|"door", "position": [x, y, z] (map),
       "normal": [nx, ny, nz] (points out of the cabinet, toward the robot),
       "hinge_world": [x, y, z] and "door_open_sign": +-1   (doors, optional)}
"""

import math


class SkillError(Exception):
    """A skill could not finish; the message says what to change."""


DEFAULTS = {
    'bar_roll': math.pi / 2,    # fingers above/below a horizontal bar (try -pi/2 if it misses)
    'gripper_open': 0.5,        # sim finger scale: -0.376 closed ... 0.56 open
    'gripper_hold': -0.30,      # command when squeezing a thin bar (it stalls on the bar)
    'pre_dist': 0.12,           # stop this far short of the bar before the last move in
    'pull_distance': 0.30,      # how far to pull a drawer out
    'interior_offset': 0.20,    # drop point: this far behind the open handle...
    'release_height': 0.15,     # ...and this far above the handle height
    'min_lift': 0.05, 'max_lift': 1.10, 'max_ext': 0.50,
    'lateral_tol': 0.012, 'height_tol': 0.015,
    'door_open_deg': 40.0, 'door_steps': 4, 'door_fallback_pull': 0.12,
    'strict_grasp_check': False,
}


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _norm(a):
    return math.sqrt(sum(x * x for x in a))


class ArticulatedSkills:
    # ------------------------------------------------------------ primitives (override)
    def move(self, targets, secs=3.0):
        """Send joint targets {name: position}; block; return True if it finished."""
        raise NotImplementedError

    def joint(self, name):
        raise NotImplementedError

    def point_in_base(self, map_xyz):
        raise NotImplementedError

    def grasp_in_base(self):
        raise NotImplementedError

    def wrist_in_base(self):
        raise NotImplementedError

    def grasp_in_map(self):
        raise NotImplementedError

    def shift_base(self, offset):
        """Slide the base `offset` metres along base_link x; block; return success."""
        raise NotImplementedError

    def log(self, text):
        print(text)

    # ------------------------------------------------------------ helpers
    p = DEFAULTS
    last_open = None    # set by open_drawer: where the open handle and drawer interior are

    def _do(self, ok, what):
        if not ok:
            raise SkillError(f'failed to {what}')

    def _gripper(self, value):
        return {'joint_gripper_finger_left': value, 'joint_gripper_finger_right': value}

    def _clamp_lift(self, lift):
        return max(self.p['min_lift'], min(self.p['max_lift'], lift))

    def _holding(self):
        """True if the fingers stalled on something instead of closing all the way."""
        return self.joint('joint_gripper_finger_left') > self.p['gripper_hold'] + 0.02

    def _approach(self, h, roll, gripper):
        """Arm in, wrist set, base lined up, height set, fingers 'pre_dist' short of the handle."""
        P = self.p
        self._do(self.move({'wrist_extension': 0.0}, 3.0), 'pull the arm in')
        self._do(self.move({'joint_wrist_pitch': 0.0, 'joint_wrist_yaw': 0.0,
                            'joint_wrist_roll': roll, **self._gripper(gripper)}, 3.0), 'set the wrist')

        hb, g = self.point_in_base(h['position']), self.grasp_in_base()
        offset = hb[0] - g[0]
        if abs(offset) > P['lateral_tol']:
            self.log(f'moving the base {offset:+.3f} m to line the arm up with the handle')
            self._do(self.shift_base(offset), 'line the base up with the handle')

        hb, g = self.point_in_base(h['position']), self.grasp_in_base()
        lift_offset = g[2] - self.joint('joint_lift')
        lift = self._clamp_lift(hb[2] - lift_offset)
        if abs(lift + lift_offset - hb[2]) > 0.03:
            raise SkillError(f'handle height {hb[2]:.2f} m is outside the arm\'s range '
                             f'(lift would need {hb[2] - lift_offset:.2f} m)')
        self._do(self.move({'joint_lift': lift}, 3.0), 'set the height')

        hb, g = self.point_in_base(h['position']), self.grasp_in_base()
        ext = self.joint('wrist_extension')
        ext_pre = ext + (g[1] - (hb[1] + P['pre_dist']))     # the arm moves toward -y
        if ext_pre < -0.02:
            raise SkillError(f'robot is {-ext_pre:.2f} m too close to the cabinet: '
                             f'stand further back and retry')
        if ext_pre + P['pre_dist'] > P['max_ext']:
            raise SkillError(f'robot is {ext_pre + P["pre_dist"] - P["max_ext"]:.2f} m too far '
                             f'from the cabinet: stand closer and retry')
        self._do(self.move({'wrist_extension': max(0.0, ext_pre)}, 4.0), 'reach toward the handle')

        hb, g = self.point_in_base(h['position']), self.grasp_in_base()
        dz = hb[2] - g[2]
        if abs(dz) > P['height_tol']:
            self._do(self.move({'joint_lift': self.joint('joint_lift') + dz}, 2.0),
                     'correct the height')

    def _to_handle(self, h):
        """Last move in: put the grasp centre on the handle."""
        hb, g = self.point_in_base(h['position']), self.grasp_in_base()
        self._do(self.move({'wrist_extension': self.joint('wrist_extension') + (g[1] - hb[1])}, 3.0),
                 'move the fingers onto the handle')

    def _squeeze(self):
        P = self.p
        self.move(self._gripper(P['gripper_hold']), 2.0)    # stalls on the bar, so status is ignored
        if not self._holding():
            msg = 'gripper closed all the way: probably nothing between the fingers'
            if P['strict_grasp_check']:
                raise SkillError(msg)
            self.log('WARNING: ' + msg)

    def _release_and_back_off(self):
        self.move(self._gripper(self.p['gripper_open']), 2.0)
        self.move({'wrist_extension': max(0.0, self.joint('wrist_extension') - 0.08)}, 2.0)

    def stow(self):
        self.move({'wrist_extension': 0.0}, 3.0)
        self.move({'joint_wrist_roll': 0.0, 'joint_wrist_yaw': 0.0, 'joint_wrist_pitch': 0.0}, 3.0)

    # ------------------------------------------------------------ skills
    def open_drawer(self, h):
        P = self.p
        n = h.get('normal')
        if not n or _norm(n) < 0.5:
            raise SkillError('the handle has no outward "normal"; the drawer drop point cannot be computed')
        self._approach(h, P['bar_roll'], P['gripper_open'])
        self._to_handle(h)
        self._squeeze()
        before, ext0 = self.grasp_in_map(), self.joint('wrist_extension')
        ext_end = max(0.0, ext0 - P['pull_distance'])
        if ext0 - ext_end < 0.15:
            self.log(f'WARNING: only {100 * (ext0 - ext_end):.0f} cm of pull is possible from here; '
                     'stand further from the cabinet')
        self.log(f'pulling the drawer {100 * (ext0 - ext_end):.0f} cm')
        self.move({'wrist_extension': ext_end}, 5.0)
        after = self.grasp_in_map()
        moved = _norm(_sub(after, before))
        commanded = ext0 - ext_end
        still_holding = self._holding()
        self._release_and_back_off()
        if moved < 0.6 * commanded:
            self.stow()
            raise SkillError(f'the arm only moved {100 * moved:.0f} cm of {100 * commanded:.0f} cm: '
                             'the drawer is stuck or blocked')
        if not still_holding:
            self.stow()
            raise SkillError('the fingers let go of the handle during the pull (the drawer may be '
                             'only partly open); retry, or try bar_roll = -pi/2')
        self.last_open = {
            'handle_map': list(after),
            'drop_point': [after[0] - n[0] * P['interior_offset'],
                           after[1] - n[1] * P['interior_offset'],
                           h['position'][2] + P['release_height']],
            'normal': list(n), 'pulled': moved}
        self.stow()
        return f'drawer pulled {100 * moved:.0f} cm; drop point {[round(c, 3) for c in self.last_open["drop_point"]]}'

    def close_drawer(self, h=None):
        """Push the open drawer shut with closed fingers.  h defaults to the last opened one."""
        P = self.p
        if h is None:
            if not self.last_open:
                raise SkillError('no drawer was opened by this node; pass its handle')
            h = {'position': self.last_open['handle_map']}
        self._approach(h, 0.0, P['gripper_hold'])      # closed fingers, 'pre_dist' in front of the bar
        ext = self.joint('wrist_extension')
        want = ext + P['pre_dist'] + P['pull_distance']
        if want > P['max_ext'] + 0.02:
            raise SkillError(f'the arm cannot reach far enough to push the drawer shut from here '
                             f'({want - P["max_ext"]:.2f} m short): move the base closer and retry')
        push_to = min(P['max_ext'], want)
        self.log(f'pushing the drawer shut: extending {push_to - ext:.2f} m toward the cabinet')
        self._do(self.move({'wrist_extension': push_to}, 5.0), 'push the drawer shut')
        self.move({'wrist_extension': 0.0}, 3.0)
        self.move(self._gripper(P['gripper_open']), 2.0)
        self.stow()
        self.last_open = None
        return 'drawer pushed shut'

    def open_door(self, h):
        """Grab a vertical handle and swing the door open (needs hinge info for a proper arc)."""
        P = self.p
        self._approach(h, 0.0, P['gripper_open'])
        self._to_handle(h)
        self._squeeze()
        hinge, sign = h.get('hinge_world'), h.get('door_open_sign')
        if hinge is None or sign is None:
            self.log('no hinge info: straight pull only (door opens a little)')
            ext = self.joint('wrist_extension')
            self.move({'wrist_extension': max(0.0, ext - P['door_fallback_pull'])}, 3.0)
        else:
            hx, hy, _ = hinge
            px, py, pz = h['position']
            steps = max(1, int(P['door_steps']))
            for k in range(1, steps + 1):
                theta = sign * math.radians(P['door_open_deg']) * k / steps
                c, s = math.cos(theta), math.sin(theta)
                target = (hx + c * (px - hx) - s * (py - hy), hy + s * (px - hx) + c * (py - hy), pz)
                if not self._servo_to(target):
                    self._release_and_back_off()
                    self.stow()
                    raise SkillError(f'lost the door handle at step {k}/{steps} of the swing')
        self._release_and_back_off()
        self.stow()
        return 'door swung open'

    def _servo_to(self, target_map, tol=0.015, tries=4):
        """Move the held handle to target_map using wrist yaw (sideways) + extension (along)."""
        for _ in range(tries):
            t, g, w = self.point_in_base(target_map), self.grasp_in_base(), self.wrist_in_base()
            ex, ey = t[0] - g[0], t[1] - g[1]
            if math.hypot(ex, ey) < tol:
                return True
            yaw = self.joint('joint_wrist_yaw')
            reach = max(0.1, math.hypot(g[0] - w[0], g[1] - w[1]))
            ok = self.move({'joint_wrist_yaw': yaw + ex / (reach * max(0.3, math.cos(yaw))),
                            'wrist_extension': self.joint('wrist_extension') - ey}, 2.5)
            if not ok:
                return False
        t, g = self.point_in_base(target_map), self.grasp_in_base()
        return math.hypot(t[0] - g[0], t[1] - g[1]) < 2 * tol

    def release_over(self, point_map):
        """Carry whatever is in the gripper over point_map (map frame) and let go."""
        P = self.p
        self._do(self.move({'joint_wrist_pitch': 0.0, 'joint_wrist_yaw': 0.0,
                            'joint_wrist_roll': 0.0}, 3.0), 'set the carrying pose')
        tb, g = self.point_in_base(point_map), self.grasp_in_base()
        offset = tb[0] - g[0]
        if abs(offset) > P['lateral_tol']:
            self.log(f'moving the base {offset:+.3f} m to line up with the drop point')
            self._do(self.shift_base(offset), 'line the base up with the drop point')
        tb, g = self.point_in_base(point_map), self.grasp_in_base()
        lift_offset = g[2] - self.joint('joint_lift')
        lift = self._clamp_lift(tb[2] - lift_offset)
        if abs(lift + lift_offset - tb[2]) > 0.05:
            raise SkillError(f'drop height {tb[2]:.2f} m is outside the arm\'s range')
        self._do(self.move({'joint_lift': lift}, 3.0), 'lift to the drop height')
        tb, g = self.point_in_base(point_map), self.grasp_in_base()
        ext = self.joint('wrist_extension') + (g[1] - tb[1])
        if not (-0.02 <= ext <= P['max_ext']):
            raise SkillError(f'drop point needs arm extension {ext:.2f} m (limit 0 to {P["max_ext"]}): '
                             'reposition the base' + (' closer' if ext > P['max_ext'] else ' further away'))
        self._do(self.move({'wrist_extension': max(0.0, ext)}, 4.0), 'reach over the drop point')
        self.move(self._gripper(P['gripper_open']), 2.0)
        self.move({'wrist_extension': max(0.0, self.joint('wrist_extension') - 0.10)}, 2.0)
        self.stow()
        return 'released'
