#!/usr/bin/env python3
"""ROS 2 node that opens drawers / cabinet doors using articulated_skills.py.

NOT run against the simulator by me: check the TODO list in README.md first.

Handles come from /handles/json (handle_detector.py) or, with
`use_ground_truth:=true handles_file:=<json|yaml>`, from the exporter
handle_ground_truth.py (--json / --yaml).

    ros2 run ... / python3 articulated.py
    ros2 param set /articulated target nearest        # or "id:3" or "1.2,-0.635"
    ros2 service call /open_drawer std_srvs/srv/Trigger
    ros2 service call /open_door   std_srvs/srv/Trigger
    ros2 service call /close_drawer std_srvs/srv/Trigger
    ros2 service call /release_over std_srvs/srv/Trigger   # drops what is in the gripper
    ros2 service call /stow_arm std_srvs/srv/Trigger

Stand the robot at the handle's standoff pose first (Nav2 goal, or
`handle_ground_truth.py` prints the pose).  The node lines the base up
sideways itself but cannot change the distance to the cabinet.
"""
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from articulated_skills import ArticulatedSkills, DEFAULTS, SkillError  # noqa: E402

STREAM_ORDER = ['wrist_extension', 'joint_lift', 'joint_wrist_yaw', 'joint_wrist_pitch',
                'joint_wrist_roll', 'joint_head_pan', 'joint_head_tilt',
                'joint_gripper_finger_left']


class ArticulatedNode(Node, ArticulatedSkills):
    def __init__(self):
        Node.__init__(self, 'articulated')
        self.p = dict(DEFAULTS)
        self.last_open = None
        for key, value in DEFAULTS.items():
            if isinstance(value, bool):
                self.declare_parameter(key, value)
            else:
                self.declare_parameter(key, float(value))
        self.declare_parameter('target', 'nearest')
        self.declare_parameter('use_ground_truth', False)
        self.declare_parameter('handles_file', '')
        self.declare_parameter('base_move_timeout', 20.0)
        self.declare_parameter('release_point', [0.0])    # [x, y, z] in map; 1 value = unset

        cb = ReentrantCallbackGroup()
        self.cb = cb
        self.positions = {}
        self.handles = []
        self.busy = threading.Lock()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/stretch/joint_states', self.on_joints, 10,
                                 callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/handles/json', self.on_handles, latched, callback_group=cb)
        self.traj = ActionClient(self, FollowJointTrajectory,
                                 '/stretch_controller/follow_joint_trajectory', callback_group=cb)
        self.pose_pub = self.create_publisher(Float64MultiArray, '/joint_pose_cmd', 1)
        self.stream_on = self.create_client(Trigger, '/activate_streaming_position', callback_group=cb)
        self.stream_off = self.create_client(Trigger, '/deactivate_streaming_position', callback_group=cb)

        for name, fn in (('open_drawer', self.svc_open_drawer), ('open_door', self.svc_open_door),
                         ('close_drawer', self.svc_close_drawer), ('release_over', self.svc_release),
                         ('stow_arm', self.svc_stow)):
            self.create_service(Trigger, '/' + name, fn, callback_group=cb)
        self.get_logger().info('articulated node ready (waiting for joint states and handles)')

    # ------------------------------------------------------------------ inputs
    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.positions[name] = pos

    def on_handles(self, msg):
        if not self.get_parameter('use_ground_truth').value:
            try:
                self.handles = json.loads(msg.data)
            except ValueError:
                self.get_logger().warning('could not parse /handles/json')

    def load_ground_truth(self):
        path = self.get_parameter('handles_file').value
        with open(path) as f:
            if path.endswith(('.yaml', '.yml')):
                import yaml
                data = yaml.safe_load(f)
            else:
                data = json.load(f)
        if isinstance(data, dict):
            data = data.get('handles', list(data.values()))
        return data

    def candidates(self, kind):
        handles = (self.load_ground_truth() if self.get_parameter('use_ground_truth').value
                   else self.handles)
        return [h for h in handles if h.get('kind') == kind]

    def pick(self, kind):
        """Choose the handle named by the 'target' parameter."""
        options = self.candidates(kind)
        if not options:
            raise SkillError(f'no {kind} handles known yet (is handle_detector running and has it '
                             f'seen them? try use_ground_truth:=true)')
        target = str(self.get_parameter('target').value).strip()
        if target.startswith('id:'):
            want = int(target[3:])
            for h in options:
                if h.get('id') == want:
                    return h
            raise SkillError(f'no {kind} handle with id {want}')
        if ',' in target:
            tx, ty = (float(v) for v in target.split(',')[:2])
            return min(options, key=lambda h: math.hypot(h['position'][0] - tx, h['position'][1] - ty))
        base = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform.translation
        return min(options, key=lambda h: math.hypot(h['position'][0] - base.x, h['position'][1] - base.y))

    # ------------------------------------------------------------------ primitives
    def refresh_params(self):
        for key in DEFAULTS:
            self.p[key] = self.get_parameter(key).value

    def log(self, text):
        self.get_logger().info(text)

    def joint(self, name):
        if name not in self.positions:
            raise SkillError(f'no joint state for {name} yet (is /stretch/joint_states publishing?)')
        return self.positions[name]

    def point_in_base(self, map_xyz):
        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x, point.point.y, point.point.z = (float(c) for c in map_xyz)
        tf = self.tf_buffer.lookup_transform('base_link', 'map', Time())
        p = do_transform_point(point, tf).point
        return (p.x, p.y, p.z)

    def _frame_in_base(self, frame):
        t = self.tf_buffer.lookup_transform('base_link', frame, Time()).transform.translation
        return (t.x, t.y, t.z)

    def grasp_in_base(self):
        return self._frame_in_base('link_grasp_center')

    def wrist_in_base(self):
        return self._frame_in_base('link_wrist_yaw')

    def grasp_in_map(self):
        t = self.tf_buffer.lookup_transform('map', 'link_grasp_center', Time()).transform.translation
        return (t.x, t.y, t.z)

    def move(self, targets, secs=3.0):
        if not self.traj.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('joint trajectory action server not available')
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(targets)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in targets.values()]
        point.time_from_start.sec = int(secs)
        point.time_from_start.nanosec = int((secs - int(secs)) * 1e9)
        goal.trajectory.points = [point]
        done = threading.Event()
        box = {}

        def got_goal(fut):
            box['handle'] = fut.result()
            if not box['handle'].accepted:
                done.set()
                return
            box['handle'].get_result_async().add_done_callback(lambda f: (box.update(res=f.result()), done.set()))

        self.traj.send_goal_async(goal).add_done_callback(got_goal)
        if not done.wait(secs + 8.0) or not box.get('handle') or not box['handle'].accepted or 'res' not in box:
            return False
        time.sleep(0.3)                                  # let joint_states catch up
        return True

    def _call(self, client, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return False
        done = threading.Event()
        client.call_async(Trigger.Request()).add_done_callback(lambda _f: done.set())
        return done.wait(timeout)

    def shift_base(self, offset):
        """Slide the base sideways by `offset` m (+ = base_link +x), same method as grabJam."""
        start = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform.translation
        start_xy = (start.x, start.y)
        if not self._call(self.stream_on):
            return False
        p = self.positions
        qpos = [p[n] for n in STREAM_ORDER] + [float(offset), 0.0]
        self.pose_pub.publish(Float64MultiArray(data=[float(v) for v in qpos]))
        deadline = time.time() + float(self.get_parameter('base_move_timeout').value)
        while time.time() < deadline:
            time.sleep(0.25)
            now = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform.translation
            if math.hypot(now.x - start_xy[0], now.y - start_xy[1]) >= abs(offset) - 0.01:
                break
        self._call(self.stream_off)
        time.sleep(0.5)
        return True

    # ------------------------------------------------------------------ services
    def run(self, response, fn):
        if not self.busy.acquire(blocking=False):
            response.success, response.message = False, 'another skill is still running'
            return response
        try:
            self.refresh_params()
            response.message = fn() or 'done'
            response.success = True
        except SkillError as exc:
            self.get_logger().error(str(exc))
            response.success, response.message = False, str(exc)
        except Exception as exc:                          # TF problems etc.: report, never crash the node
            self.get_logger().error(f'{type(exc).__name__}: {exc}')
            response.success, response.message = False, f'{type(exc).__name__}: {exc}'
        finally:
            self.busy.release()
        return response

    def svc_open_drawer(self, _req, res):
        return self.run(res, lambda: self.open_drawer(self.pick('drawer')))

    def svc_open_door(self, _req, res):
        return self.run(res, lambda: self.open_door(self.pick('door')))

    def svc_close_drawer(self, _req, res):
        return self.run(res, lambda: self.close_drawer())

    def svc_stow(self, _req, res):
        return self.run(res, lambda: (self.stow(), 'stowed')[1])

    def svc_release(self, _req, res):
        def go():
            point = None
            try:
                raw = self.get_parameter('release_point').value
                if len(raw) == 3:
                    point = list(raw)
            except Exception:
                pass
            if point is None:
                if not self.last_open:
                    raise SkillError('no release_point set and no drawer opened by this node')
                point = self.last_open['drop_point']
            self.release_over(point)
            return f'released over {[round(c, 3) for c in point]}'
        return self.run(res, go)


def main(args=None):
    rclpy.init(args=args)
    node = ArticulatedNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
