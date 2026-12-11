#!/usr/bin/env python3
"""Explore the map with frontier goals and look for the water bottle and milk carton.

Needs: Nav2 running (map + /navigate_to_pose), object_detector.py running (head camera),
the Stretch joint trajectory action.  NOT run by me against the simulator.

  ros2 service call /start_search  std_srvs/srv/Trigger     # explore until both are found
  ros2 service call /cancel_search std_srvs/srv/Trigger
  ros2 param set /search goto_label "water bottle"
  ros2 service call /goto_object   std_srvs/srv/Trigger     # drive to a good grab pose

At every stop the head pans left/right so the camera sees the whole room, and the
registry in /objects/json decides when an object counts as found (min_hits detections).
After each found object the node stays quiet; /goto_object then stands the robot
`standoff` m away with its right side toward the object (the way grabJam expects).
Then: ros2 param set /grab_jam marker_id 101   (bottle)  or 102 (milk), and call /start_grab.
"""
import json
import math
import os
import sys
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frontier as fr  # noqa: E402

TARGETS = ['water bottle', 'milk carton']


class SearchNode(Node):
    def __init__(self):
        super().__init__('search')
        p = self.declare_parameter
        p('targets', TARGETS)
        p('pan_angles', [-1.2, -0.6, 0.0, 0.6, 1.2])      # head pan sweep at each stop (rad)
        p('head_tilt', -0.35)
        p('dwell', 1.2)                                   # seconds at each pan angle
        p('standoff', 0.65)
        p('footprint', 0.30)
        p('min_frontier_cells', 8)
        p('nav_timeout', 90.0)
        p('max_goals', 40)
        p('coverage_waypoints', [0.0])                    # flat [x1,y1,x2,y2,...] used when no frontier is left
        p('goto_label', 'water bottle')

        cb = ReentrantCallbackGroup()
        self.grid, self.objects, self.running = None, {}, False
        self.busy, self.cancel = threading.Lock(), threading.Event()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched, callback_group=cb)
        self.create_subscription(String, '/objects/json', self.on_objects, latched, callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=cb)
        self.traj = ActionClient(self, FollowJointTrajectory,
                                 '/stretch_controller/follow_joint_trajectory', callback_group=cb)
        self.create_service(Trigger, '/start_search', self.svc_start, callback_group=cb)
        self.create_service(Trigger, '/cancel_search', self.svc_cancel, callback_group=cb)
        self.create_service(Trigger, '/goto_object', self.svc_goto, callback_group=cb)
        self.get_logger().info('search node ready: call /start_search')

    # ------------------------------------------------------------ inputs
    def on_map(self, msg):
        self.grid = fr.Grid(msg.data, msg.info.width, msg.info.height, msg.info.resolution,
                            msg.info.origin.position.x, msg.info.origin.position.y)

    def on_objects(self, msg):
        try:
            self.objects = {o['label']: o for o in json.loads(msg.data)}
        except ValueError:
            pass

    def robot_xy(self):
        t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        yaw = math.atan2(2 * (t.rotation.w * t.rotation.z + t.rotation.x * t.rotation.y),
                         1 - 2 * (t.rotation.y ** 2 + t.rotation.z ** 2))
        return (t.translation.x, t.translation.y), yaw

    def found(self, label):
        o = self.objects.get(label)
        return o if o and o.get('confirmed') else None

    def all_found(self):
        return all(self.found(t) for t in self.get_parameter('targets').value)

    # ------------------------------------------------------------ robot actions
    def wait(self, event, timeout):
        end = time.time() + timeout
        while not event.is_set() and time.time() < end and not self.cancel.is_set():
            time.sleep(0.1)
        return event.is_set()

    def head_to(self, pan, tilt, secs=1.5):
        if not self.traj.wait_for_server(timeout_sec=3.0):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint_head_pan', 'joint_head_tilt']
        pt = JointTrajectoryPoint()
        pt.positions = [float(pan), float(tilt)]
        pt.time_from_start.sec = int(secs)
        pt.time_from_start.nanosec = int((secs % 1) * 1e9)
        goal.trajectory.points = [pt]
        done = threading.Event()

        def accepted(fut):
            h = fut.result()
            if h.accepted:
                h.get_result_async().add_done_callback(lambda _f: done.set())
            else:
                done.set()
        self.traj.send_goal_async(goal).add_done_callback(accepted)
        return self.wait(done, secs + 4.0)

    def scan(self):
        """Pan the head across the room, stopping early if both objects are confirmed."""
        tilt = self.get_parameter('head_tilt').value
        for pan in self.get_parameter('pan_angles').value:
            if self.cancel.is_set() or self.all_found():
                break
            self.head_to(pan, tilt)
            time.sleep(self.get_parameter('dwell').value)
        self.head_to(0.0, tilt)

    def navigate(self, x, y, yaw=None):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('/navigate_to_pose not available (is Nav2 up?)')
            return False
        if yaw is None:                                      # face the direction of travel
            (rx, ry), _ = self.robot_xy()
            yaw = math.atan2(y - ry, x - rx)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        box, accepted_evt, done = {}, threading.Event(), threading.Event()

        def accepted(fut):
            box['h'] = fut.result()
            accepted_evt.set()
            if box['h'].accepted:
                box['h'].get_result_async().add_done_callback(lambda f: (box.update(r=f.result()), done.set()))
            else:
                done.set()
        self.nav.send_goal_async(goal).add_done_callback(accepted)
        accepted_evt.wait(5.0)
        if not box.get('h') or not box['h'].accepted:
            return False
        if not self.wait(done, self.get_parameter('nav_timeout').value):
            box['h'].cancel_goal_async()
            return False
        return box['r'].status == 4                           # GoalStatus.STATUS_SUCCEEDED

    # ------------------------------------------------------------ search loop
    def search(self):
        blacklist, goals = [], 0
        coverage = list(self.get_parameter('coverage_waypoints').value)
        coverage = [(coverage[i], coverage[i + 1]) for i in range(0, len(coverage) - 1, 2)] if len(coverage) > 1 else []
        self.scan()
        while not self.cancel.is_set() and not self.all_found():
            goals += 1
            if goals > self.get_parameter('max_goals').value:
                return 'stopped: max_goals reached'
            if self.grid is None:
                return 'no /map received (is the map server / SLAM running?)'
            pos, _ = self.robot_xy()
            cls = fr.find_frontiers(self.grid, pos, self.get_parameter('min_frontier_cells').value)
            pick = fr.choose_frontier(cls, pos, blacklist)
            if pick is not None:
                goal = pick['xy']
                self.get_logger().info(f'goal {goals}: frontier at ({goal[0]:.2f}, {goal[1]:.2f}), size {pick["size"]}')
            elif coverage:
                goal = coverage.pop(0)
                self.get_logger().info(f'goal {goals}: coverage waypoint ({goal[0]:.2f}, {goal[1]:.2f})')
            else:
                break
            if self.navigate(*goal):
                self.scan()
            else:
                blacklist.append(goal)
                self.get_logger().warning('goal failed, blacklisted')
        if self.cancel.is_set():
            return 'cancelled'
        missing = [t for t in self.get_parameter('targets').value if not self.found(t)]
        return 'found everything' if not missing else f'explored everything reachable; not found: {missing}'

    def summary(self):
        return {t: (self.found(t) or {}).get('position') for t in self.get_parameter('targets').value}

    # ------------------------------------------------------------ services
    def svc_start(self, _req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'a search or move is already running'
            return res
        self.cancel.clear()
        threading.Thread(target=self._run, daemon=True).start()
        res.success, res.message = True, 'search started (watch the log)'
        return res

    def _run(self):
        try:
            result = self.search()
            self.get_logger().info(f'{result}: {self.summary()}')
        except Exception as exc:
            self.get_logger().error(f'search crashed: {type(exc).__name__}: {exc}')
        finally:
            self.busy.release()

    def svc_cancel(self, _req, res):
        self.cancel.set()
        res.success, res.message = True, 'cancel requested'
        return res

    def svc_goto(self, _req, res):
        label = self.get_parameter('goto_label').value
        obj = self.found(label)
        if not obj:
            res.success, res.message = False, f'{label!r} has not been found yet: {self.summary()}'
            return res
        if self.grid is None:
            res.success, res.message = False, 'no /map yet'
            return res
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'a search or move is already running'
            return res
        self.cancel.clear()
        try:
            pos, _ = self.robot_xy()
            pose = fr.approach_pose(self.grid, obj['position'][:2], pos,
                                    self.get_parameter('standoff').value, self.get_parameter('footprint').value)
            if pose is None:
                res.success, res.message = False, 'no free standing spot around the object (see standoff/footprint)'
                return res
            ok = self.navigate(*pose)
            res.success = ok
            res.message = (f'at ({pose[0]:.2f}, {pose[1]:.2f}, yaw {pose[2]:.2f}) facing {label!r}; now start grabJam'
                           if ok else 'Nav2 could not reach the grab pose')
        finally:
            self.busy.release()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = SearchNode()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
