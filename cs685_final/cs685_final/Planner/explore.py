#!/usr/bin/env python3
"""Plan with PDDL on /trigger_explore, then execute the plan through Nav2.

    PDDL domain + problem -> BFS planner -> symbolic actions
      -> waypoint table -> NavigateToPose goals -> confirmed results

The service callback only plans and checks readiness (milliseconds, no
waiting); a worker thread sends the goals. Symbolic state advances only
after an action's goals all succeed (see cs685_planning.task_executor).
"""

import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_srvs.srv import Trigger
import tf2_ros

from cs685_planning import resolve_problem, resource_path
from cs685_planning.strips_planner import (
    PDDLError, PlanningError, load_and_plan, plan_bfs, validate_plan)
from cs685_planning.task_executor import (
    PlanExecutor, TaskWaypoints, describe_state, ground_robot_location)

STATUS_NAMES = {
    getattr(GoalStatus, name): name[len("STATUS_"):]
    for name in dir(GoalStatus) if name.startswith("STATUS_")
}


class Explorer(Node):
    def __init__(self):
        super().__init__("cs685_explorer")
        self.domain_file = self.declare_parameter(
            "domain_file", resource_path("pddl", "domain.pddl")).value
        self.declare_parameter("problem", "explore_both_rooms")
        self.waypoints_file = self.declare_parameter(
            "waypoints_file",
            resource_path("config", "task_waypoints.yaml")).value
        self.robot_frame = self.declare_parameter(
            "robot_frame", "base_link").value
        self.goal_timeout = self.declare_parameter(
            "goal_timeout_sec", 180.0).value
        self.response_timeout = self.declare_parameter(
            "goal_response_timeout_sec", 10.0).value

        group = ReentrantCallbackGroup()
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose",
                                   callback_group=group)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Poll bt_navigator's lifecycle state in the background so the
        # trigger callback can check it without waiting on a service.
        self.navigator_state = None
        self.state_client = self.create_client(
            GetState, "/bt_navigator/get_state", callback_group=group)
        self.state_request = None
        self.create_timer(1.0, self.poll_navigator, callback_group=group)

        self.latest_map = None
        self.create_subscription(
            OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)

        self.lock = threading.Lock()
        self.worker = None
        self.stop_event = threading.Event()
        self.active_goal = None

        self.create_service(Trigger, "/trigger_explore", self.trigger,
                            callback_group=group)
        self.create_service(Trigger, "/cancel_explore", self.cancel,
                            callback_group=group)
        self.get_logger().info(
            "Ready for /trigger_explore (problem: "
            f"{self.get_parameter('problem').value})")

    # ------------------------------------------------------------ readiness

    def poll_navigator(self):
        if not self.state_client.service_is_ready():
            self.navigator_state = None
            return
        if self.state_request is None or self.state_request.done():
            self.state_request = self.state_client.call_async(
                GetState.Request())
            self.state_request.add_done_callback(self.on_navigator_state)

    def on_navigator_state(self, future):
        try:
            self.navigator_state = future.result().current_state.id
        except Exception:  # service went away mid-call
            self.navigator_state = None

    def on_map(self, msg):
        self.latest_map = msg

    def robot_pose(self, waypoints):
        """Latest (x, y) of the robot in the waypoint frame, or raise."""
        transform = self.tf_buffer.lookup_transform(
            waypoints.frame_id, self.robot_frame, Time())
        translation = transform.transform.translation
        return translation.x, translation.y

    def readiness_error(self):
        if not self.client.server_is_ready():
            return "Nav2 /navigate_to_pose action server is not available."
        if self.navigator_state != State.PRIMARY_STATE_ACTIVE:
            return ("bt_navigator is not active yet; wait for "
                    "'Managed nodes are active'.")
        return None

    # -------------------------------------------------------------- service

    def trigger(self, request, response):
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                response.success = False
                response.message = ("A plan is already executing; call "
                                    "/cancel_explore to stop it first.")
                return response

            try:
                waypoints = TaskWaypoints.from_file(self.waypoints_file)
                problem_path = resolve_problem(
                    self.get_parameter("problem").value)
                domain, problem, _ = load_and_plan(self.domain_file,
                                                   problem_path)
            except (OSError, PDDLError, PlanningError, KeyError,
                    ValueError) as error:
                return self.reject(response, f"Planning failed: {error}")

            error = self.readiness_error()
            if error:
                return self.reject(response, error)

            try:
                x, y = self.robot_pose(waypoints)
            except tf2_ros.TransformException as error:
                return self.reject(
                    response,
                    f"Localization not ready ({waypoints.frame_id} -> "
                    f"{self.robot_frame} unavailable: {error}). In saved-map "
                    "mode, set the pose with RViz '2D Pose Estimate'.")
            location = waypoints.locate(x, y)
            if location is None:
                return self.reject(
                    response, f"Robot at ({x:.2f}, {y:.2f}) is outside every "
                    "configured region; drive it into a room first.")

            try:
                # Replace the problem's (at ?) fact with the observed room.
                problem = ground_robot_location(problem, location)
                plan = plan_bfs(domain, problem)
                validate_plan(problem, plan)
                waypoints.check_plan(plan)
            except PlanningError as error:
                return self.reject(response, f"Planning failed: {error}")

            self.log_plan(problem, plan, location, x, y)
            if not plan:
                response.success = True
                response.message = "Goal already satisfied; nothing to do."
                return response

            self.stop_event.clear()
            self.worker = threading.Thread(
                target=self.execute, args=(problem, plan, waypoints),
                daemon=True)
            self.worker.start()
            response.success = True
            response.message = (
                f"Executing {len(plan)}-action plan for '{problem.name}': "
                + " ".join(str(step) for step in plan))
            return response

    def cancel(self, request, response):
        if self.worker is None or not self.worker.is_alive():
            response.success = False
            response.message = "No plan is executing."
            return response
        self.stop_event.set()
        response.success = True
        response.message = "Cancelling the current plan."
        return response

    def reject(self, response, message):
        self.get_logger().error(message)
        response.success = False
        response.message = message
        return response

    def log_plan(self, problem, plan, location, x, y):
        log = self.get_logger()
        log.info(f"Robot at ({x:.2f}, {y:.2f}) is in '{location}'.")
        log.info(f"Problem '{problem.name}': init "
                 f"{describe_state(problem.init)}; goal "
                 f"{describe_state(problem.goal)}")
        log.info(f"Plan ({len(plan)} actions): "
                 + " ".join(str(step) for step in plan))

    # ------------------------------------------------------------ execution

    def execute(self, problem, plan, waypoints):
        executor = PlanExecutor(
            problem, plan, waypoints,
            navigate=lambda point: self.navigate(point, waypoints.frame_id),
            locate=lambda: self.locate(waypoints),
            log=self.get_logger().info,
            should_stop=self.stop_event.is_set)
        result = executor.run()
        if result.succeeded:
            self.get_logger().info(result.message)
            self.report_coverage(waypoints)
        else:
            self.get_logger().error(
                f"Plan stopped: {result.message} Completed "
                f"{len(result.completed)}/{len(plan)}; symbolic state: "
                f"{describe_state(result.state)}")

    def locate(self, waypoints):
        try:
            return waypoints.locate(*self.robot_pose(waypoints))
        except tf2_ros.TransformException:
            return None

    def navigate(self, point, frame_id):
        """Send one NavigateToPose goal and wait for it in this thread."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = point.x
        goal.pose.pose.position.y = point.y
        goal.pose.pose.orientation.z = math.sin(point.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(point.yaw / 2.0)

        if not self.client.server_is_ready():
            return False, "navigate_to_pose server disappeared"
        send = self.client.send_goal_async(goal)
        if not self.wait(send, self.response_timeout):
            if self.stop_event.is_set():
                return False, "cancelled by request"
            return False, (f"no goal response within "
                           f"{self.response_timeout:.0f} s")
        handle = send.result()
        if not handle.accepted:
            return False, "Nav2 rejected the goal"

        self.active_goal = handle
        try:
            result = handle.get_result_async()
            if not self.wait(result, self.goal_timeout):
                reason = ("cancelled by request" if self.stop_event.is_set()
                          else f"timed out after {self.goal_timeout:.0f} s")
                self.cancel_goal(handle)
                return False, reason
            status = result.result().status
        finally:
            self.active_goal = None
        if status != GoalStatus.STATUS_SUCCEEDED:
            return False, f"Nav2 finished with {STATUS_NAMES.get(status)}"
        return True, "succeeded"

    def wait(self, future, timeout):
        """Poll a future; return False on timeout or cancellation request."""
        deadline = time.monotonic() + timeout
        while not future.done():
            if self.stop_event.is_set() or time.monotonic() > deadline \
                    or not rclpy.ok():
                return False
            time.sleep(0.05)
        return True

    def cancel_goal(self, handle):
        cancel = handle.cancel_goal_async()
        deadline = time.monotonic() + 2.0
        while not cancel.done() and time.monotonic() < deadline \
                and rclpy.ok():
            time.sleep(0.05)
        self.get_logger().warn("Cancelled the active Nav2 goal.")

    def shutdown(self):
        """Stop the worker and cancel any goal while the executor spins.

        Bounded well under ros2 launch's 5 s SIGINT -> SIGTERM escalation.
        """
        self.stop_event.set()
        if self.worker is not None:
            self.worker.join(timeout=2.5)

    def report_coverage(self, waypoints):
        """Log the share of known /map cells in each region.

        A successful plan only means its waypoints were reached; this
        reports how much of each room the map actually contains.
        """
        grid = self.latest_map
        if grid is None:
            self.get_logger().warn("No /map received; coverage unknown.")
            return
        info = grid.info
        resolution = info.resolution
        parts = []
        for name, region in waypoints.regions.items():
            known = total = 0
            # Skip a 0.1 m border so wall cells at the boundary don't count.
            x = region.x_min + 0.1
            while x < region.x_max - 0.1:
                y = region.y_min + 0.1
                while y < region.y_max - 0.1:
                    col = int((x - info.origin.position.x) / resolution)
                    row = int((y - info.origin.position.y) / resolution)
                    total += 1
                    if 0 <= col < info.width and 0 <= row < info.height \
                            and grid.data[row * info.width + col] != -1:
                        known += 1
                    y += resolution
                x += resolution
            parts.append(f"{name} {100.0 * known / max(total, 1):.0f}%")
        self.get_logger().info(
            "Map coverage (known cells per region): " + ", ".join(parts)
            + ". Inspect the map in RViz before saving.")


def main():
    # Handle Ctrl-C ourselves so the context stays valid long enough to
    # cancel the active Nav2 goal.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        while rclpy.ok() and spin.is_alive():
            spin.join(timeout=0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # The executor keeps spinning here so the cancel request can go out.
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
