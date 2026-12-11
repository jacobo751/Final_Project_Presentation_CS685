import math
from collections import deque
import rclpy
import numpy as np

from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.time import Time

from visualization_msgs.msg import MarkerArray
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_pose_stamped, do_transform_point

from cs685_fall26_materials.action import ExecuteCartesianPoint 

from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray


class GrabJam(Node):

    def __init__(self):
        super().__init__('grab_jam')
        self.positions = {}
        self.subscription = self.create_subscription(
            JointState, '/stretch/joint_states', self.on_joint_states, 10
        )
        self.client = ActionClient(
            self, FollowJointTrajectory, '/stretch_controller/follow_joint_trajectory',
        )

        # Camera related and map related poses for the jam jar, and if we see the jar or not.
        self.jar_pose = None
        self.jar_pose_map = None
        self.jar_found = None
        # This is the saved version which is used for the IK part, helpful for comparing with this and the gripper one.
        self.saved_jar_pose_map = None
        self.marker_subscription = self.create_subscription(
            MarkerArray, '/aruco/marker_array', self.on_marker_array, 10
        )
        self.gripper_jar_pose = None
        self.gripper_jar_pose_map = None
        self.saved_gripper_jar_pose_map = None
        self.visual_servo_started = False
        self.visual_servo_done = False
        self.gripper_marker_subscription = self.create_subscription(
            MarkerArray, '/gripper_aruco/marker_array', self.on_gripper_marker_array, 10
        )
        
        # Buffer and inverse kinematics client, going to use a robot_kinematics node to do all the work.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.ik_client = ActionClient(self, ExecuteCartesianPoint, '/milestoneII/execute_cartesian_point')

        # Check if grab is ready, a servive trigger call to run this node, 
        # and then check if the grab is started so that we dont restart over and over while it looks for the aruco marker.
        self.ready_grab = False

        self.grab_service = self.create_service(Trigger, '/start_grab', self.grab_startup)
        self.reset_grab_service = self.create_service(Trigger, '/reset_grab', self.reset_service)

        self.grab_started = False

        self.ik_complete = False

        # Visual servo variables, adding as needed
        # We moving the servo, for adjusting?
        self.servo_motion = False
        self.servo_x_tol = 0.015
        # Along the arm it must be tight: stopping ~1.3 cm short made the fingers squeeze the front of the jar
        # and pop it out.
        self.servo_y_tol = 0.006
        self.servo_z_tol = 0.015
        # Servo steps: straighten the wrist, align yaw/lift, extend into the jar, then correct.
        self.servo_stage = 'straighten'
        self.servo_tries = 0
        # Few corrections: once the fingers touch the jar, pushing further just shoves it away.
        self.servo_max_tries = 3
        self.servo_ext_goal = None
        self.servo_step_timer = None
        # Wrist pitch for the approach: level. Tilting it down made the fingertips catch the counter.
        self.servo_pitch = 0.0
        # Gripper values are on the simulator's scale: about -0.376 (closed) to 0.56 (open).
        # -0.01 barely touched the jar and it slipped; -0.376 squeezed so hard the jar shot away.
        self.gripper_open = 0.5
        self.gripper_close = -0.15
        # Before grabbing, slide the base so the jar is straight in line with the arm. If the wrist has to
        # turn toward the jar instead, the open fingers come in at an angle and push the jar away.
        # In this simulator cmd_vel drifts, so the base is moved with the driver's streaming position command.
        self.joint_pose_pub = self.create_publisher(Float64MultiArray, '/joint_pose_cmd', 1)
        self.streaming_on_client = self.create_client(Trigger, '/activate_streaming_position')
        self.streaming_off_client = self.create_client(Trigger, '/deactivate_streaming_position')
        self.base_align_tol = 0.01
        self.base_aligned = False
        self.find_jar_timer = None
        self.find_jar_deadline = None
        self.find_jar_timeout = 60.0
        # Recent jar positions (map) from both cameras. Single head-camera readings vary by ~1.5 cm,
        # so the grab uses the median of several.
        self.jar_samples = deque(maxlen = 30)
        self.min_jar_samples = 8
        # With a level wrist, the wrist housing hits the counter's front edge below this lift height.
        self.min_lift = 0.857
        # Pose for measuring the jar: the marker is on the lid, and from the starting pose both cameras see it
        # at a shallow angle and often miss it. From a bit higher, looking slightly down, they see it steadily.
        self.look_pose = {'joint_lift': 1.0, 'joint_wrist_pitch': -0.3, 'wrist_extension': 0.05, 'joint_wrist_yaw': 0.0}
        self.base_align_timer = None
        self.base_align_deadline = None
        # Distance from the wrist yaw joint to the grasp center, measured once the wrist pitch is set.
        self.wrist_reach = None
        # The IK goes to a point this far in front of the jar, so the arm doesn't hit it on the way.
        self.pre_grasp_back = 0.15
        self.pre_grasp_up = 0.04
        # How high to lift the jar off the counter at the end.
        self.lift_height = 0.10
        self.servo_gain = 0.5
        self.servo_max_step = 0.01

        # To adjust y-value for visual servoing.
        self.cmd_pub = self.create_publisher(Twist, '/stretch/cmd_vel', 10)
        # Variables for the base movement
        self.base_x_gain = 0.05
        self.base_max_speed = 0.005
        self.base_move_dur = 0.05
        self.base_move_timer = None
        # For the direction we need to move just flip this for multiplication to adjust left-right
        self.base_x_sign = 1.0

        # We need to find the counter's height and the objects top to find the middle to grab it, so we need some more stuff still...
        # The marker is on the lid. Grabbing ~1.6 cm under where it is measured worked; higher, the fingers
        # only pinch the lid and the jar slips out (lower is limited by min_lift).
        self.z_grab_offset = 0.016

        # Per-object settings, these can be changed between grabs to grab different items like the water bottle.
        #   ros2 param set /grab_jam marker_id 101 ; ro2 param set /grab_jam z_grab_offset 0.07
        # By default is for the jam jar below. The water bottle and the milk carton are 101 and 102 respectively.
        self.declare_parameter('marker_id', 100)
        self.declare_parameter('z_grab_offset', 0.016)
        self.declare_parameter('gripper_close', -0.15)
        self.declare_parameter('min_lift', 0.857)
        self.marker_id = 100

        # self.pc_sub = self.create_subscription(PointCloud2, '/gripper_camera/depth/color/points', self.on_find_lid_counter, qos_profile_sensor_data)
        self.visual_servo_timer = None
        self.visual_servo_delay = 1.0

    def load_object_parameters(self):
        self.marker_id = int(self.get_parameter('marker_id').value)
        self.z_grab_offset = float(self.get_parameter('z_grab_offset').value)
        self.gripper_close = float(self.get_parameter('gripper_close').value)
        self.min_lift = float(self.get_parameter('min_lift').value)

    def reset_state(self):
        # Reset the state to the beginning right after start-up so its ready to grab a second item.
        for name in ('find_jar_timer', 'base_align_timer', 'servo_step_timer', 'visual_servo_timer', 'base_move_timer'):
            timer = getattr(self, name)
            if timer is not None:
                timer.cancel()
                self.destroy_timer(timer)
                setattr(self, name, None)

        self.jar_pose = self.jar_pose_map = self.jar_found = None
        self.saved_jar_pose_map = None
        self.gripper_jar_pose = self.gripper_jar_pose_map = None
        self.saved_gripper_jar_pose_map = None
        self.jar_samples.clear()
        self.ready_grab = self.grab_started = self.ik_complete = False
        self.visual_servo_started = self.visual_servo_done = False
        self.servo_motion = False
        self.servo_stage = 'straighten'
        self.servo_tries = 0
        self.servo_ext_goal = None
        self.base_aligned = False
        self.wrist_reach = None

    def reset_service(self, request, response):
        self.reset_state()
        response.success = True
        response.message = 'Grab sate reset. Call /start_grab for the next object.'
        return response

    def grab_startup(self, request, response):

        if self.visual_servo_done:
            self.reset_state()
        if self.ready_grab or self.grab_started:
            response.success = False
            response.message = 'Grab sequence has started already.'
            return response

        #self.get_logger().info('Starting grab sequence. Time for jam.')
        self.load_object_parameters()
        self.get_logger().info(f'Starting grab sequence for marker {self.marker_id}, grabbing {self.z_grab_offset:.3f} m below its top')
        self.grab_started = True
        # Open first: that also moves the fingers out of the gripper camera's view of the jar.
        self.open_gripper()

        response.success = True
        response.message = 'Grab sequence has started.'

        return response

    # How far the jar is to the side of the arm's line (base_link x), which only the base can fix.
    def base_offset(self):
        jar = self.jar_target_base()
        wrist = self.frame_in_base('link_wrist_yaw')
        return jar.x - wrist.x

    # Wait (up to find_jar_timeout) until the cameras have seen the jar several times, then use the median
    # position. First call: before the base moves. Second call (base_aligned): refine it, now that the
    # gripper camera has a close, clear view, and then reach for the jar.
    def find_jar(self):
        if self.find_jar_timer is None:
            self.jar_samples.clear()
            self.find_jar_deadline = self.get_clock().now().nanoseconds + int(self.find_jar_timeout * 1e9)
            self.find_jar_timer = self.create_timer(0.5, self.find_jar)
            self.get_logger().info('Measuring the jam jar position with the head and gripper cameras...')
            return
        timed_out = self.get_clock().now().nanoseconds > self.find_jar_deadline
        if len(self.jar_samples) < self.min_jar_samples and not timed_out:
            return
        self.find_jar_timer.cancel()
        self.destroy_timer(self.find_jar_timer)
        self.find_jar_timer = None
        if not self.jar_samples:
            if self.base_aligned and self.saved_jar_pose_map is not None:
                self.get_logger().warning('No new detections after moving the base, using the first measurement.')
                self.reach_for_jar()
                return
            self.get_logger().error('Neither camera found the jam jar. Restart grabJam.py and try again.')
            self.grab_started = False
            return
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(np.median([p.x for p in self.jar_samples]))
        pose.pose.position.y = float(np.median([p.y for p in self.jar_samples]))
        pose.pose.position.z = float(np.median([p.z for p in self.jar_samples]))
        pose.pose.orientation.w = 1.0
        p = pose.pose.position
        self.get_logger().info(f'Jam jar at (median of {len(self.jar_samples)} detections): x = {p.x:.3f}, y = {p.y:.3f}, z = {p.z:.3f}')
        # The jar doesn't move, so keep this pose for the rest of the grab (the base and arm may block the cameras).
        self.saved_jar_pose_map = pose
        if self.base_aligned:
            self.reach_for_jar()
        else:
            self.start_base_align()

    def start_base_align(self):
        offset = self.base_offset()
        if abs(offset) <= self.base_align_tol:
            self.get_logger().info(f'Base is already lined up with the jar (off by {offset:.3f} m).')
            self.base_aligned = True
            self.open_gripper()
            return
        self.get_logger().info(f'Moving the base {offset:.3f} m to line the arm up with the jar...')
        self.streaming_on_client.wait_for_service(timeout_sec = 5.0)
        future = self.streaming_on_client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self.send_base_move(offset))

    def send_base_move(self, offset):
        # The streaming command sets every joint, so send the current values and move only the base.
        # Order: arm, lift, wrist yaw, pitch, roll, head pan, head tilt, gripper, base translate, base rotate.
        p = self.positions
        qpos = [p['wrist_extension'], p['joint_lift'], p['joint_wrist_yaw'], p['joint_wrist_pitch'],
                p['joint_wrist_roll'], p['joint_head_pan'], p['joint_head_tilt'],
                p['joint_gripper_finger_left'], offset, 0.0]
        self.joint_pose_pub.publish(Float64MultiArray(data = [float(v) for v in qpos]))
        self.base_align_deadline = self.get_clock().now().nanoseconds + int(20e9)
        self.base_align_timer = self.create_timer(0.5, self.check_base_align)

    def check_base_align(self):
        offset = self.base_offset()
        timed_out = self.get_clock().now().nanoseconds > self.base_align_deadline
        if abs(offset) > self.base_align_tol and not timed_out:
            return
        self.base_align_timer.cancel()
        self.destroy_timer(self.base_align_timer)
        self.base_align_timer = None
        self.streaming_off_client.call_async(Trigger.Request())
        if timed_out:
            self.get_logger().warning(f'Base move timed out, still off by {offset:.3f} m. Continuing anyway.')
        else:
            self.get_logger().info(f'Base lined up with the jar (off by {offset:.3f} m).')
        self.base_aligned = True
        # The streaming command also sets the gripper, so open it again before reaching.
        self.open_gripper()

    def open_gripper(self):
        # Open the gripper preemptively, and move to the pose where the cameras can measure the jar.
        self.get_logger().info('Opening grippers to grab item, and looking at the jar...')

        targets = {'joint_gripper_finger_left': self.gripper_open, 'joint_gripper_finger_right': self.gripper_open}
        targets.update(self.look_pose)
        future = self.move_to(targets)
        if future is None:
            self.get_logger().error('Initial gripper opening goal could not be sent.')
            return
        
        future.add_done_callback(self.gripper_open_response)


    def on_joint_states(self, msg):
        self.positions = dict(zip(msg.name, msg.position))

    # To find the middle of an object we need to find the top and the counter.
    def on_find_lid_counter(self, msg):
        # Wait till IK is done so we know we're close enough to see the aruco point
        if not self.ik_complete:
            self.get_logger().info('Waiting for IK to be done to get the half-height', throttle_duration_sec = 2.0)
            return
        if self.z_grab_offset is not None:
            return

        self.get_logger().info('Point cloud receieved')
        # Takes ONLY the z values from the point cloud subscription.
        z_coords = np.array([
            p[0] for p in point_cloud2.read_points(msg, field_names = ('z',), skip_nans = True)
        ])

        if len(z_coords) < 100:
            return
        z_lid = np.percentile(z_coords, 5)
        z_counter = np.percentile(z_coords, 85)
        self.get_logger().info(f'z lid: {z_lid:.3f}, z counter: {z_counter:.3f}')
        if z_counter > z_lid + 0.02:
            self.z_grab_offset = float(0.5 * (z_counter - z_lid))
            self.get_logger().info(f'Found the half-height of the object (Jam jar): {self.z_grab_offset:.3f}')

    def on_marker_array(self, msg):
        for marker in msg.markers:
            if marker.id == self.marker_id:
                pose = PoseStamped()
                pose.header = marker.header
                pose.pose = marker.pose

                self.jar_pose = pose
                self.jar_found = True

                # tf2 Part to put the found jar into a map frame for IK
                try:
                    # Transform FROM the marker's camera frame TO map.
                    transform = self.tf_buffer.lookup_transform(
                        "map",
                        pose.header.frame_id,
                        Time(),
                    )
                    map_pose = do_transform_pose_stamped(pose, transform)
                    self.jar_pose_map = map_pose
                    self.jar_samples.append(map_pose.pose.position)

                    x = self.jar_pose_map.pose.position.x
                    y = self.jar_pose_map.pose.position.y
                    z = self.jar_pose_map.pose.position.z

                    self.get_logger().info(
                        f'Jam jar located at position: x = {x:.3f}, y = {y:.3f}, z = {z:.3f},'
                        f'pose = {self.jar_pose_map is not None}, ready = {self.ready_grab}',
                        throttle_duration_sec = 2.0
                    )

                    # Are we ready to grab, the map jar pose is not empty, and the grab has not already been started?
                    if (self.ready_grab and self.jar_pose_map is not None and not self.grab_started):
                        # Then grab that jam!
                        self.grab_started = True
                        self.saved_jar_pose_map = self.jar_pose_map
                        self.get_logger().info(f'IK time for the jam jar at position: x = {x:.3f}, y = {y:.3f}, z = {z:.3f}')
                        # Aiming the IK at the lid marker itself put the fingers around the lid top (and
                        # with a tilted wrist they hit the jar), so go to a point just in front of it first.
                        px, py, pz = self.pre_grasp_point()
                        self.send_goal_ik(px, py, pz)

                except TransformException as e:
                    self.jar_pose_map = None
                    self.get_logger().warning(f'Jam jar pose could not be transformed. PROBLEM: {e}', throttle_duration_sec = 2.0)

                return
            
        self.jar_pose = None
        self.jar_pose_map = None
        # If before we did detect the jar, we can now say we don't anymore
        if self.jar_found:
            self.get_logger().warning('Jam jar has NOT been located, or no longer found. PROBLEM.', throttle_duration_sec = 2.0) 

        self.jar_found = False 
        
        return

    def on_gripper_marker_array(self, msg):
        for marker in msg.markers:
            if marker.id == self.marker_id:
                pose = PoseStamped()
                pose.header = marker.header
                pose.pose = marker.pose
                # The ArUco detector stamps these with the head camera's frame (camera_color_optical_frame),
                # but they come from the gripper camera, so put the right frame on them before transforming.
                pose.header.frame_id = 'gripper_camera_color_optical_frame'

                self.gripper_jar_pose = pose

                # tf2 Part to put the found jar into a map frame for IK
                try:
                    # Transform FROM the gripper camera frame TO map.
                    map_transform = self.tf_buffer.lookup_transform(
                        "map",
                        pose.header.frame_id,
                        Time(),
                    )
                    #gripper_transform = self.tf_buffer.lookup_transform(
                    #    "map",
                    #    "link_grasp_center",
                    #    Time(),
                    #)
                    gripper_map_pose = do_transform_pose_stamped(pose, map_transform)
                    self.gripper_jar_pose_map = gripper_map_pose
                    self.jar_samples.append(gripper_map_pose.pose.position)

                    x = self.gripper_jar_pose_map.pose.position.x
                    y = self.gripper_jar_pose_map.pose.position.y
                    z = self.gripper_jar_pose_map.pose.position.z

                    #x_error = x - gripper_transform.transform.translation.x
                    #y_error = y - gripper_transform.transform.translation.y
                    #z_error = z - gripper_transform.transform.translation.z

                    self.get_logger().info(
                        f'(GRIPPER) Jam jar located at position: x = {x:.3f}, y = {y:.3f}, z = {z:.3f}',
                        throttle_duration_sec = 2.0
                    )
                    #self.get_logger().info(f'(GRIPPER) Jam Jar error: x = {x_error:.3f}, y = {y_error:.3f}, z = {z_error:.3f}')

                    # The head camera's view of the marker is small and sometimes not detected, so the grab can
                    # start from this position too. Visual servoing then uses the saved position and the gripper's TF.

                except TransformException as e:
                    self.gripper_jar_pose_map = None
                    self.get_logger().warning(f'(GRIPPER) Jam jar pose could not be transformed. PROBLEM: {e}', throttle_duration_sec = 2.0)

                return

        self.gripper_jar_pose_map = None
        self.get_logger().warning('(GRIPPER) Jam jar has NOT been located, or no longer found. PROBLEM.', throttle_duration_sec = 2.0) 
        return

    # TODO: These 3 methods
    def send_goal_ik(self, x, y, z):
        if not self.ik_client.wait_for_server(timeout_sec = 10.0):
            self.get_logger().error('The ExecuteCartesianPoint action server is not available, please try again.')
            self.grab_started = False
            return

        ik_goal = ExecuteCartesianPoint.Goal()

        ik_goal.target = PointStamped()
        ik_goal.target.header.frame_id = 'map'
        ik_goal.target.header.stamp = self.get_clock().now().to_msg()
        ik_goal.target.point.x = float(x)
        ik_goal.target.point.y = float(y)  
        ik_goal.target.point.z = float(z)
        ik_goal.duration_seconds = 6.0

        self.get_logger().info(f'Sending Cartesian goal of: x = {x:.3f}, y = {y:.3f}, z = {z:.3f}')

        ik_future = self.ik_client.send_goal_async(ik_goal)

        ik_future.add_done_callback(self.ik_goal_response)

    def ik_goal_response(self, future):
        if not self.grab_started:
            self.get_logger().error('Error inside the ik_goal_response which caused the grab to be stopped.')
            self.grab_started = False
            return

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Error inside the ik_goal_response which caused the goal to NOT be accepted.')
            self.grab_started = False
            return

        self.get_logger().info('The IK goal was accpeted! Moving closer...')

        response_future = goal_handle.get_result_async()

        response_future.add_done_callback(self.ik_goal_result)

    def ik_goal_result(self, future):
        if not self.grab_started:
            self.get_logger().error('Error inside the ik_goal_response which caused the grab to be stopped.')
            self.grab_started = False
            return  

        ik_result = future.result()
        ik_info = ik_result.result
        if ik_result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'IK was successful: {ik_info.message}')
            self.get_logger().info(f'Joint names: {ik_info.joint_names}, Joint Positions: {ik_info.positions}')

            # Now we start the move_to and move_by process with visual servoing.
            
            self.visual_servo_timer = self.create_timer(self.visual_servo_delay, self.start_visual_servo)

        else:
            self.get_logger().error(f'The Ik goal did NOT succeed: {ik_result.status}')
            self.get_logger().error(f'IK message: {ik_info.message}')
            self.grab_started = False
            self.ready_grab = False
            return

    def start_visual_servo(self):
        if self.visual_servo_timer is not None:
            self.visual_servo_timer.cancel()
            self.destroy_timer(self.visual_servo_timer)
            self.visual_servo_timer = None

        self.ik_complete = True
        self.get_logger().info(f'Mujoco settling delay of: {self.visual_servo_delay} sec, is now up. Start visual servoing.')
        # Each tick sends the next servo correction once the previous one has finished.
        self.servo_step_timer = self.create_timer(0.5, self.visual_servo)

    def gripper_open_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal was rejected. ERROR.')
            return

        self.get_logger().info('Gripper goal was accepted!')

        response_future = goal_handle.get_result_async()
        response_future.add_done_callback(self.gripper_open_result)


    def gripper_open_result(self, future):
        result = future.result()

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Gripper was successful in opening.')
            self.find_jar()
        else:
            self.get_logger().error('Gripper was NOT successful in opening. ERROR.')
            self.ready_grab = False
            return

    def reach_for_jar(self):
        self.ready_grab = True
        jar = self.saved_jar_pose_map.pose.position
        self.get_logger().info(f'IK time for the jam jar at position: x = {jar.x:.3f}, y = {jar.y:.3f}, z = {jar.z:.3f}')
        # Aiming the IK at the lid marker itself put the fingers around the lid top (and
        # with a tilted wrist they hit the jar), so go to a point just in front of it first.
        px, py, pz = self.pre_grasp_point()
        self.send_goal_ik(px, py, pz)


    # Where we want the grasp center: the middle of the jar, z_grab_offset below the lid marker. In base_link.
    def jar_target_base(self):
        target = PointStamped()
        target.header.frame_id = 'map'
        target.point.x = self.saved_jar_pose_map.pose.position.x
        target.point.y = self.saved_jar_pose_map.pose.position.y
        target.point.z = self.saved_jar_pose_map.pose.position.z - self.z_grab_offset
        transform = self.tf_buffer.lookup_transform('base_link', 'map', Time())
        return do_transform_point(target, transform).point

    def frame_in_base(self, frame):
        return self.tf_buffer.lookup_transform('base_link', frame, Time()).transform.translation

    # A point in front of the jar (toward the robot) and a bit above it, in map, for the IK.
    # The arm extends along base_link -y, so "in front" is +y in base_link.
    def pre_grasp_point(self):
        jar = self.jar_target_base()
        pre = PointStamped()
        pre.header.frame_id = 'base_link'
        pre.point.x = jar.x
        pre.point.y = jar.y + self.pre_grasp_back
        pre.point.z = jar.z + self.pre_grasp_up
        transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        p = do_transform_point(pre, transform).point
        return p.x, p.y, p.z

    def send_servo(self, targets):
        self.servo_motion = True
        servo_future = self.move_to(targets)
        if servo_future is None:
            self.servo_motion = False
            self.get_logger().error('Servo correction could not be sent.')
            return
        servo_future.add_done_callback(self.servo_response)

    # Position-based visual servoing: compare the jar position seen by the head camera with
    # where the gripper's grasp center really is (from TF), and move the joints to close the gap.
    # In base_link: x is sideways (fixed with wrist yaw), y is along the arm (wrist_extension, arm
    # extends toward -y) and z is up (joint_lift).
    def visual_servo(self):
        if self.servo_motion or self.visual_servo_done:
            return
        if any(name not in self.positions for name in ('joint_lift', 'wrist_extension', 'joint_wrist_yaw')):
            self.get_logger().warning('Waiting for Joint States', throttle_duration_sec = 2.0)
            return

        try:
            jar = self.jar_target_base()
            grasp = self.frame_in_base('link_grasp_center')
            wrist = self.frame_in_base('link_wrist_yaw')
        except TransformException as e:
            self.get_logger().warning(f'Visual servo could not look up TF. PROBLEM: {e}', throttle_duration_sec = 2.0)
            return

        if not self.visual_servo_started:
            self.visual_servo_started = True
            self.get_logger().info(f'Visual Servo time for the jam jar at (base_link): x = {jar.x:.3f}, y = {jar.y:.3f}, z = {jar.z:.3f}')

        # 1. Pull the arm back, then level the wrist, so nothing swings into the jar.
        if self.servo_stage == 'straighten':
            self.get_logger().info('Pulling the arm back before turning the wrist.')
            self.servo_stage = 'level'
            self.send_servo({'wrist_extension': 0.0})
            return
        if self.servo_stage == 'level':
            self.get_logger().info(f'Setting the wrist pitch to {self.servo_pitch}, roll and yaw to 0.')
            self.servo_stage = 'align'
            self.send_servo({'joint_wrist_pitch': self.servo_pitch, 'joint_wrist_roll': 0.0, 'joint_wrist_yaw': 0.0})
            return

        # 2. Turn the wrist toward the jar, set the lift height, and stop the arm short of the jar.
        if self.servo_stage == 'align':
            self.wrist_reach = math.hypot(grasp.x - wrist.x, grasp.y - wrist.y)
            lift_offset = grasp.z - self.positions['joint_lift']
            yaw = math.asin(max(-0.9, min(0.9, (jar.x - wrist.x) / self.wrist_reach)))
            # The wrist moves along -y one-to-one with wrist_extension.
            self.servo_ext_goal = self.positions['wrist_extension'] + (wrist.y - (jar.y + self.wrist_reach * math.cos(yaw)))
            lift = max(self.min_lift, jar.z - lift_offset)
            self.get_logger().info(f'Aligning: wrist yaw = {yaw:.3f}, lift = {lift:.3f}, extension goal = {self.servo_ext_goal:.3f}')
            self.servo_stage = 'pre'
            # Wrist yaw and height first while the arm is pulled back...
            self.send_servo({'joint_wrist_yaw': yaw, 'joint_lift': lift})
            return

        # ...then extend to just short of the jar...
        if self.servo_stage == 'pre':
            self.servo_stage = 'approach'
            self.send_servo({'wrist_extension': max(0.0, self.servo_ext_goal - 0.12)})
            return

        # 3. Extend straight in, so the open fingers go around the jar.
        if self.servo_stage == 'approach':
            self.get_logger().info('Extending the arm around the jar.')
            self.servo_stage = 'correct'
            self.send_servo({'wrist_extension': self.servo_ext_goal})
            return

        # 4. Correct what is left until we're within tolerance.
        x_error = jar.x - grasp.x
        y_error = jar.y - grasp.y
        z_error = jar.z - grasp.z
        self.get_logger().info(f'Servo error: x = {x_error:.3f}, y = {y_error:.3f}, z = {z_error:.3f}')

        x_centered = abs(x_error) <= self.servo_x_tol
        y_centered = abs(y_error) <= self.servo_y_tol
        z_centered = abs(z_error) <= self.servo_z_tol

        if (x_centered and y_centered and z_centered) or self.servo_tries >= self.servo_max_tries:
            if x_centered and y_centered and z_centered:
                self.get_logger().info('Visual Servoing was completed based on the tolerance values.')
            else:
                self.get_logger().warning('Visual Servoing ran out of tries, grabbing anyway.')
            self.visual_servo_done = True
            if self.servo_step_timer is not None:
                self.servo_step_timer.cancel()
                self.destroy_timer(self.servo_step_timer)
                self.servo_step_timer = None

            # Here's where the final movement up will go.
            self.close_gripper_move_up()
            return

        self.servo_tries += 1
        yaw = self.positions['joint_wrist_yaw']
        self.send_servo({
            'joint_wrist_yaw': yaw + x_error / (self.wrist_reach * max(0.3, math.cos(yaw))),
            'wrist_extension': self.positions['wrist_extension'] - y_error,
            'joint_lift': self.positions['joint_lift'] + z_error,
        })
    
    def move_to(self, targets):
        if not self.client.server_is_ready():
            self.get_logger().warning('Joint action server is not ready')
            return None

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(targets)
        
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in targets.values()]
        point.time_from_start.sec = 2
        goal.trajectory.points = [point]

        return self.client.send_goal_async(goal)

    def move_by(self, deltas):
        if any(name not in self.positions for name in deltas):
            self.get_logger().warning('Waiting for Joint States')
            return None

        return self.move_to({
            name: self.positions[name] + delta
            for name, delta in deltas.items()
        })

    def move_x(self, x):
        if self.servo_motion:
            return

        # In this case the negative and positive error should produce the correct velocity needed.
        # Similar as x and z
        x_delta = self.base_x_gain * x
        x_delta = max(-self.base_max_speed, min(self.base_max_speed, x_delta))

        cmd = Twist()
        cmd.linear.x = x_delta

        self.servo_motion = True
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'Adjusting for X with velo: {x_delta:.3f}')

        self.base_move_timer = self.create_timer(self.base_move_dur, self.stop_x)

    def stop_x(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)

        if self.base_move_timer is not None:
            self.base_move_timer.cancel()
            self.destroy_timer(self.base_move_timer)
            self.base_move_timer = None

        self.servo_motion = False
        self.get_logger().info('The base has finished moving and adjusting X.')

    def servo_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Servo goal was rejected. ERROR.')
            self.servo_motion = False
            return

        self.get_logger().info('Servo goal was accepted!')

        response_future = goal_handle.get_result_async()
        response_future.add_done_callback(self.servo_result)
    
    
    def servo_result(self, future):
        result = future.result()

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Servo was successful in adjusting.')
        else:
            self.get_logger().error(f'Servo was NOT successful in adjusting. ERROR.')
            
        self.servo_motion = False    
        return

    # Final methods closing the gripper and moving the jar up
    def close_gripper_move_up(self):
        future = self.move_to({'joint_gripper_finger_left': self.gripper_close, 'joint_gripper_finger_right': self.gripper_close})
        if future is not None:
            future.add_done_callback(self.close_gripper_move_up_response)

    def close_gripper_move_up_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Close gripper goal was rejected. ERROR.')
            return

        self.get_logger().info('Closing gripper goal was accepted!')

        response_future = goal_handle.get_result_async()
        response_future.add_done_callback(self.close_gripper_move_up_result)

    def close_gripper_move_up_result(self, future):
        result = future.result()

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Gripper was successful in closing. Moving arm up now...')
        else:
            # When the fingers close on the jar they can't reach the closed position, so the
            # goal may not report success. That is expected while holding something: lift anyway.
            self.get_logger().info(f'Gripper stopped closing (status {result.status}), probably holding the jar. Moving arm up now...')
        # Finally the jar is up in the air! This took way too long to get to.....
        self.move_by({'joint_lift': self.lift_height})

        self.servo_motion = False     
        return


def main(args = None):
    rclpy.init(args = args)
    node = GrabJam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()