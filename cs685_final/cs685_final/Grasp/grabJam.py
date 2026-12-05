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
from tf2_geometry_msgs import do_transform_pose_stamped

from cs685_fall26_materials.action import ExecuteCartesianPoint 

from std_srvs.srv import Trigger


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

        self.grab_started = False

        self.ik_complete = False

        # Visual servo variables, adding as needed
        # We moving the servo, for adjusting?
        self.servo_motion = False
        self.servo_x_tol = 0.025
        self.servo_y_tol = 0.025
        self.servo_z_tol = 0.025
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
        self.z_grab_offset = 0.02
        # self.pc_sub = self.create_subscription(PointCloud2, '/gripper_camera/depth/color/points', self.on_find_lid_counter, qos_profile_sensor_data)
        self.visual_servo_timer = None
        self.visual_servo_delay = 1.0

    def grab_startup(self, request, response):

        if self.ready_grab or self.grab_started:
            response.success = False
            response.message = 'Grab sequence has started already.'
            return response

        self.get_logger().info('Starting grab sequence. Time for jam.') 

        # Open the gripper preemptively, this can be moved to another method and gets called first, then the ik methods get called.
        self.get_logger().info('Opening grippers to grab item...')

        future = self.move_to({'joint_gripper_finger_left': 0.17, 'joint_gripper_finger_right': 0.17})
        if future is None:
            response.success = False 
            response.message = 'Initial gripper opening goal could not be sent.'
            return response
        
        future.add_done_callback(self.gripper_open_response)

        response.success = True
        response.message = 'Grab sequence has started.'

        return response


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
            if marker.id == 100:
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
                        self.send_goal_ik(x, y, z)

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
            if marker.id == 100:
                pose = PoseStamped()
                pose.header = marker.header
                pose.pose = marker.pose

                self.gripper_jar_pose = pose

                # tf2 Part to put the found jar into a map frame for IK
                try:
                    # Transform FROM the marker's camera frame TO map.
                    map_transform = self.tf_buffer.lookup_transform(
                        "link_grasp_center",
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

                    # Is the IK portion of the code done?
                    if (self.ik_complete and not self.visual_servo_done):
                        # Visual Servoing time!
                        if not self.visual_servo_started:
                            self.get_logger().info(f'Visual Servo time for the jam jar at position: x = {x:.3f}, y = {y:.3f}, z = {z:.3f}')
                            self.saved_gripper_jar_pose_map = self.gripper_jar_pose_map
                            self.visual_servo_started = True
                        if not self.servo_motion:
                            self.visual_servo(x, y, z)
                        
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
            self.ready_grab = True
        else:
            self.get_logger().error('Gripper was NOT successful in opening. ERROR.')
            self.ready_grab = False
            return


    def visual_servo(self, x, y, z):
        if self.servo_motion or self.visual_servo_done:
            return
        if self.z_grab_offset is None:
            self.get_logger().error('Waiting on the z_grab_offset to find the middle of the jam jar.')
            return

        # The saved gripper jar pose we use for the visual servoing part
        saved_x = self.gripper_jar_pose_map.pose.position.x
        saved_y = self.gripper_jar_pose_map.pose.position.y
        saved_z = self.gripper_jar_pose_map.pose.position.z

        # We want to move it to half of the jar to pick it up and this does that.
        z_target = saved_z - self.z_grab_offset
        z_error = z - z_target
        x_error = x - saved_x
        y_error = y - saved_y

        # Are we centered?
        x_centered = abs(x_error) <= self.servo_x_tol
        y_centered = abs(y_error) <= self.servo_y_tol
        z_centered = abs(z_error) <= self.servo_z_tol

        if x_centered and y_centered and z_centered:
            self.get_logger().info('Visual Servoing was completed based on the tolerance values.')
            self.visual_servo_done = True

            # Here's where the final movement up will go.
            self.close_gripper_move_up()

            return

        if not x_centered:
            self.get_logger().info(f'Centering X (needs to go left or right). X error: {x_error:.3f}')
            self.move_x(x_error)
            return

        # For the move_by function
        deltas = {}

        if not y_centered:
            y_delta = self.servo_gain * y_error
            # Basically find the max value of how we need to move. 
            # In this case we need to either move x_delta or the max in either direction as we can't go more than that.
            # So two ceilings, or move x_delta
            y_delta = max(-self.servo_max_step, min(self.servo_max_step, y_delta))
            # The arm
            deltas['wrist_extension'] = y_delta

        if not z_centered:
            z_delta = self.servo_gain * z_error
            # Same explanation as in the x_centered part.
            z_delta = max(-self.servo_max_step, min(self.servo_max_step, z_delta))
            # The up-down joint on the robot, moves the arm up and down.
            deltas['joint_lift'] = z_delta

        if deltas:
            self.servo_motion = True
            servo_future = self.move_by(deltas)

            if servo_future is None:
                self.servo_motion = False
                self.get_logger().error('Y and/or Z correction could not be sent.')
                return
        
            servo_future.add_done_callback(self.servo_response)
    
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
        future = self.move_to({'joint_gripper_finger_left': -0.01, 'joint_gripper_finger_right': -0.01})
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
            # Just incase the offset was like extremely small or it just was zero its nice to have a default
            if self.z_grab_offset is None:
                raise_arm = 0.045 * 2.0
            else:
                raise_arm = self.z_grab_offset * 2.0
            # Finally the jar is up in the air! This took way too long to get to.....
            self.move_by({'joint_lift': raise_arm})
        else:
            self.get_logger().error(f'Gripper was not successful in closing. ERROR.')
            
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