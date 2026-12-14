#!/usr/bin/env python3
"""Open a kitchen drawer, put the held jam jar in it, and close it.

Order: /open_drawer -> /go_home + grabJam.py's /start_grab -> /place_in_drawer -> /close_drawer

Services (std_srvs/Trigger). Each one only starts the work and answers at once;
progress goes to the log, ending with one line the runner watches for:
    "DRAWER_TASK: <step> done"   or   "DRAWER_TASK: <step> FAILED: <why>"

    /open_drawer      hand must be empty. Backs away from the counter, grabs the
                      drawer handle, pulls it open, lets go, and drives back to
                      where it started (so grabJam.py can then grab the jar).
    /place_in_drawer  call after grabJam.py has lifted the jar. Pulls the arm in,
                      drives to the open drawer, lowers the jar in and lets go.
    /close_drawer     pushes the drawer shut with the closed gripper.
    /go_home          drives back to where the robot was when this node made its
                      first move: the spot grabJam.py grabs the jar from.
    /search_objects   looks for the water bottle and the milk carton with
                      Perception/object_detector.py (which gives each one a virtual
                      ArUco marker: 101 bottle, 102 milk). Sweeps the head almost all
                      the way round; if the bottle is not seen, drives to the next
                      look-point (SEARCH_ROUTES) and looks again. Object
                      positions are never given: they come from the camera.
                      After looking outside the kitchen it drives back the way it
                      came, so the next steps start from the kitchen.

The drawer is stack_2_main_group_3 in large_house.xml: the top drawer 0.55 m to
the left of the jam jar on the same counter. Its numbers below come from that file
(the simulator's map frame is the same as the XML's world frame).

Why the robot backs away: from the start pose the arm needs 0.28 m of extension to
reach the jar, but the handle is 0.33 m nearer than the jar, so the gripper is past
the handle even fully retracted. Standing 0.4 m further back gives room to pull.

Base moves: the driver's streaming "move by" command (position mode), repeated until
TF says the base is there. Waits are judged in simulator time, because the simulator
runs far slower than real time.
"""

import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, PoseStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray, String
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point, do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import MarkerArray

JAR_MARKER_ID = 100

# ---- Object search (uses Perception/object_detector.py, which finds the objects and gives each one a
# virtual ArUco marker). Nothing here says where the objects are: the robot looks around, and if the
# water bottle is not seen it drives to the next look-point and looks again.
SEARCH_TARGETS = {'water bottle': 101, 'milk carton': 102}   # label -> virtual ArUco marker id
SEARCH_REQUIRED = ('water bottle',)
SEARCH_PANS = (1.5, 0.9, 0.3, -0.3, -0.9, -1.5, -2.1, -2.7, -3.3, -3.9)   # head pan range is -4.04 .. 1.73
SEARCH_TILTS = (-0.35, -0.7)     # far, then near (into the sink)
SEARCH_DWELL = 2.5               # seconds per view (the detector needs 4 sightings)
# Search routes, in order: each is a list of points (map x, y) to drive through; the robot looks around at
# the last one. These are viewpoints, not object positions (like coverage_waypoints in Search/search.py),
# and the search stops as soon as the water bottle is seen.
#   1. Beside the sink: the sink is only visible from close by (from the start spot it is below the rim).
#   2. Into the room south of the kitchen, through the middle of its doorway (x 2.28 .. 3.80 at y = -6.08).
#      Only the new/uncertain/unknown house (new_large_house.xml) has a room there, a bedroom; in the known
#      house the bottle is found at route 1, so this one is never driven. From large_house_kitchen.xml and
#      new_large_house.xml: the kitchen island spans x 0.70 .. 3.25, y -4.40 .. -3.75 (so go down its east
#      side at x = 3.55), the stools reach x 2.82 and y -4.67, and the bed spans x 2.21 .. 3.87, y -10.11 ..
#      -7.95. The look-point is within the detector's 2.0 m range of anything on the bedside table.
SEARCH_ROUTES = (
    ((1.0, -1.98),),
    ((3.55, -3.0), (3.55, -5.0), (3.04, -5.0), (3.04, -7.0), (4.4, -8.0)),
)

# ---- Sink (sink_left_group in large_house.xml; a fixture, like the drawer). Its basin spans x 0.085..0.525,
# y -2.163..-1.797, floor at z 0.734, rim 0.92; the room is on the +x side. The water bottle stands in the
# middle (0.30, -1.98), so the carton goes beside it, toward the y = -1.80 wall.
SINK_BOX = (0.085, 0.525, -2.163, -1.797, 0.70, 0.95)      # x_min, x_max, y_min, y_max, z_min, z_max
SINK_PLACE = (0.32, -1.87)       # where the carton's centre goes (map x, y)
SINK_FLOOR_Z = 0.734
SINK_RIM_Z = 0.92
SINK_STAND = (0.95, -1.87, -math.pi / 2)   # base pose: facing -y, so the arm (right side) points at the sink
CARRY_LIFT = 1.05                # lift while carrying: the carton clears the counter and the sink rim
GRIPPER_HOLD_CARTON = -0.20      # grip streamed while driving with the carton (its corners stop the fingers near
                                 # -0.07); a hard squeeze (-0.35) on the pinched corners flicked it out
CARRY_STEP = 0.05               # arm moves with the carton go in steps this long (m); 0.10 lost it once
CARTON_HELD = -0.15             # fingers stay above this while holding the carton (seen -0.10 .. +0.06); empty
                                 # fingers go to the carry command (-0.20), which GRIPPER_EMPTY does not catch
CARTON_HALF_HEIGHT = 0.09        # the carton (17 cm tall) is held about at its middle

# ---- Drawer stack_2_main_group_3, map frame, from large_house.xml ----
DRAWER_X = 2.45                 # drawer and handle centre, along the counter
HANDLE_Y_CLOSED = -0.635        # handle bar centre when the drawer is shut (bar is 2 cm thick)
HANDLE_Z = 0.785
INNER_FRONT_Y_CLOSED = -0.57    # front edge of the drawer's inside when shut; it slides toward -y
DOOR_TOP_Z = 0.86               # top of the drawer front
FLOOR_Z = 0.741                 # top of the drawer's floor
COUNTER_EDGE_Y = -0.65          # front edge of the counter top, which overhangs the drawer
DRAWER_BOX = (2.22, 2.68, -0.90, -0.30, 0.70, 0.88)   # x_min, x_max, y_min, y_max, z_min, z_max (open drawer)

# ---- How the robot works the drawer ----
BASE_Y = -1.42                  # where the base stands (start pose is y = -1.0)
PULL = 0.30                     # how far to pull the drawer open (it slides up to 0.6 m)
TRAVEL_LIFT = 1.0               # lift height while driving: the arm passes over counter and drawer
TRAVEL_LIFT_JAR = 1.05
LOOK_LIFT = TRAVEL_LIFT         # arm in, wrist straight, as in the search: lower, the arm hits the cabinet fronts
# grabJam.py found the wrist housing hits an edge when the grasp centre is less than
# ~4 cm above it (lift 0.857 over the 0.92 m counter). Keep 6 cm over the drawer front.
EDGE_CLEARANCE = 0.06
JAR_RADIUS = 0.045              # jar radius plus a little room
GRIPPER_OPEN = 0.5              # simulator scale: about -0.376 closed .. 0.56 open
GRIPPER_HANDLE_OPEN = 0.3       # smaller, so the vertical fingers stay clear of the counter top
GRIPPER_SQUEEZE = -0.35         # on the handle bar (it is fixed, so squeezing hard is fine)
# Measured in the simulator: empty fingers told to close to GRIPPER_SQUEEZE stop at about -0.24 (the tips meet).
GRIPPER_EMPTY_CLOSED = -0.24
GRIPPER_EMPTY = -0.21           # fingers closed further than this means nothing between them
# A full grip on the 2 cm bar stops the fingers at about -0.16. One run stopped at -0.20 (only the fingertips
# caught the front edge of the bar) and the handle slipped out while pulling, so ask for a firm grip.
GRIPPER_FIRM = -0.185
HANDLE_GRASP_DEPTHS = (0.012, 0.022, 0.030)   # grasp centre this far past the bar centre, tried in turn
DOOR_FACE_Y_CLOSED = -0.5975    # front face of the drawer when shut (the handle sticks out 5 cm from it)
# Closing pushes on the flat drawer front above the handle: pushing on the handle let the fingertips hook
# behind the bar, and pulling the arm back then dragged the drawer open again (seen on the head camera).
CLOSE_PUSH_Z = HANDLE_Z + 0.04  # 2 cm above the handle bar, 2.5 cm below the top of the drawer front
CLOSE_OVERPUSH = 0.02           # push the grasp centre this far past the shut front (fingertips land short)
GRIPPER_HOLD_JAR = -0.15        # same as grabJam.py's gripper_close; kept while driving with the jar
GRIPPER_STREAM_SCALE = 266.0    # the streaming command multiplies the gripper value by this (finger_to_robotis)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class TaskFailed(Exception):
    pass


class DrawerTask(Node):
    def __init__(self):
        super().__init__('drawer_task')
        group = ReentrantCallbackGroup()
        self.positions = {}
        self.create_subscription(JointState, '/stretch/joint_states', self.on_joints, 10, callback_group=group)
        self.traj = ActionClient(self, FollowJointTrajectory, '/stretch_controller/follow_joint_trajectory',
                                 callback_group=group)
        self.joint_pose_pub = self.create_publisher(Float64MultiArray, '/joint_pose_cmd', 1)
        self.streaming_on = self.create_client(Trigger, '/activate_streaming_position', callback_group=group)
        self.streaming_off = self.create_client(Trigger, '/deactivate_streaming_position', callback_group=group)
        self.sim_time = None
        self.create_subscription(Clock, '/clock', self.on_clock, 10, callback_group=group)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # When the jar is held, the gripper camera sees its lid marker between the fingers.
        self.jar_in_gripper_at = 0.0
        self.jar_seen_head = None       # (time, map position) of the last head-camera sighting
        self.jar_seen_gripper = None    # (time, map position) of the last gripper-camera sighting
        self.create_subscription(MarkerArray, '/gripper_aruco/marker_array', self.on_gripper_markers, 10,
                                 callback_group=group)
        self.create_subscription(MarkerArray, '/aruco/marker_array', self.on_head_markers, 10,
                                 callback_group=group)

        self.objects = {}       # label -> entry of /objects/json (object_detector.py)
        self.search_results = {}  # label -> entry confirmed while standing at a look-point
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/objects/json', self.on_objects, latched, callback_group=group)
        self.objects_reset = self.create_client(Trigger, '/objects/reset', callback_group=group)
        # The same detector on the gripper camera: it sees down into the sink, where the head camera cannot.
        self.objects_gripper = {}
        self.create_subscription(String, '/objects_gripper/json', self.on_objects_gripper, latched, callback_group=group)
        self.objects_gripper_reset = self.create_client(Trigger, '/objects_gripper/reset', callback_group=group)

        self.busy = False
        self.home = None        # base pose (x, y, yaw) at this node's first step: where the jar is grabbed
        self.opening = None     # how far the drawer was actually pulled open (m)
        for name, step in (('/open_drawer', self.open_drawer), ('/place_in_drawer', self.place_in_drawer),
                           ('/close_drawer', self.close_drawer), ('/go_home', self.go_home),
                           ('/search_objects', self.search_objects), ('/place_in_sink', self.place_in_sink),
                           ('/line_up_milk', self.line_up_milk)):
            self.create_service(Trigger, name, self.starter(name.strip('/'), step), callback_group=group)
        self.get_logger().info('Drawer task ready: /open_drawer, /place_in_drawer, /close_drawer, /go_home, '
                               '/search_objects, /place_in_sink, /line_up_milk')

    # ------------------------------------------------------------------ services
    def starter(self, step_name, step):
        def callback(_request, response):
            if self.busy:
                response.success = False
                response.message = 'The drawer task is already busy.'
                return response
            self.busy = True
            threading.Thread(target=self.run_step, args=(step_name, step), daemon=True).start()
            response.success = True
            response.message = f'Started {step_name}.'
            return response
        return callback

    def run_step(self, step_name, step):
        try:
            self.wait_ready()
            if self.home is None:
                # Remembered once: if a step fails half-way, the next one still knows where the jar spot is.
                self.home = self.base_pose()
                self.say(f'Remembering x = {self.home[0]:.2f}, y = {self.home[1]:.2f} as the spot to grab the jar from.')
            step()
            self.get_logger().info(f'DRAWER_TASK: {step_name} done')
        except (TaskFailed, TransformException) as e:
            self.get_logger().error(f'DRAWER_TASK: {step_name} FAILED: {e}')
        except Exception as e:  # keep the node alive, and always end with a result line
            self.get_logger().error(f'DRAWER_TASK: {step_name} FAILED: unexpected error: {e!r}')
        finally:
            self.busy = False

    # ------------------------------------------------------------------ steps
    def go_home(self):
        bx, by, byaw = self.base_pose()
        hx, hy, hyaw = self.home
        if math.hypot(hx - bx, hy - by) < 0.03 and abs(wrap(hyaw - byaw)) < 0.03:
            self.say('Already at the spot to grab the jar from.')
            return
        self.say('Raising the arm and driving back to the spot to grab the jar from.')
        self.stow(TRAVEL_LIFT)
        self.go_to(*self.home)

    def open_drawer(self):
        if self.opening:
            self.say(f'The drawer is already open by about {self.opening:.2f} m.')
            return
        self.say('Raising the arm and straightening the wrist for driving.')
        self.stow(TRAVEL_LIFT)

        self.say(f'Backing away from the counter to stand in front of the drawer (x = {DRAWER_X}, y = {BASE_Y}).')
        self.go_to(DRAWER_X, BASE_Y, self.home[2])
        self.line_up_with(DRAWER_X)

        self.say('Turning the fingers vertical, to close above and below the handle bar.')
        self.move({'joint_wrist_roll': math.pi / 2, 'joint_wrist_pitch': 0.0, 'joint_wrist_yaw': 0.0,
                   'joint_gripper_finger_left': GRIPPER_HANDLE_OPEN, 'joint_gripper_finger_right': GRIPPER_HANDLE_OPEN})
        handle = (DRAWER_X, HANDLE_Y_CLOSED, HANDLE_Z)
        self.move({'joint_lift': self.lift_for(handle)})
        self.say('Reaching for the handle.')
        self.move({'wrist_extension': self.extension_for((DRAWER_X, HANDLE_Y_CLOSED - 0.08, HANDLE_Z))})
        # Aiming the grasp centre at the bar's centre closed the fingertips in front of the bar (seen on the
        # head camera: the handle never moved). Aim behind it, and go deeper if the fingers still meet.
        for i, depth in enumerate(HANDLE_GRASP_DEPTHS):
            reach = self.extension_for((DRAWER_X, HANDLE_Y_CLOSED + depth, HANDLE_Z))
            self.move({'wrist_extension': reach}, seconds=3.0, require_success=False)
            time.sleep(0.5)
            self.say(f'Closing the gripper on the handle ({depth * 100:.1f} cm past the bar centre; '
                     f'arm at {self.positions["wrist_extension"]:.3f}, asked {reach:.3f}).')
            self.move({'joint_gripper_finger_left': GRIPPER_SQUEEZE, 'joint_gripper_finger_right': GRIPPER_SQUEEZE},
                      require_success=False)
            time.sleep(1.0)
            finger = self.finger()
            self.say(f'Fingers stopped at {finger:.3f} (firm grip about -0.16, empty fingers meet at about '
                     f'{GRIPPER_EMPTY_CLOSED}).')
            if finger >= GRIPPER_FIRM:
                break
            last_try = i == len(HANDLE_GRASP_DEPTHS) - 1
            if last_try and not self.gripper_is_empty():
                self.get_logger().warning('Only a weak grip on the handle; pulling slowly anyway.')
                break
            self.say('The fingers closed on nothing or only on the edge of the bar: opening and reaching deeper.'
                     if not last_try else 'The fingers closed on nothing.')
            self.move({'joint_gripper_finger_left': GRIPPER_HANDLE_OPEN,
                       'joint_gripper_finger_right': GRIPPER_HANDLE_OPEN})
        else:
            self.release_and_back_off()
            raise TaskFailed(f'missed the handle {len(HANDLE_GRASP_DEPTHS)} times (fingers closed to {self.finger():.3f}).')

        start_y = self.grasp_map_y()
        target = max(0.0, self.positions['wrist_extension'] - PULL)
        self.say(f'Pulling the drawer open by retracting the arm to {target:.3f}.')
        self.move({'wrist_extension': target}, seconds=5.0, require_success=False)
        time.sleep(0.5)
        self.opening = start_y - self.grasp_map_y()
        self.say(f'After pulling, fingers at {self.finger():.3f}, gripper moved {self.opening:.3f} m.')
        if self.gripper_is_empty():
            self.release_and_back_off()
            raise TaskFailed(f'the handle slipped out of the gripper (drawer moved about {self.opening:.2f} m).')
        self.say(f'Drawer is open by about {self.opening:.2f} m.')

        self.release_and_back_off()
        self.say('Driving back to the start pose to grab the jar.')
        self.go_to(*self.home)

    def place_in_drawer(self):
        opening = self.opening
        if not opening:
            raise TaskFailed('the drawer is not open. Open the drawer first.')
        if not self.jar_in_gripper(seconds=2.0):
            # The marker between the fingers is not always detected; placing an empty hand does no harm.
            self.get_logger().warning('The gripper camera does not see the jar between the fingers right now; '
                                      'placing anyway.')
        # Where the jar can go: past the counter's overhang, and inside the drawer's front.
        near = INNER_FRONT_Y_CLOSED - opening + JAR_RADIUS
        far = COUNTER_EDGE_Y - JAR_RADIUS
        if near >= far:
            raise TaskFailed(f'the drawer is only open {opening:.2f} m: not enough room under the counter edge.')
        place = (DRAWER_X, (near + far) / 2.0, max(DOOR_TOP_Z + EDGE_CLEARANCE, FLOOR_Z + 0.06))

        self.say('Pulling the jar in toward the robot, keeping it above the counter.')
        self.move({'wrist_extension': 0.0}, seconds=4.0)
        self.move({'joint_lift': TRAVEL_LIFT_JAR}, seconds=3.0)

        self.say('Driving to the open drawer with the jar.')
        self.go_to(DRAWER_X, BASE_Y, self.home[2], gripper=GRIPPER_HOLD_JAR)
        self.line_up_with(DRAWER_X, gripper=GRIPPER_HOLD_JAR)

        self.say(f'Moving the jar over the drawer (y = {place[1]:.3f}).')
        self.move({'wrist_extension': self.extension_for(place)}, seconds=4.0)
        self.say(f'Lowering the jar to just above the drawer front (grasp height {place[2]:.3f}).')
        self.move({'joint_lift': self.lift_for(place)}, seconds=4.0)

        self.say('Letting go of the jar.')
        self.move({'joint_gripper_finger_left': GRIPPER_OPEN, 'joint_gripper_finger_right': GRIPPER_OPEN})
        time.sleep(1.5)
        self.move({'joint_lift': min(1.08, self.positions['joint_lift'] + 0.10)})
        self.move({'wrist_extension': 0.0}, seconds=3.0)

        # Where is the jar now? The gripper camera usually still sees it, in the drawer below; that alone
        # does not mean it is in the hand, so compare its position with the drawer and the grasp centre.
        where = self.jar_location(seconds=6.0)
        if where is None:
            where = self.look_for_jar_in_drawer()
        if where == 'hand':
            raise TaskFailed('the jar is still in the gripper after opening it.')
        if where:
            self.say(f'The jam jar is in the drawer at x = {where[0]:.3f}, y = {where[1]:.3f}, z = {where[2]:.3f}.')
        else:
            self.get_logger().warning('The jar left the gripper, but no camera could confirm it is in the drawer.')

    def search_objects(self):
        """Look around for the water bottle and the milk carton; drive to the next look-point if the
        water bottle has not been found yet. The detector gives each found object a virtual ArUco marker."""
        if not self.objects_reset.wait_for_service(timeout_sec=5.0):
            raise TaskFailed('object_detector.py is not running (no /objects/reset service).')
        self.search_results = {}
        head = (self.positions['joint_head_pan'], self.positions['joint_head_tilt'])
        self.say('Raising the arm out of the way and looking around.')
        self.stow(TRAVEL_LIFT)
        way_back = []     # points to drive back through, to return to the kitchen after leaving it
        try:
            self.look_around()
            for route in SEARCH_ROUTES:
                if all(self.found(t) for t in SEARCH_REQUIRED):
                    break
                x, y = route[-1]
                self.say(f'The water bottle is not in sight: driving to the next place to look from '
                         f'(x = {x:.2f}, y = {y:.2f}).')
                self.drive_route(route)
                way_back = list(reversed(route[:-1])) if len(route) > 1 else []
                self.look_around()
        finally:
            self.move({'joint_head_pan': head[0], 'joint_head_tilt': head[1]})
        if way_back:
            self.say('Driving back to the kitchen the way it came.')
            self.drive_route(way_back)
        for label, marker in SEARCH_TARGETS.items():
            o = self.found(label)
            if o:
                x, y, z = o['position']
                self.say(f'FOUND the {label} at x = {x:.2f}, y = {y:.2f}, z = {z:.2f} '
                         f'(virtual ArUco marker {marker}).')
            else:
                self.say(f'Did not find the {label}.')
        if self.jar_seen_head:
            x, y, z = self.jar_seen_head[1]
            self.say(f'Also saw the jam jar at x = {x:.2f}, y = {y:.2f}, z = {z:.2f} (ArUco marker {JAR_MARKER_ID}).')
        missing = [t for t in SEARCH_REQUIRED if not self.found(t)]
        if missing:
            raise TaskFailed(f'did not find the {", ".join(missing)} after looking from every place.')

    def line_up_milk(self):
        """Before grabJam.py grabs the milk carton: go to the grab spot and slide the base so the arm is
        straight in front of the carton (grabJam's own base move times out in this slow simulator, and an
        arm reaching in at an angle knocked the carton over). The carton's position comes from the
        head-camera detector."""
        self.go_home()
        # Arm in and wrist straight (as in the search): a turned or tilted wrist left by a failed grab hides the carton.
        self.stow(LOOK_LIFT)
        where = None
        for pan in (-1.2, -0.9, -1.5, -1.8):         # toward the counter (the arm's side), like the search
            where = self.look_for_object('milk carton', pan=pan, tilt=-0.35, seconds=6.0)
            if where is not None:
                break
        if where is None:
            raise TaskFailed('the head camera does not see the milk carton from here (run the search, 6).')
        self.say(f'Milk carton at x = {where[0]:.2f}, y = {where[1]:.2f}, z = {where[2]:.2f}.')
        self.line_up_point(where[:2])

    def place_in_sink(self):
        """Carry the object in the gripper (the milk carton) to the sink and let go of it in the basin."""
        if self.finger() < CARTON_HELD:
            raise TaskFailed('the gripper is empty: pick up the milk carton first.')
        self.say('Pulling the carton in and raising it above the counter.')
        # No extra squeeze here: a new close command on the corner-pinched carton flicked it out of the fingers.
        self.say(f'Fingers at {self.finger():.3f} after the grab.')
        self.move({'joint_lift': max(self.positions['joint_lift'], CARRY_LIFT)}, seconds=3.0)
        self.say(f'Fingers at {self.finger():.3f} after lifting.')
        # Pull in a little at a time: one move snaps the arm in so fast that it flung the carton out.
        self.move_in_steps('wrist_extension', 0.0, CARRY_STEP)
        if self.finger() < CARTON_HELD:
            raise TaskFailed(f'the carton slipped out of the gripper while pulling it in (fingers at {self.finger():.3f}).')

        self.say('Driving to the sink with the carton.')
        self.go_to(*SINK_STAND, gripper=GRIPPER_HOLD_CARTON)
        self.line_up_point(SINK_PLACE, gripper=GRIPPER_HOLD_CARTON)

        if self.finger() < CARTON_HELD:
            raise TaskFailed(f'the carton was dropped while driving to the sink (fingers at {self.finger():.3f}).')
        carry_z = self.frame_in_map('link_grasp_center').z
        if carry_z - CARTON_HALF_HEIGHT < SINK_RIM_Z + 0.03:
            raise TaskFailed(f'the carton is too low to pass over the sink rim (grasp at z = {carry_z:.2f}).')
        px, py = SINK_PLACE
        self.say(f'Reaching over the sink (x = {px:.2f}, y = {py:.2f}).')
        self.move_in_steps('wrist_extension', self.extension_for((px, py, carry_z)), CARRY_STEP)
        release_z = SINK_FLOOR_Z + CARTON_HALF_HEIGHT + 0.05
        self.say(f'Lowering the carton into the basin (grasp height {release_z:.2f}).')
        self.move_in_steps('joint_lift', self.lift_for((px, py, release_z)), CARRY_STEP)

        if self.finger() < CARTON_HELD:
            raise TaskFailed(f'the carton was dropped on the way to the sink (fingers at {self.finger():.3f}).')
        self.say(f'Letting go of the carton (fingers at {self.finger():.3f}).')
        self.move({'joint_gripper_finger_left': GRIPPER_OPEN, 'joint_gripper_finger_right': GRIPPER_OPEN})
        time.sleep(1.5)

        # Check where it is while the hand is still down in the basin: from here the gripper camera sees the
        # carton (raised, it looks over it; the head camera cannot see past the rim from where the robot stands).
        where = self.gripper_sees('milk carton', seconds=20.0)
        self.move({'joint_lift': CARRY_LIFT}, seconds=3.0)
        self.move({'wrist_extension': 0.0}, seconds=4.0)
        if where is None:
            where = self.look_for_object('milk carton', pan=-math.pi / 2, tilt=-0.7)
        if where is None:
            self.get_logger().warning('The carton left the gripper, but the head camera could not confirm where it is.')
            return
        x, y, z = where
        x0, x1, y0, y1, z0, z1 = SINK_BOX
        if x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1:
            self.say(f'The milk carton is in the sink at x = {x:.2f}, y = {y:.2f}, z = {z:.2f}.')
        else:
            raise TaskFailed(f'the carton ended up outside the sink, at x = {x:.2f}, y = {y:.2f}, z = {z:.2f}.')

    def drive_route(self, points):
        """Drive through each point in turn, in straight lines. Between points the base only turns toward
        the next one; at the last point it faces the way it faced at home (as at every look-point)."""
        for i, (x, y) in enumerate(points):
            if i + 1 < len(points):
                nx, ny = points[i + 1]
                self.go_to(x, y, math.atan2(ny - y, nx - x))
            else:
                self.go_to(x, y, self.home[2])

    def look_for_object(self, label, pan, tilt, seconds=10.0):
        """Point the head, clear the detector's list, and wait for the object to be confirmed again."""
        head = (self.positions['joint_head_pan'], self.positions['joint_head_tilt'])
        self.move({'joint_head_pan': pan, 'joint_head_tilt': tilt})
        try:
            if self.objects_reset.wait_for_service(timeout_sec=3.0):
                self.call(self.objects_reset)
            self.objects = {}
            end = time.time() + seconds
            while time.time() < end:
                o = self.objects.get(label)
                if o and o.get('confirmed'):
                    return o['position']
                time.sleep(0.2)
            return None
        finally:
            self.move({'joint_head_pan': head[0], 'joint_head_tilt': head[1]})

    def move_in_steps(self, joint, goal, step):
        """Move one joint to goal in steps of at most step (gentle on something held loosely)."""
        n = max(1, math.ceil(abs(goal - self.positions[joint]) / step))
        start = self.positions[joint]
        for i in range(1, n + 1):
            self.move({joint: start + (goal - start) * i / n}, seconds=1.0)
            time.sleep(0.3)

    def line_up_point(self, point, gripper=None):
        """Drive along the base's axis until the grasp centre is straight in front of the map point
        (works for any heading; line_up_with assumes the arm points along map +y)."""
        try:
            offset = 0.0
            yaw0 = self.base_pose()[2]
            for _ in range(4):
                if abs(wrap(self.base_pose()[2] - yaw0)) > math.radians(5):
                    raise TaskFailed('the base turned while sliding sideways (the arm may have hit something).')
                target = self.map_to_base((point[0], point[1], 0.0))
                offset = target.x - self.frame_in_base('link_grasp_center').x
                if abs(offset) < 0.01:
                    break
                self.stream_base(translate=offset, gripper=gripper)
            self.say(f'Arm lined up with ({point[0]:.2f}, {point[1]:.2f}) (off by {offset:.3f} m).')
        finally:
            self.call(self.streaming_off)

    def frame_in_map(self, frame):
        return self.tf_buffer.lookup_transform('map', frame, Time()).transform.translation

    def look_around(self):
        """Sweep the head over almost a full circle, at two tilts; stop as soon as every target is found.
        Only sightings made here, standing still, count: the detector's list is cleared first (while
        driving, the head kept looking and once took a stool in the next room for the bottle)."""
        self.call(self.objects_reset)
        self.objects = {}
        pans = list(SEARCH_PANS)
        try:
            for tilt in SEARCH_TILTS:
                for pan in pans:
                    if all(self.found(t) for t in SEARCH_TARGETS):
                        return
                    self.move({'joint_head_pan': pan, 'joint_head_tilt': tilt}, seconds=1.5)
                    time.sleep(SEARCH_DWELL)
                    self.keep_found()
                pans.reverse()       # sweep back the other way at the next tilt
        finally:
            self.keep_found()
            found = [t for t in SEARCH_TARGETS if self.found(t)]
            self.say(f'Looked around here; found so far: {", ".join(found) if found else "nothing"}.')

    def keep_found(self):
        """Remember objects the detector has confirmed at this look-point."""
        for label in SEARCH_TARGETS:
            o = self.objects.get(label)
            if o and o.get('confirmed') and label not in self.search_results:
                self.search_results[label] = o

    def found(self, label):
        return self.search_results.get(label)

    def on_objects(self, msg):
        try:
            self.objects = {o['label']: o for o in json.loads(msg.data)}
        except (ValueError, KeyError, TypeError):
            pass

    def on_objects_gripper(self, msg):
        try:
            self.objects_gripper = {o['label']: o for o in json.loads(msg.data)}
        except (ValueError, KeyError, TypeError):
            pass

    def gripper_sees(self, label, seconds=10.0):
        """Clear the gripper-camera detector's list and wait for the object to be confirmed again."""
        if not self.objects_gripper_reset.wait_for_service(timeout_sec=3.0):
            return None
        self.call(self.objects_gripper_reset)
        self.objects_gripper = {}
        end = time.time() + seconds
        while time.time() < end:
            o = self.objects_gripper.get(label)
            if o and o.get('confirmed'):
                return o['position']
            time.sleep(0.2)
        return None

    def close_drawer(self):
        if self.opening is not None and self.opening <= 0.0:
            self.say('The drawer is already closed.')
            return
        opening = self.opening if self.opening is not None else PULL
        handle_y = HANDLE_Y_CLOSED - opening
        self.stow(TRAVEL_LIFT)
        bx, by, byaw = self.base_pose()
        if math.hypot(DRAWER_X - bx, BASE_Y - by) > 0.05:
            self.go_to(DRAWER_X, BASE_Y, self.home[2])
        self.line_up_with(DRAWER_X)
        self.say('Closing the gripper to push with the fingertips.')
        self.move({'joint_gripper_finger_left': GRIPPER_SQUEEZE, 'joint_gripper_finger_right': GRIPPER_SQUEEZE},
                  require_success=False)
        face_y = DOOR_FACE_Y_CLOSED - opening
        self.move({'joint_lift': self.lift_for((DRAWER_X, face_y, CLOSE_PUSH_Z))})
        self.move({'wrist_extension': self.extension_for((DRAWER_X, handle_y - 0.06, CLOSE_PUSH_Z))})
        self.say('Pushing the drawer shut on its front, above the handle.')
        # The fingertips end up 1-2 cm short of the computed grasp centre (the handle grip showed the same),
        # so push past the shut position: the drawer stops at its end and the arm just presses against it.
        # Then back off a little and push again, slowly, in case it bounced back.
        past_shut = self.extension_for((DRAWER_X, DOOR_FACE_Y_CLOSED + CLOSE_OVERPUSH, CLOSE_PUSH_Z))
        self.move({'wrist_extension': past_shut}, seconds=5.0, require_success=False)
        time.sleep(1.0)
        self.move({'wrist_extension': max(0.0, past_shut - 0.02)}, seconds=1.0, require_success=False)
        self.say('Second push, to make sure it is all the way in.')
        self.move({'wrist_extension': past_shut}, seconds=3.0, require_success=False)
        time.sleep(1.0)
        self.move({'wrist_extension': 0.0}, seconds=4.0)
        self.move({'joint_lift': TRAVEL_LIFT})
        self.opening = 0.0

    # ------------------------------------------------------------------ arm helpers
    def stow(self, lift):
        """Arm in, then lift, then wrist straight: in that order nothing swings into the counter."""
        self.move({'wrist_extension': 0.0}, seconds=3.0)
        self.move({'joint_lift': lift, 'joint_wrist_yaw': 0.0, 'joint_wrist_pitch': 0.0, 'joint_wrist_roll': 0.0},
                  seconds=3.0)

    def release_and_back_off(self):
        self.say('Letting go of the handle and pulling the hand away.')
        self.move({'joint_gripper_finger_left': GRIPPER_HANDLE_OPEN, 'joint_gripper_finger_right': GRIPPER_HANDLE_OPEN})
        self.move({'wrist_extension': 0.0}, seconds=2.0)
        # Arm in, so the hand is far from the counter: raise it and turn the wrist back in one move.
        self.move({'joint_lift': TRAVEL_LIFT, 'joint_wrist_roll': 0.0})

    def lift_for(self, point):
        """Lift value that puts the grasp centre at the point's height (with the current wrist pose)."""
        target = self.map_to_base(point)
        grasp = self.frame_in_base('link_grasp_center')
        return min(1.08, max(0.1, self.positions['joint_lift'] + target.z - grasp.z))

    def extension_for(self, point):
        """Arm extension that puts the grasp centre at the point, along the arm (base_link -y)."""
        target = self.map_to_base(point)
        grasp = self.frame_in_base('link_grasp_center')
        ext = self.positions['wrist_extension'] + grasp.y - target.y
        if ext < -0.005 or ext > 0.52:
            raise TaskFailed(f'point {point} is out of the arm\'s reach from here (extension {ext:.3f}).')
        return min(0.5, max(0.0, ext))

    def move(self, targets, seconds=2.0, require_success=True):
        """Send one FollowJointTrajectory goal and wait for it to finish (skipped if already there)."""
        if all(name in self.positions and abs(self.positions[name] - v) < 0.005 for name, v in targets.items()):
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(targets)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in targets.values()]
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int((seconds % 1) * 1e9)
        goal.trajectory.points = [point]
        handle = self.wait(self.traj.send_goal_async(goal), 10.0, 'joint goal to be accepted')
        if not handle.accepted:
            raise TaskFailed(f'joint goal {targets} was rejected.')
        result = self.wait(handle.get_result_async(), seconds * 20.0 + 60.0, 'joint goal to finish')
        if result.status != GoalStatus.STATUS_SUCCEEDED and require_success:
            # Pushing or holding something can stop a joint short; only report it.
            self.get_logger().warning(f'Joint goal {targets} ended with status {result.status}.')
        time.sleep(0.2)   # let joint states catch up

    # ------------------------------------------------------------------ base helpers
    # Base moves use the driver's streaming "move by" command, which the simulator carries out accurately
    # (measured: 20 deg turns within 0.2 deg, 0.2 m drives within 3 mm). Two things to work around:
    #  - The simulator runs far slower than real time here (about 10%, and slower while the base moves),
    #    so a move is "finished" only once the pose has been still for a while of SIMULATOR time (/clock).
    #  - Its relative turn compares headings without wrapping the angle, so a turn that crosses 180 degrees
    #    stops just after crossing. The robot starts facing 180 degrees, so turns are repeated until the
    #    heading is right: the second command finishes the turn.
    def go_to(self, x, y, yaw, gripper=None):
        """Turn toward the goal, drive straight to it (backward if that turns less), then turn to yaw."""
        try:
            bx, by, byaw = self.base_pose()
            if math.hypot(x - bx, y - by) > 0.02:
                heading = math.atan2(y - by, x - bx)
                if abs(wrap(heading - byaw)) > math.pi / 2:
                    heading = wrap(heading + math.pi)      # drive backward: less turning
                self.turn_to(heading, gripper)
                self.drive_to(x, y, gripper)
            self.turn_to(yaw, gripper)
            bx, by, byaw = self.base_pose()
            self.say(f'Base at x = {bx:.3f}, y = {by:.3f}, yaw = {math.degrees(byaw):.1f} deg '
                     f'(goal {x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}).')
            if math.hypot(x - bx, y - by) > 0.04 or abs(wrap(yaw - byaw)) > 0.02:
                raise TaskFailed(f'could not drive to ({x:.2f}, {y:.2f}); stopped at ({bx:.2f}, {by:.2f}).')
        finally:
            self.call(self.streaming_off)

    def turn_to(self, yaw, gripper=None, tol=0.005):
        for _ in range(8):
            error = wrap(yaw - self.base_pose()[2])
            if abs(error) < tol:
                return
            self.stream_base(rotate=error, gripper=gripper)

    def drive_to(self, x, y, gripper=None, tol=0.005):
        """Drive along the base's own axis until the goal is reached along that axis."""
        for _ in range(6):
            bx, by, byaw = self.base_pose()
            ahead = (x - bx) * math.cos(byaw) + (y - by) * math.sin(byaw)
            if abs(ahead) < tol:
                return
            self.stream_base(translate=ahead, gripper=gripper)

    def line_up_with(self, x_map, gripper=None):
        """Drive along the base's axis so the grasp centre is straight in front of x_map
        (as grabJam.py does for the jar)."""
        try:
            offset = 0.0
            yaw0 = self.base_pose()[2]
            for _ in range(4):
                if abs(wrap(self.base_pose()[2] - yaw0)) > math.radians(5):
                    raise TaskFailed('the base turned while sliding sideways (the arm may have hit something).')
                target = self.map_to_base((x_map, 0.0, 0.0))
                offset = target.x - self.frame_in_base('link_grasp_center').x
                if abs(offset) < 0.01:
                    break
                self.stream_base(translate=offset, gripper=gripper)
            self.say(f'Arm lined up with x = {x_map:.2f} (off by {offset:.3f} m).')
        finally:
            self.call(self.streaming_off)

    def stream_base(self, translate=0.0, rotate=0.0, gripper=None):
        """One relative base move; returns once the base has stopped (judged in simulator time)."""
        self.call(self.streaming_on)
        p = self.positions
        # The command sets every joint, so send the current values and only the base moves. The driver
        # multiplies the gripper value by GRIPPER_STREAM_SCALE, so divide by it first. While holding the jar,
        # send the grip command rather than the fingers' current position, or the grip would go slack.
        finger = p['joint_gripper_finger_left'] if gripper is None else gripper
        qpos = [p['wrist_extension'], p['joint_lift'], p['joint_wrist_yaw'], p['joint_wrist_pitch'],
                p['joint_wrist_roll'], p['joint_head_pan'], p['joint_head_tilt'], finger / GRIPPER_STREAM_SCALE,
                float(translate), 0.0 if translate else float(rotate)]
        self.joint_pose_pub.publish(Float64MultiArray(data=[float(v) for v in qpos]))
        sent = self.sim_now()
        last, last_change, moved = self.base_pose(), sent, False
        wall_end = time.time() + 600.0
        while time.time() < wall_end:
            time.sleep(0.1)
            now, pose = self.sim_now(), self.base_pose()
            if math.hypot(pose[0] - last[0], pose[1] - last[1]) > 0.0005 or abs(wrap(pose[2] - last[2])) > 0.001:
                moved, last_change, last = True, now, pose
            if moved and now - last_change > 0.15:
                return
            if not moved and now - sent > 2.0:
                self.get_logger().warning('The base did not start moving; trying again.')
                return
        self.get_logger().warning('Base move did not finish within 10 minutes.')

    def sim_now(self):
        """Simulator time in seconds (from /clock); wall time if /clock has not arrived."""
        return self.sim_time if self.sim_time is not None else time.time()

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    # ------------------------------------------------------------------ perception
    def on_joints(self, msg):
        self.positions = dict(zip(msg.name, msg.position))

    def on_gripper_markers(self, msg):
        for m in msg.markers:
            if m.id != JAR_MARKER_ID:
                continue
            self.jar_in_gripper_at = time.time()
            # The detector stamps these with the head camera's frame; they come from the gripper camera
            # (same fix as grabJam.py).
            pose = PoseStamped(header=m.header, pose=m.pose)
            pose.header.frame_id = 'gripper_camera_color_optical_frame'
            try:
                tf = self.tf_buffer.lookup_transform('map', pose.header.frame_id, Time())
            except TransformException:
                return
            p = do_transform_pose_stamped(pose, tf).pose.position
            self.jar_seen_gripper = (time.time(), (p.x, p.y, p.z))

    def on_head_markers(self, msg):
        for m in msg.markers:
            if m.id != JAR_MARKER_ID:
                continue
            pose = PoseStamped(header=m.header, pose=m.pose)
            try:
                tf = self.tf_buffer.lookup_transform('map', pose.header.frame_id, Time())
            except TransformException:
                return
            p = do_transform_pose_stamped(pose, tf).pose.position
            self.jar_seen_head = (time.time(), (p.x, p.y, p.z))

    def jar_in_gripper(self, seconds=3.0):
        end = time.time() + seconds
        while time.time() < end:
            if time.time() - self.jar_in_gripper_at < 0.5:
                return True
            time.sleep(0.1)
        return False

    def in_drawer(self, p):
        x0, x1, y0, y1, z0, z1 = DRAWER_BOX
        return x0 <= p[0] <= x1 and y0 <= p[1] <= y1 and z0 <= p[2] <= z1

    def jar_location(self, seconds):
        """Watch the gripper camera: 'hand' if the jar is at the grasp centre, its map position if it is
        inside the drawer, None if not seen."""
        end = time.time() + seconds
        while time.time() < end:
            time.sleep(0.2)
            if not self.jar_seen_gripper or time.time() - self.jar_seen_gripper[0] > 1.0:
                continue
            p = self.jar_seen_gripper[1]
            g = self.tf_buffer.lookup_transform('map', 'link_grasp_center', Time()).transform.translation
            if math.dist(p, (g.x, g.y, g.z)) < 0.06:
                return 'hand'
            if self.in_drawer(p):
                return p
        return None

    def look_for_jar_in_drawer(self):
        """Point the head at the drawer and check whether the jar's lid marker is inside it."""
        pan, tilt = self.positions['joint_head_pan'], self.positions['joint_head_tilt']
        self.say('Looking into the drawer with the head camera.')
        self.move({'joint_head_pan': -math.pi / 2, 'joint_head_tilt': -0.8})
        end, found = time.time() + 8.0, None
        while time.time() < end and found is None:
            time.sleep(0.2)
            if self.jar_seen_head and time.time() - self.jar_seen_head[0] < 1.0:
                if self.in_drawer(self.jar_seen_head[1]):
                    found = self.jar_seen_head[1]
        self.move({'joint_head_pan': pan, 'joint_head_tilt': tilt})
        return found

    def finger(self):
        return self.positions.get('joint_gripper_finger_left', 0.0)

    def gripper_is_empty(self):
        return self.finger() < GRIPPER_EMPTY

    # ------------------------------------------------------------------ TF and plumbing
    def base_pose(self):
        t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def grasp_map_y(self):
        return self.tf_buffer.lookup_transform('map', 'link_grasp_center', Time()).transform.translation.y

    def map_to_base(self, point):
        p = PointStamped()
        p.header.frame_id = 'map'
        p.point.x, p.point.y, p.point.z = (float(v) for v in point)
        return do_transform_point(p, self.tf_buffer.lookup_transform('base_link', 'map', Time())).point

    def frame_in_base(self, frame):
        return self.tf_buffer.lookup_transform('base_link', frame, Time()).transform.translation

    def wait_ready(self):
        end = time.time() + 120.0
        needed = ('wrist_extension', 'joint_lift', 'joint_wrist_yaw', 'joint_wrist_pitch', 'joint_wrist_roll',
                  'joint_head_pan', 'joint_head_tilt', 'joint_gripper_finger_left')
        while time.time() < end:
            if all(n in self.positions for n in needed) and self.traj.server_is_ready():
                try:
                    self.base_pose()
                    return
                except TransformException:
                    pass
            time.sleep(0.2)
        raise TaskFailed('joint states, TF or the joint controller are not available.')

    def call(self, client):
        if not client.wait_for_service(timeout_sec=5.0):
            raise TaskFailed(f'service {client.srv_name} is not available.')
        self.wait(client.call_async(Trigger.Request()), 10.0, client.srv_name)

    def wait(self, future, timeout, what):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            raise TaskFailed(f'timed out waiting for {what}.')
        return future.result()

    def say(self, text):
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = DrawerTask()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
