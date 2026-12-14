#!/usr/bin/env python3
"""One-terminal runner for the Jacobo version.

Starts the same four pieces as the four-terminal setup, then asks what to do:

    Terminal 1  ros2 launch cs685_final final.launch.py   (simulator, cameras, ArUco)
    Terminal 2  Grasp/robot_kinematics_arm.py              (IK server)
    Terminal 3  Jacobo_version/grabJam.py                  (the grasp)
    Terminal 4  /start_grab service call                   (sent when you type the command)
    Terminal 5  Jacobo_version/drawer_task.py              (open drawer, put the jar in, close it, search)
    Terminal 6  Perception/object_detector.py              (finds the water bottle and milk carton)
    Terminal 7  Perception/object_detector.py camera:=gripper  (the same, in the gripper camera, for grabbing)

Usage (after `micromamba activate stretch_humble` and `source ~/ament_ws/install/setup.zsh`):

    python run_jacobo.py              # asks in a pop-up box
    python run_jacobo.py --terminal   # asks in the terminal instead
    python run_jacobo.py --minimal    # only the kitchen counter instead of the full large_house
    python run_jacobo.py --unknown    # the new/uncertain/unknown house (jar in the living room, bottle in the bedroom)

Commands, in this order (type the number or the words):
    1  "Open the drawer"
    2  "Pick up the jam jar"
    3  "Put the jam jar in the drawer"
    4  "Close the drawer"
    5  all four steps
    6  "Search for the water bottle and milk carton"
    7  "Put the milk carton in the sink"
    8  uncertain environment: 6 then 7 (search, then the milk carton to the sink)
"Put the jam jar in the drawer" without the jar in the gripper does all four.
"Quit" (or Ctrl+C) stops everything.
Each piece writes its full output to a log file; the folder is printed at start.
The four-terminal way still works the same; this script does not change any file.
"""

import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from visualization_msgs.msg import MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
GRASP_DIR = os.path.join(os.path.dirname(HERE), 'Grasp')
PERCEPTION_DIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'Perception')
LOG_DIR = os.path.join(os.path.expanduser('~/.ros/jacobo_run'), time.strftime('%Y%m%d-%H%M%S'))

SIM_TIMEOUT = 180.0     # seconds to wait for the simulator to come up
NODES_TIMEOUT = 60.0    # seconds to wait for the IK server and grabJam.py
GRAB_TIMEOUT = 240.0    # seconds to wait for the grab to finish
DRAWER_TIMEOUT = 1200.0 # seconds to wait for one drawer step (the simulator runs far slower than real time)

# grabJam.py lines that are only noise while it waits to be started.
QUIET = ('has NOT been located', 'Waiting for IK', 'Waiting for Joint States')
LOG_PREFIX = re.compile(r'^\[(INFO|WARN|ERROR)\] \[[0-9.]+\] \[[^\]]+\]: ')

procs = []   # (name, Popen, log file)
USE_POPUP = '--terminal' not in sys.argv
FULL_HOUSE = '--minimal' not in sys.argv
UNKNOWN_HOUSE = '--unknown' in sys.argv
QUESTION = ('Type a number (or the words):\n'
            '1. Open the drawer\n2. Pick up the jam jar\n3. Put the jam jar in the drawer\n4. Close the drawer\n'
            '5. Do all four steps\n6. Search for the water bottle and milk carton\n'
            '7. Put the milk carton in the sink\n'
            '8. Uncertain environment: search, then the milk carton to the sink (6 + 7)')
# What grabJam.py grabs (its parameters). Marker 100 is the real ArUco marker on the jar lid; 102 is the
# virtual marker Perception/object_detector.py puts on top of the milk carton.
# holds_above: after the grab, fingers stopped above this value mean the object is in the gripper.
JAR = {'name': 'jam jar', 'marker_id': 100, 'z_grab_offset': 0.016, 'gripper_close': -0.15, 'min_lift': 0.857,
       'holds_above': -0.10, 'prepare': 'go_home'}
MILK = {'name': 'milk carton', 'marker_id': 102, 'z_grab_offset': 0.0, 'gripper_close': -0.35, 'min_lift': 0.857,
        'holds_above': -0.15, 'prepare': 'line_up_milk'}
NUMBERS = {'1': 'open_drawer', '2': 'grab', '3': 'put_jar', '4': 'close_drawer', '5': 'all', '6': 'search', '7': 'milk_to_sink',
           '8': 'uncertain'}


def ask_popup(message):
    """Show a pop-up box with a text field. Returns the text, 'quit', or None if no pop-up is possible."""
    if sys.platform == 'darwin':
        esc = message.replace('\\', '\\\\').replace('"', '\\"')
        script = (f'display dialog "{esc}" default answer "" with title "Stretch robot" '
                  'buttons {"Quit", "Send"} default button "Send" with icon caution')
        r = subprocess.run(['osascript', '-e', script], capture_output=True, text=True)
        if r.returncode != 0:                      # closed or cancelled
            return 'quit'
        m = re.search(r'button returned:(\w+), text returned:(.*)', r.stdout.strip(), re.S)
        if not m or m.group(1) == 'Quit':
            return 'quit'
        return m.group(2).strip()
    if shutil.which('zenity'):
        r = subprocess.run(['zenity', '--entry', '--title=Stretch robot', f'--text={message}',
                            '--ok-label=Send', '--cancel-label=Quit'], capture_output=True, text=True)
        return r.stdout.strip() if r.returncode == 0 else 'quit'
    return None


def ask(message):
    """Ask the user what to do: pop-up box if possible, otherwise the terminal."""
    if USE_POPUP:
        say('Waiting for your command in the pop-up box...')
        text = ask_popup(message)
        if text is not None:
            say(f'You typed: "{text}"')
            return text
    try:
        return input(f'\n{message}\n(or "quit")\n> ').strip()
    except EOFError:
        return 'quit'


def say(msg):
    print(f'\033[1m[run_jacobo]\033[0m {msg}', flush=True)


def start(name, cmd, cwd=None):
    """Start one piece in its own process group, output to LOG_DIR/name.log."""
    log_path = os.path.join(LOG_DIR, f'{name}.log')
    log = open(log_path, 'w')
    p = subprocess.Popen(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, start_new_session=True)
    procs.append((name, p, log))
    return log_path


def check_alive():
    for name, p, _ in procs:
        if p.poll() is not None:
            raise RuntimeError(f'{name} stopped (exit code {p.returncode}). '
                               f'See {os.path.join(LOG_DIR, name + ".log")}')


def stop_all():
    """Ctrl+C every piece (like closing the four terminals), then force-kill leftovers."""
    for _, p, _ in reversed(procs):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.time() + 15
    for _, p, _ in procs:
        while p.poll() is None and time.time() < deadline:
            time.sleep(0.2)
    for _, p, log in procs:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        log.close()


class Runner(Node):
    def __init__(self):
        super().__init__('run_jacobo')
        self.have_joints = False
        self.finger = -1.0
        self.create_subscription(JointState, '/stretch/joint_states', self.on_joints, 10)
        self.traj = ActionClient(self, FollowJointTrajectory, '/stretch_controller/follow_joint_trajectory')
        self.start_grab = self.create_client(Trigger, '/start_grab')
        self.grab_params = self.create_client(SetParameters, '/grab_jam/set_parameters')
        self.drawer = {name: self.create_client(Trigger, '/' + name)
                       for name in ('open_drawer', 'place_in_drawer', 'close_drawer', 'go_home', 'search_objects',
                                    'place_in_sink', 'line_up_milk')}
        # When the jar is held, the gripper camera sees its lid marker (ID 100) between the fingers.
        self.jar_seen_at = 0.0
        self.create_subscription(MarkerArray, '/gripper_aruco/marker_array', self.on_gripper_markers, 10)

    def on_gripper_markers(self, msg):
        if any(m.id == 100 for m in msg.markers):
            self.jar_seen_at = time.time()

    def jar_in_gripper(self, seconds=3.0):
        """Watch the gripper camera for a few seconds; True if it sees the jar's lid marker."""
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return time.time() - self.jar_seen_at < seconds

    def on_joints(self, msg):
        self.have_joints = True
        if 'joint_gripper_finger_left' in msg.name:
            self.finger = msg.position[msg.name.index('joint_gripper_finger_left')]

    def finger_holds(self, above):
        """True if the fingers stopped above this value. For the jar grabJam.py closes toward -0.15: on the
        jar they stop at about +0.03, empty at -0.15. Steadier than the camera, which sees the marker only
        now and then."""
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.finger > above

    def set_grab_target(self, target):
        """Set grabJam.py's parameters for the object to grab (it reads them when a grab starts)."""
        if not self.grab_params.wait_for_service(timeout_sec=5.0):
            return False
        req = SetParameters.Request()
        for name in ('marker_id', 'z_grab_offset', 'gripper_close', 'min_lift'):
            value = target[name]
            pv = (ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value) if isinstance(value, int)
                  else ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
            req.parameters.append(Parameter(name=name, value=pv))
        result = self.call(self.grab_params, req)
        return result is not None and all(r.successful for r in result.results)

    def wait_for(self, what, ready, timeout):
        say(f'Waiting for {what}...')
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            check_alive()
            if ready():
                return
        raise RuntimeError(f'Timed out waiting for {what}. Logs are in {LOG_DIR}')

    def ik_ready(self):
        names = [n for n, _ in get_action_names_and_types(self)]
        return '/milestoneII/execute_cartesian_point' in names

    def call_start_grab(self):
        return self.call(self.start_grab)

    def call(self, client, request=None):
        future = client.call_async(request if request is not None else Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result()


def wants_jam_jar(text):
    """True for 'Pick up the jam jar' and close variants (grab/get/take the jar...)."""
    words = re.findall(r'[a-z]+', text.lower())
    action = any(w in words for w in ('pick', 'grab', 'get', 'take', 'lift', 'fetch'))
    thing = 'jar' in words or 'jam' in words
    return action and thing


def parse_command(text):
    """'grab', 'put_jar', 'open_drawer', 'close_drawer', 'all', 'search', 'milk_to_sink', 'uncertain', or None."""
    number = text.strip().rstrip('.')
    if number in NUMBERS:                # "1", "2", "3" or "4"
        return NUMBERS[number]
    words = re.findall(r'[a-z]+', text.lower())
    if 'uncertain' in words:
        return 'uncertain'              # "Uncertain environment"
    if 'sink' in words and any(w in words for w in ('milk', 'carton')):
        return 'milk_to_sink'           # "Put the milk carton in the sink"
    if (any(w in words for w in ('search', 'find', 'look', 'where'))
            and any(w in words for w in ('bottle', 'water', 'milk', 'carton', 'object', 'objects'))):
        return 'search'                 # "Search for the water bottle and milk carton"
    drawer = 'drawer' in words or 'drawers' in words
    thing = 'jar' in words or 'jam' in words
    if drawer and thing:
        return 'put_jar'                # "Put the jam jar in the drawer"
    if drawer and 'open' in words:
        return 'open_drawer'
    if drawer and ('close' in words or 'shut' in words):
        return 'close_drawer'
    if wants_jam_jar(text):
        return 'grab'
    return None


def follow_drawer(log_path, step, start):
    """Print drawer_task.py's progress for one step, from byte offset start (taken before the
    request was sent, so a step that finishes at once is not missed). Returns True if it reports done."""
    with open(log_path) as f:
        f.seek(start)
        end = time.time() + DRAWER_TIMEOUT
        while time.time() < end:
            check_alive()
            line = f.readline()
            if not line:
                time.sleep(0.1)
                continue
            print('   ' + LOG_PREFIX.sub('', line.rstrip()), flush=True)
            if f'DRAWER_TASK: {step} done' in line:
                return True
            if f'DRAWER_TASK: {step} FAILED' in line:
                return False
    return False


def follow_grab(log_path, start):
    """Print grabJam.py's progress until the jar is lifted, from byte offset start. Returns True on success."""
    with open(log_path) as f:
        f.seek(start)
        end = time.time() + GRAB_TIMEOUT
        lifted_at = None
        while time.time() < end:
            check_alive()
            line = f.readline()
            if not line:
                if lifted_at and time.time() - lifted_at > 6:   # give the lift time to finish
                    return True
                time.sleep(0.1)
                continue
            if any(q in line for q in QUIET):
                continue
            print('   ' + LOG_PREFIX.sub('', line.rstrip()), flush=True)
            if 'Moving arm up now' in line:
                lifted_at = time.time()
            if 'Neither camera found the jam jar' in line or 'did NOT succeed' in line:
                return False
    return False


def main():
    os.makedirs(LOG_DIR, exist_ok=True)
    say(f'Logs: {LOG_DIR}')
    rclpy.init()
    node = Runner()
    try:
        if UNKNOWN_HOUSE:
            scene = 'the new/uncertain/unknown house (new_large_house)'
        else:
            scene = 'the full large_house' if FULL_HOUSE else 'the kitchen counter only (minimal)'
        say(f'Starting the simulator (Terminal 1) with {scene}...')
        start('t1_simulator', ['ros2', 'launch', 'cs685_final', 'final.launch.py',
                               f'minimal:={"false" if FULL_HOUSE or UNKNOWN_HOUSE else "true"}',
                               f'unknown:={"true" if UNKNOWN_HOUSE else "false"}'])
        node.wait_for('the simulator (robot joint states)', lambda: node.have_joints, SIM_TIMEOUT)
        node.wait_for('the robot controller', lambda: node.traj.server_is_ready(), SIM_TIMEOUT)
        time.sleep(5.0)  # let the cameras and ArUco detectors start

        say('Starting the IK server (Terminal 2) and grabJam.py (Terminal 3)...')
        start('t2_ik', [sys.executable, 'robot_kinematics_arm.py'], cwd=GRASP_DIR)
        grab_log = start('t3_grabjam', [sys.executable, 'grabJam.py'], cwd=HERE)
        drawer_log = start('t5_drawer', [sys.executable, 'drawer_task.py'], cwd=HERE)
        start('t6_objects', [sys.executable, 'object_detector.py'], cwd=PERCEPTION_DIR)
        # The grab's last reach uses the gripper camera; objects are close to it, so no minimum range.
        start('t7_objects_gripper', [sys.executable, 'object_detector.py', '--ros-args', '-r',
                                     '__node:=object_detector_gripper', '-p', 'camera:=gripper',
                                     '-p', 'min_range:=0.0'], cwd=PERCEPTION_DIR)
        node.wait_for('the IK server', node.ik_ready, NODES_TIMEOUT)
        node.wait_for('grabJam.py', node.start_grab.service_is_ready, NODES_TIMEOUT)
        node.wait_for('drawer_task.py', node.drawer['open_drawer'].service_is_ready, NODES_TIMEOUT)

        holding = False   # set when a grab succeeds, cleared when the jar is put down

        def drawer_step(step):
            start = os.path.getsize(drawer_log)
            result = node.call(node.drawer[step])
            if result is None or not result.success:
                say(f'drawer_task.py did not start {step}: {result.message if result else "no answer"}')
                return False
            ok = follow_drawer(drawer_log, step, start)
            if not ok:
                say(f'{step} did not finish. Full log: {drawer_log}')
            return ok

        def grab(target=JAR):
            if not drawer_step(target['prepare']):   # the jar: go to the grab spot; the milk: also line up
                return False
            if not node.set_grab_target(target):
                say('Could not set grabJam.py\'s target object (is it running?).')
                return False
            start = os.path.getsize(grab_log)
            result = node.call_start_grab()   # Terminal 4
            if result is None:
                say('grabJam.py did not answer the start call.')
                return False
            if not result.success:
                say(f'{result.message} Restart run_jacobo.py to grab again (the jar has moved).')
                return False
            say(f'Picking up the {target["name"]}...')
            if not follow_grab(grab_log, start):
                say(f'The grab did not finish. Full log: {grab_log}')
                return False
            if not node.finger_holds(target['holds_above']):
                say(f'The arm lifted, but the fingers closed to {node.finger:.3f}: '
                    f'the {target["name"]} was probably missed.')
                return False
            if target is JAR:
                nonlocal holding
                holding = True
            return True

        def finished(text):
            nonlocal message
            say(f'Done: {text} Choose "Quit" (or Ctrl+C) to stop everything.')
            message = f'Done: {text}\n\n' + QUESTION
            if USE_POPUP and sys.platform == 'darwin':
                subprocess.run(['osascript', '-e', 'beep'])

        say('Robot is ready.')
        message = 'Robot is ready.\n\n' + QUESTION
        while True:
            text = ask(message)
            message = QUESTION
            if text.lower() in ('quit', 'exit', 'q'):
                break
            command = parse_command(text)
            if command is None:
                message = f'Sorry, I don\'t know "{text}".\n\n' + QUESTION
                say('Sorry, type 1 to 8 (1 Open the drawer, 2 Pick up the jam jar, '
                    '3 Put the jam jar in the drawer, 4 Close the drawer, 5 Do all four steps, '
                    '6 Search for the water bottle and milk carton, 7 Put the milk carton in the sink, '
                    '8 Uncertain environment: 6 then 7).')
                continue

            if command == 'uncertain':
                if holding:
                    say('The jam jar is in the gripper: put it in the drawer first (3).')
                    continue
                say('Uncertain environment: search for the objects, then put the milk carton in the sink.')
                say('Step 1: searching for the water bottle and milk carton...')
                if not drawer_step('search_objects'):
                    continue
                say('Step 2: picking up the milk carton...')
                if not grab(MILK):
                    continue
                say('Step 3: carrying it to the sink...')
                if drawer_step('place_in_sink'):
                    finished('uncertain environment done: both objects were found and the milk carton is in the sink.')
            elif command == 'milk_to_sink':
                if holding:
                    say('The jam jar is in the gripper: put it in the drawer first (3).')
                    continue
                say('Putting the milk carton in the sink: pick it up, then carry it to the sink.')
                say('Step 1: picking up the milk carton...')
                if not grab(MILK):
                    continue
                say('Step 2: carrying it to the sink...')
                if drawer_step('place_in_sink'):
                    finished('the milk carton is in the sink.')
            elif command == 'search':
                say('Searching for the water bottle and milk carton...')
                if drawer_step('search_objects'):
                    finished('the search is over: the FOUND lines above say where each object is '
                             '(the water bottle is virtual ArUco marker 101, the milk carton 102).')
            elif command == 'grab':
                if grab():
                    finished('the jam jar is lifted in the gripper. Next: Put the jam jar in the drawer.')
            elif command in ('open_drawer', 'close_drawer'):
                say(f'{"Opening" if command == "open_drawer" else "Closing"} the drawer...')
                if drawer_step(command):
                    finished('the drawer is open. Next: Pick up the jam jar.' if command == 'open_drawer'
                             else 'the drawer is closed.')
            elif command == 'put_jar' and holding:
                say('Putting the jam jar in the drawer...')
                if drawer_step('place_in_drawer'):
                    holding = False
                    finished('the jam jar is in the drawer. Next: Close the drawer.')
            elif command in ('put_jar', 'all'):
                # Runs whatever is left of the four steps (open, pick up, put in, close).
                say('Doing all four steps: open the drawer, pick up the jar, put it in, close the drawer.')
                if not holding:
                    say('Step 1: opening the drawer...')
                    if not drawer_step('open_drawer'):
                        continue
                    say('Step 2: picking up the jam jar...')
                    if not grab():
                        continue
                say('Step 3: putting the jam jar in the drawer...')
                if not drawer_step('place_in_drawer'):
                    continue
                holding = False
                say('Step 4: closing the drawer...')
                if drawer_step('close_drawer'):
                    finished('the jam jar is in the drawer and the drawer is closed.')
    except KeyboardInterrupt:
        print()
    except RuntimeError as e:
        say(f'ERROR: {e}')
    finally:
        say('Stopping everything...')
        node.destroy_node()
        rclpy.try_shutdown()
        stop_all()
        say('Stopped.')


if __name__ == '__main__':
    main()
