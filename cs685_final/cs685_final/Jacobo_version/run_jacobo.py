#!/usr/bin/env python3
"""One-terminal runner for the Jacobo version.

Starts the same four pieces as the four-terminal setup, then asks what to do:

    Terminal 1  ros2 launch cs685_final final.launch.py   (simulator, cameras, ArUco)
    Terminal 2  Grasp/robot_kinematics_arm.py              (IK server)
    Terminal 3  Jacobo_version/grabJam.py                  (the grasp)
    Terminal 4  /start_grab service call                   (sent when you type the command)

Usage (after `micromamba activate stretch_humble` and `source ~/ament_ws/install/setup.zsh`):

    python run_jacobo.py              # asks in a pop-up box
    python run_jacobo.py --terminal   # asks in the terminal instead
    python run_jacobo.py --minimal    # only the kitchen counter instead of the full large_house

Type "Pick up the jam jar" in the box. "Quit" (or Ctrl+C) stops everything.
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
from visualization_msgs.msg import MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
GRASP_DIR = os.path.join(os.path.dirname(HERE), 'Grasp')
LOG_DIR = os.path.join(os.path.expanduser('~/.ros/jacobo_run'), time.strftime('%Y%m%d-%H%M%S'))

SIM_TIMEOUT = 180.0     # seconds to wait for the simulator to come up
NODES_TIMEOUT = 60.0    # seconds to wait for the IK server and grabJam.py
GRAB_TIMEOUT = 240.0    # seconds to wait for the grab to finish

# grabJam.py lines that are only noise while it waits to be started.
QUIET = ('has NOT been located', 'Waiting for IK', 'Waiting for Joint States')
LOG_PREFIX = re.compile(r'^\[(INFO|WARN|ERROR)\] \[[0-9.]+\] \[[^\]]+\]: ')

procs = []   # (name, Popen, log file)
USE_POPUP = '--terminal' not in sys.argv
FULL_HOUSE = '--minimal' not in sys.argv
QUESTION = 'What should the robot do?\n(for example: Pick up the jam jar)'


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
        self.create_subscription(JointState, '/stretch/joint_states', self.on_joints, 10)
        self.traj = ActionClient(self, FollowJointTrajectory, '/stretch_controller/follow_joint_trajectory')
        self.start_grab = self.create_client(Trigger, '/start_grab')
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

    def on_joints(self, _msg):
        self.have_joints = True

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
        future = self.start_grab.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result()


def wants_jam_jar(text):
    """True for 'Pick up the jam jar' and close variants (grab/get/take the jar...)."""
    words = re.findall(r'[a-z]+', text.lower())
    action = any(w in words for w in ('pick', 'grab', 'get', 'take', 'lift', 'fetch'))
    thing = 'jar' in words or 'jam' in words
    return action and thing


def follow_grab(log_path):
    """Print grabJam.py's progress until the jar is lifted. Returns True on success."""
    with open(log_path) as f:
        f.seek(0, os.SEEK_END)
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
        scene = 'the full large_house' if FULL_HOUSE else 'the kitchen counter only (minimal)'
        say(f'Starting the simulator (Terminal 1) with {scene}...')
        start('t1_simulator', ['ros2', 'launch', 'cs685_final', 'final.launch.py',
                               f'minimal:={"false" if FULL_HOUSE else "true"}'])
        node.wait_for('the simulator (robot joint states)', lambda: node.have_joints, SIM_TIMEOUT)
        node.wait_for('the robot controller', lambda: node.traj.server_is_ready(), SIM_TIMEOUT)
        time.sleep(5.0)  # let the cameras and ArUco detectors start

        say('Starting the IK server (Terminal 2) and grabJam.py (Terminal 3)...')
        start('t2_ik', [sys.executable, 'robot_kinematics_arm.py'], cwd=GRASP_DIR)
        grab_log = start('t3_grabjam', [sys.executable, 'grabJam.py'], cwd=HERE)
        node.wait_for('the IK server', node.ik_ready, NODES_TIMEOUT)
        node.wait_for('grabJam.py', node.start_grab.service_is_ready, NODES_TIMEOUT)

        say('Robot is ready.')
        message = 'Robot is ready.\n\n' + QUESTION
        while True:
            text = ask(message)
            message = QUESTION
            if text.lower() in ('quit', 'exit', 'q'):
                break
            if not wants_jam_jar(text):
                message = f'Sorry, I don\'t know "{text}".\nI only know how to pick up the jam jar.\n\n' + QUESTION
                say('Sorry, I only know how to pick up the jam jar. Try "Pick up the jam jar".')
                continue

            result = node.call_start_grab()   # Terminal 4
            if result is None:
                say('grabJam.py did not answer the start call.')
                continue
            if not result.success:
                say(f'{result.message} Restart run_jacobo.py to grab again (the jar has moved).')
                continue
            say('Picking up the jam jar...')
            if not follow_grab(grab_log):
                say(f'The grab did not finish. Full log: {grab_log}')
            elif node.jar_in_gripper():
                say('Done: the jam jar is lifted in the gripper. Choose "Quit" (or Ctrl+C) to stop everything.')
                message = 'Done: the jam jar is lifted in the gripper.\nClick Quit to stop the robot.'
                if USE_POPUP and sys.platform == 'darwin':
                    subprocess.run(['osascript', '-e', 'beep'])
            else:
                say('The arm lifted, but the gripper camera does not see the jar: it was probably missed.')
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
