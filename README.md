# CS685 Final Project: Stretch robot kitchen tasks

A Hello Robot Stretch 3, simulated in MuJoCo in the `large_house` scene, carries out typed commands in the kitchen:

| # | Command | What the robot does |
|---|---|---|
| 1 | Open the drawer | Grasps the drawer handle and pulls the drawer open |
| 2 | Pick up the jam jar | Finds the jar's ArUco marker, reaches with IK, lines up with the gripper camera, grasps and lifts |
| 3 | Put the jam jar in the drawer | Drives to the open drawer, lowers the jar in and lets go |
| 4 | Close the drawer | Pushes the drawer shut |
| 5 | Do all four steps | Steps 1 to 4 in a row |
| 6 | Search for the water bottle and milk carton | Looks around with the head camera and drives to other viewpoints until both are found |
| 7 | Put the milk carton in the sink | Picks up the milk carton and places it in the sink |
| 8 | Uncertain environment | Runs 6 then 7 in one go: searches for the objects, then puts the milk carton in the sink |

### Environments

The goal in both is: **water bottle in the sink AND jam jar in a kitchen drawer**.

| Environment | Start with | Jam jar | Water bottle |
|---|---|---|---|
| Known (`large_house`) | `python run_jacobo.py` | Kitchen counter, next to the drawer | Already in the sink |
| Uncertain/unknown (`new_large_house`) | `python run_jacobo.py --unknown` | Living-room coffee table | Bedroom counter |

The kitchen (drawer and sink) and the robot's start pose are the same in both.
What the robot does in the unknown house, its limits and the next step (SLAM + Nav2) are in the [Jacobo_version README](cs685_final/cs685_final/Jacobo_version/README.md#unknown-environment).

The working version is in [`cs685_final/cs685_final/Jacobo_version/`](cs685_final/cs685_final/Jacobo_version/). Its [README](cs685_final/cs685_final/Jacobo_version/README.md) has the system diagrams.

## Requirements

| Requirement | Version used |
|---|---|
| OS | macOS on Apple silicon, or Ubuntu 22.04, or Windows 11 |
| ROS 2 | Humble, installed with micromamba from RoboStack in an environment named `stretch_humble` |
| Python | 3.10 (in `stretch_humble`) |
| Simulator | MuJoCo 3.2.6, through `stretch_mujoco` |
| Python packages | `numpy` 1.23, `opencv` (`cv2`) 4.6, `ikpy` 4.5, `xacro` 2.0 |

### ROS packages in the workspace

All of them go in `~/ament_ws/src/`, next to this repository:

| Package | Source | Used for |
|---|---|---|
| `cs685_fall26_materials` | https://github.com/dporfirio/cs685_fall26_materials | `large_house` scene, camera launch, ArUco detector, `ExecuteCartesianPoint` action |
| `stretch_ros2` | https://github.com/hello-robot/stretch_ros2 | Stretch driver, `stretch_core` (ArUco marker dictionary), `stretch_description` (robot model for IK) |
| `stretch_mujoco` | https://github.com/hello-robot/stretch_mujoco | MuJoCo simulation of the Stretch |
| `ros2_numpy` | https://github.com/hello-robot/ros2_numpy | Message to NumPy conversion, needed by the Stretch packages |
| `cs685_final` | this repository | Launch file, IK server, perception, task nodes |

```text
~/ament_ws/
└── src/
    ├── cs685_fall26_materials/
    ├── stretch_ros2/
    ├── stretch_mujoco/
    ├── ros2_numpy/
    └── Final_Project_Presentation_CS685/
        └── cs685_final/          <- the ROS package
```

## Setup (once)

1. **Create the `stretch_humble` environment** and install the Stretch simulator. Follow the course guide for your system:
   [Mac](https://github.com/dporfirio/cs685_fall26_materials/blob/main/GettingStartedMac.md),
   [Linux](https://github.com/dporfirio/cs685_fall26_materials/blob/main/GettingStartedLinux.md) or
   [Windows](https://github.com/dporfirio/cs685_fall26_materials/blob/main/GettingStartedWindows.md).

2. **Get the latest course materials.** The unknown environment needs `cs685_fall26_materials` from 7 December 2026 or later (`git -C ~/ament_ws/src/cs685_fall26_materials pull`).

3. **Clone this repository** into the workspace:

   ```bash
   cd ~/ament_ws/src
   git clone https://github.com/jacobo751/Final_Project_Presentation_CS685.git
   ```

4. **Install the Python packages** used by the IK server and the object detector, if the guide did not already install them:

   ```bash
   micromamba activate stretch_humble
   python -m pip install ikpy opencv-python
   ```

5. **Build the workspace**. This installs the launch file, so `ros2 launch cs685_final final.launch.py` can find it:

   ```bash
   micromamba activate stretch_humble
   cd ~/ament_ws
   colcon build --symlink-install
   ```

   Run `colcon build --packages-select cs685_final` again after changing `cs685_final/launch/final.launch.py`.

## Run

```bash
micromamba activate stretch_humble
source ~/ament_ws/install/setup.zsh
cd ~/ament_ws/src/Final_Project_Presentation_CS685/cs685_final/cs685_final/Jacobo_version
python run_jacobo.py
```

On Linux with bash, source `setup.bash` instead of `setup.zsh`.

`run_jacobo.py` starts everything in one terminal: the simulator, the cameras, the ArUco detectors, the IK server, the grasp node, the task node and two object detectors. It waits until all of them are ready (the simulator can take a few minutes), then asks for a command in a pop-up box.
Type a number from 1 to 8, or the words, for example `Open the drawer`. Choose **Quit** or press Ctrl+C to stop everything.

| Option | Effect |
|---|---|
| `python run_jacobo.py --terminal` | Ask for commands in the terminal instead of a pop-up box |
| `python run_jacobo.py --minimal` | Load only the kitchen counter instead of the full `large_house` (starts faster) |
| `python run_jacobo.py --unknown` | Load the new/uncertain/unknown house (`new_large_house`) instead of the known one |

The output of each process goes to `~/.ros/jacobo_run/<date-time>/`. The folder is printed at start.

## Files used to run

| File | Role |
|---|---|
| `cs685_final/cs685_final/Jacobo_version/run_jacobo.py` | Starts every process, reads commands, calls the task services in order |
| `cs685_final/cs685_final/Jacobo_version/grabJam.py` | Grasp node (`/start_grab`) |
| `cs685_final/cs685_final/Jacobo_version/drawer_task.py` | Drawer, search and sink tasks |
| `cs685_final/cs685_final/Grasp/robot_kinematics_arm.py` | IK server (`/milestoneII/execute_cartesian_point`) |
| `cs685_final/Perception/object_detector.py` and `object_geometry.py`, `handle_detector.py`, `handle_geometry.py` | Find the water bottle and milk carton and publish virtual ArUco markers 101 and 102 |
| `cs685_final/launch/final.launch.py` | Simulator, cameras and ArUco detectors |
| `cs685_final/package.xml`, `setup.py`, `setup.cfg`, `resource/cs685_final` | ROS package definition |

The other folders (`Manipulation/`, `Search/`, `SpaCy to PDDL/`, `cs685_final/Planner/`, `cs685_final/Grasp/grabJam.py`, `pddl/`) are earlier work by the team and are not needed by `run_jacobo.py`.

`final.launch.py` also starts `SpaCy to PDDL/task_controller.py`. It needs the packages in `SpaCy to PDDL/requirements.txt` (`spacy`, `unified-planning`, `up-fast-downward`). Without them that one process stops at start, and everything else runs normally.

## Troubleshooting

| Problem | Fix |
|---|---|
| `Package 'cs685_final' not found` | Build the workspace (setup step 5), then `source ~/ament_ws/install/setup.zsh` |
| `ModuleNotFoundError: ikpy` or `cv2` | Activate `stretch_humble` first, then install them (setup step 4) |
| `Timed out waiting for ...` | Open that process's log in the folder printed at start |
| The jar moved after a failed grasp | Quit and start `run_jacobo.py` again, which resets the scene |
