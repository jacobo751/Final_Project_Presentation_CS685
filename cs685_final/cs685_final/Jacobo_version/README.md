# Jacobo version: Stretch kitchen tasks (CS685 final project)

A Stretch robot in the MuJoCo `large_house` simulation that takes typed commands and:

1. opens a kitchen drawer,
2. picks up the jam jar (ArUco marker 100 on its lid),
3. puts the jar in the drawer,
4. closes the drawer,
5. does steps 1 to 4 in a row,
6. searches the kitchen for the water bottle and the milk carton,
7. picks up the milk carton and puts it in the sink.

One script, `run_jacobo.py`, starts every piece, asks for a command (a pop-up box, or the terminal with `--terminal`) and reports progress.

## How to run

```bash
micromamba activate stretch_humble
cd ~/ament_ws && colcon build --packages-select cs685_final   # once, or after changing the launch file
source ~/ament_ws/install/setup.zsh
cd ~/ament_ws/src/Final_Project_Presentation_CS685/cs685_final/cs685_final/Jacobo_version
python run_jacobo.py              # full large_house, pop-up box
python run_jacobo.py --terminal   # type commands in the terminal instead
python run_jacobo.py --minimal    # only the kitchen counter
```

Type a number (1 to 7) or the words, such as "Open the drawer". Type `quit` or press Ctrl+C to stop everything.
Each process writes its output to `~/.ros/jacobo_run/<date-time>/`; the folder is printed at start.

## Files this version uses

### In this folder (`cs685_final/cs685_final/Jacobo_version/`)

| File | Role |
|---|---|
| `run_jacobo.py` | Starts every process, reads the command, calls the services in order, follows the logs. |
| `grabJam.py` | Grasp node: finds the ArUco marker, lines the base up, reaches with IK, visual-servos with the gripper camera, closes and lifts. Service `/start_grab`. This is Jacobo's copy; it is not the same as `Grasp/grabJam.py`. |
| `drawer_task.py` | Task node: services `/open_drawer`, `/place_in_drawer`, `/close_drawer`, `/go_home`, `/search_objects`, `/line_up_milk`, `/place_in_sink`. |

### From the main project (`cs685_final/`)

| File | Why it is needed |
|---|---|
| `cs685_final/Grasp/robot_kinematics_arm.py` | IK server (`/milestoneII/execute_cartesian_point`) that `grabJam.py` uses. |
| `Perception/object_detector.py` | Finds the water bottle and milk carton and publishes virtual ArUco markers 101 and 102. Two copies run: one on the head camera, one on the gripper camera. |
| `Perception/object_geometry.py` | Imported by `object_detector.py`. |
| `Perception/handle_detector.py` | Imported by `object_detector.py` (`image_to_numpy`). |
| `Perception/handle_geometry.py` | Imported by `object_detector.py` and `object_geometry.py` (`depth_to_meters`). |
| `launch/final.launch.py` | Simulator, cameras and both ArUco detectors (`ros2 launch cs685_final final.launch.py`). |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/cs685_final` | Build the `cs685_final` package so the launch file can be found. |
| `SpaCy to PDDL/task_controller.py`, `spacy_to_pddl.py` | Started by `final.launch.py`, but none of the 7 commands uses them. |

### Not used by this version

`Manipulation/`, `Search/`, `cs685_final/Planner/`, `cs685_final/Grasp/grabJam.py`, `pddl/`, and the planner files in `SpaCy to PDDL/`.

### Outside this repository

- ROS 2 Humble packages: `cs685_fall26_materials` (the `large_house` simulator, `milestoneV.launch.py`, `detect_aruco_sim.py`, `jam_jar_marker.yaml`, and the `ExecuteCartesianPoint` action), `stretch_core` (ArUco marker dictionary), `stretch_description` (robot URDF for IK), `tf2_ros`, `tf2_geometry_msgs`, `control_msgs`, `std_srvs`.
- Python: `numpy`, `opencv-python`, `ikpy`, `xacro`.

## Diagrams

### 1. System architecture: processes, topics and services

```mermaid
flowchart LR
    user([User: pop-up box or terminal])
    runner["run_jacobo.py<br/>(command parser + sequencer)"]

    subgraph sim["final.launch.py"]
        mujoco["MuJoCo large_house<br/>+ Stretch driver"]
        arucoHead["detect_aruco_sim.py<br/>(head camera)"]
        arucoGrip["detect_aruco_sim.py<br/>(gripper camera)"]
    end

    ik["robot_kinematics_arm.py<br/>(IK server)"]
    grab["grabJam.py<br/>(grasp)"]
    drawer["drawer_task.py<br/>(drawer, search, sink)"]
    objHead["object_detector.py<br/>(head camera)"]
    objGrip["object_detector.py<br/>(gripper camera)"]

    user -->|"command 1 to 7"| runner
    runner -->|"/start_grab<br/>/grab_jam/set_parameters"| grab
    runner -->|"/open_drawer /place_in_drawer /close_drawer<br/>/go_home /search_objects /line_up_milk /place_in_sink"| drawer

    mujoco -->|"camera images"| arucoHead & arucoGrip & objHead & objGrip
    arucoHead -->|"/aruco/marker_array (id 100)"| grab & drawer
    arucoGrip -->|"/gripper_aruco/marker_array"| grab & drawer & runner
    objHead -->|"/aruco/marker_array (ids 101, 102)<br/>/objects/json"| grab & drawer
    objGrip -->|"/gripper_aruco/marker_array<br/>/objects_gripper/json"| grab & drawer

    grab -->|"/milestoneII/execute_cartesian_point"| ik
    ik -->|"follow_joint_trajectory"| mujoco
    grab -->|"follow_joint_trajectory<br/>/stretch/cmd_vel /joint_pose_cmd"| mujoco
    drawer -->|"follow_joint_trajectory<br/>/joint_pose_cmd"| mujoco
    mujoco -->|"/stretch/joint_states, TF, /clock"| grab & drawer & runner
```

### 2. Sequence: command 5, "Do all four steps"

```mermaid
sequenceDiagram
    actor U as User
    participant R as run_jacobo.py
    participant D as drawer_task.py
    participant G as grabJam.py
    participant IK as IK server
    participant S as Simulator

    U->>R: "5"
    R->>D: /open_drawer
    D->>S: back away, grasp handle, pull 0.30 m, release, drive back
    D-->>R: log "DRAWER_TASK: open_drawer done"
    R->>D: /go_home
    D-->>R: "go_home done"
    R->>G: set parameters (marker 100, jar settings)
    R->>G: /start_grab
    G->>S: locate jar (head + gripper ArUco), line up base
    G->>IK: Cartesian goal (pre-grasp point)
    IK->>S: joint trajectory
    G->>S: visual servo with gripper camera, close gripper, lift
    G-->>R: log "Moving arm up now"
    R->>S: check finger position (is the jar held?)
    R->>D: /place_in_drawer
    D->>S: drive to drawer, lower jar, release
    D-->>R: "place_in_drawer done"
    R->>D: /close_drawer
    D->>S: push drawer front shut
    D-->>R: "close_drawer done"
    R-->>U: "the jam jar is in the drawer and the drawer is closed"
```

### 3. Grasp state machine (grabJam.py)

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> LocateObject: /start_grab
    LocateObject --> Failed: marker not seen by either camera
    LocateObject --> AlignBase: median of marker detections
    AlignBase --> OpenGripper: base lined up with the object
    OpenGripper --> IKReach: gripper open
    IKReach --> Failed: IK goal rejected or failed
    IKReach --> VisualServo: arm at pre-grasp point
    VisualServo --> VisualServo: error above tolerance (correct lift, extension, base x)
    VisualServo --> CloseAndLift: error within tolerance
    CloseAndLift --> Holding: lifted
    Holding --> Idle: /reset_grab
    Failed --> Idle: /reset_grab
```

### 4. Command handling in run_jacobo.py

```mermaid
flowchart TD
    start([Start]) --> launch["Start simulator, IK server, grabJam.py,<br/>drawer_task.py, 2 object detectors"]
    launch --> ready{"All services ready?"}
    ready -- no, timeout --> stop([Stop everything])
    ready -- yes --> ask["Ask for a command"]
    ask --> parse{"Parse: number or words"}
    parse -- quit --> stop
    parse -- unknown --> ask
    parse -- "1 open" --> open["/open_drawer"]
    parse -- "2 pick up" --> grabJar["/go_home, then /start_grab (jar)"]
    parse -- "3 put in" --> holding{"Jar in gripper?"}
    holding -- yes --> place["/place_in_drawer"]
    holding -- no --> all
    parse -- "4 close" --> close["/close_drawer"]
    parse -- "5 all" --> all["open, grab, place, close"]
    parse -- "6 search" --> search["/search_objects"]
    parse -- "7 milk to sink" --> milk["/line_up_milk, /start_grab (marker 102),<br/>/place_in_sink"]
    open & grabJar & place & close & all & search & milk --> ask
```

## Which diagrams to submit

For a robotics final project, these four usually cover what graders ask for:

| Diagram | Shows |
|---|---|
| 1. System architecture | Which processes run and how they talk (ROS topics, services, actions). |
| 2. Sequence diagram | The order of calls during the main task. |
| 3. State machine | How the grasp works and how it fails. |
| 4. Command flow | How the user's command is chosen and checked. |

If the assignment names specific diagrams, follow that list instead.
