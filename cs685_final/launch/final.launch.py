from pathlib import Path
from launch_ros.actions import Node 
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, GroupAction, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,  SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

def generate_launch_description():

    # Here is where all of the other launch files that we need go.
    large_house_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("cs685_fall26_materials"),
                "launch",
                "large_house_bringup.launch.py",
            ])
        ),
        launch_arguments={
            # If we need the start x, y and yaw but leave them commented for now
            #"start_x": LaunchConfiguration("start_x"),
            #"start_y": LaunchConfiguration("start_y"),
            #"start_yaw": LaunchConfiguration("start_yaw"),
            "mode": "navigation",
        }.items(),
    )

    spacy_task_controller = ExecuteProcess(
        cmd = [
            "python3",
            PathJoinSubstitution([
                FindPackageShare("cs685_final"),
                "spacy_to_pddl",
                "task_controller.py",
            ])
        ],
        output = "screen",
        emulate_tty = True,
    )

    aruco = DeclareLaunchArgument(
            "aruco",
            default_value = "true",
            description = "Turn on ARUCO marker detection",
        )
    
    # minimal:=true  -> only the kitchen counter, floor and robot (the default, as before)
    # minimal:=false -> the full large_house environment
    minimal = DeclareLaunchArgument(
            "minimal",
            default_value = "true",
            choices = ["true", "false"],
            description = "Load only the kitchen counter instead of the full large_house",
        )

    # unknown:=false -> the known large_house (the default)
    # unknown:=true  -> the new/uncertain/unknown house (new_large_house.xml): same kitchen, but the
    #                   jam jar is on the living-room coffee table and the water bottle in the bedroom.
    # The simulator driver picks the scene from CS685_HOUSE_SCENE, which is all that
    # cs685_fall26_materials' new_large_house.launch.py sets. minimal:=true only applies to the known house.
    unknown = DeclareLaunchArgument(
            "unknown",
            default_value = "false",
            choices = ["true", "false"],
            description = "Load the new/uncertain/unknown large house instead of the known one",
        )
    house_scene = SetEnvironmentVariable(
        "CS685_HOUSE_SCENE",
        PythonExpression(["'new_large_house' if '", LaunchConfiguration("unknown"), "' == 'true' else 'large_house'"]),
    )

    cameras = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("cs685_fall26_materials"),
                "launch",
                "milestoneV.launch.py",
            ])
        ),
        launch_arguments={"use_cameras": "true", "minimal": LaunchConfiguration("minimal"), "mode": "navigation"}.items(),
    )


    # Also create nodes here too.


    # Insert the variable names of the nodes/launch files here.
    return LaunchDescription([
        GroupAction([
            # Use the project's recommended ROS middleware, preserving overrides.
            SetEnvironmentVariable(
                "RMW_IMPLEMENTATION",
                EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp"),
            ),
            # large_house_bringup_launch is not started here: "cameras"
            # (milestoneV.launch.py) already includes it, and starting it
            # twice ran two simulators that confused the jar's position.
            spacy_task_controller,
        ]),
        aruco,
        minimal,
        unknown,
        house_scene,   # must come before "cameras", which starts the simulator
        cameras,
        # ARUCO Marker Node
        Node(
            package = "cs685_fall26_materials",
            executable = "detect_aruco_sim.py",
            output = "screen",
            condition = IfCondition(LaunchConfiguration("aruco")),
            parameters = [
                PathJoinSubstitution([
                    FindPackageShare("stretch_core"), "config", "stretch_marker_dict.yaml",
                ]),
                PathJoinSubstitution([
                    FindPackageShare("cs685_fall26_materials"), "config", "jam_jar_marker.yaml",
                ]),
                {"use_sim_time": True},
            ],
            remappings = [
                ("/camera/aligned_depth_to_color/image_raw", "/camera/depth/image_rect_raw"),
            ],
        ),
        # Gripper ARUCO Marker Node, for use in visual servoing to still be able to read the aruco point as the gripper covers point from the head camera
        Node(
            package = "cs685_fall26_materials",
            executable = "detect_aruco_sim.py",
            name  = "detect_gripper_aruco_node",
            output = "screen",
            condition = IfCondition(LaunchConfiguration("aruco")),
            parameters = [
                PathJoinSubstitution([
                    FindPackageShare("stretch_core"), "config", "stretch_marker_dict.yaml",
                ]),
                PathJoinSubstitution([
                    FindPackageShare("cs685_fall26_materials"), "config", "jam_jar_marker.yaml",
                ]),
                {"use_sim_time": True},
            ],
            remappings = [
                ("/camera/color/image_raw", "/gripper_camera/image_raw"),
                ("/camera/color/camera_info", "/gripper_camera/camera_info"),
                ("/camera/aligned_depth_to_color/image_raw", "/gripper_camera/depth/image_rect_raw"),
                ("/aruco/marker_array", "/gripper_aruco/marker_array"),
                ("/aruco/axes", "/gripper_aruco/axes"),
                ("/aruco/point_cloud2", "/gripper_aruco/point_cloud2"),
                ("/aruco/wrist_inside", "/gripper_aruco/wrist_inside"),
                ("/aruco/wrist_top", "/gripper_aruco/wrist_top"),
            ],
        ),
    ])