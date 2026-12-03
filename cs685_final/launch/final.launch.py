from pathlib import Path
from launch_ros.actions import Node 
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,  SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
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



    # Also create nodes here too.


    # Insert the variable names of the nodes/launch files here.
    return LaunchDescription([
        GroupAction([
            # Use the project's recommended ROS middleware, preserving overrides.
            SetEnvironmentVariable(
                "RMW_IMPLEMENTATION",
                EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp"),
            ),
            large_house_bringup_launch
        ]),
    ])