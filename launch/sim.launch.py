"""Earthquake search-and-rescue simulation of the flipper snake.

ros2 launch snake_rescue_sim sim.launch.py [gui:=true] [rviz:=true] [explore:=false] [slam:=false]
                                           [world:=<path.sdf>] [x:=0.0] [y:=0.0] [yaw:=0.0]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def gz_and_spawn(context):
    pkg = get_package_share_directory("snake_rescue_sim")
    world = LaunchConfiguration("world").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes")
    gz_args = f"-r -v 3 {world}" if gui else f"-r -s --headless-rendering -v 3 {world}"
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"),
                                                   "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())
    spawn = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-world", "earthquake_rubble", "-name", "flipper_snake", "-topic", "robot_description",
                   "-x", LaunchConfiguration("x").perform(context),
                   "-y", LaunchConfiguration("y").perform(context),
                   "-z", "0.012",
                   "-Y", LaunchConfiguration("yaw").perform(context)])
    return [gz, spawn]


def generate_launch_description():
    pkg = get_package_share_directory("snake_rescue_sim")
    urdf = os.path.join(pkg, "urdf", "flipper_snake.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", urdf]), value_type=str)
    sim_time = {"use_sim_time": True}
    gait_yaml = os.path.join(pkg, "config", "gait.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(pkg, "worlds", "earthquake_rubble.sdf")),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI (false = headless server)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("explore", default_value="false",
                              description="drive autonomously toward free space when no /cmd_vel"),
        DeclareLaunchArgument("slam", default_value="false", description="run slam_toolbox on /snake/scan"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),

        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(pkg)),

        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}, sim_time]),
        OpaqueFunction(function=gz_and_spawn),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(pkg, "config", "ros_gz_bridge.yaml")}, sim_time]),

        Node(package="snake_rescue_sim", executable="gait_controller", output="screen",
             parameters=[gait_yaml, sim_time, {"explore": ParameterValue(LaunchConfiguration("explore"),
                                                                        value_type=bool)}]),
        Node(package="snake_rescue_sim", executable="proximity_node", parameters=[sim_time]),
        Node(package="snake_rescue_sim", executable="env_sensor_sim",
             parameters=[os.path.join(pkg, "config", "victims.yaml"), sim_time]),
        Node(package="snake_rescue_sim", executable="victim_detector", output="screen",
             parameters=[gait_yaml, sim_time]),

        Node(package="slam_toolbox", executable="async_slam_toolbox_node", output="screen",
             parameters=[os.path.join(pkg, "config", "slam_toolbox.yaml"), sim_time],
             condition=IfCondition(LaunchConfiguration("slam"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(pkg, "rviz", "snake.rviz")],
             parameters=[sim_time], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
