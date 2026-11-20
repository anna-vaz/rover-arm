"""Gazebo (earth world) + the rover arm + ros2_control controllers.
    ros2 launch rover_arm_gz sim.launch.py                 # with the Gazebo window
    ros2 launch rover_arm_gz sim.launch.py headless:=true  # server only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("rover_arm_gz")
    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    world = os.path.join(pkg, "worlds", "earth.sdf")
    headless = LaunchConfiguration("headless")
    desc = ParameterValue(Command(["xacro ", os.path.join(pkg, "urdf", "rover_arm.urdf.xacro")]), value_type=str)

    gz_gui = IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                      launch_arguments={"gz_args": f"-r -v 2 {world}", "on_exit_shutdown": "true"}.items(),
                                      condition=UnlessCondition(headless))
    gz_srv = IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                      launch_arguments={"gz_args": f"-s -r -v 2 {world}", "on_exit_shutdown": "true"}.items(),
                                      condition=IfCondition(headless))
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": desc, "use_sim_time": True}], output="screen")
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "rover_arm", "-x", "0", "-y", "0", "-z", "0"])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster", "--controller-manager-timeout", "120"])
    jtc = Node(package="controller_manager", executable="spawner",
               arguments=["joint_trajectory_controller", "--controller-manager-timeout", "120"])
    return LaunchDescription([DeclareLaunchArgument("headless", default_value="false"),
                              gz_gui, gz_srv, rsp, spawn, bridge, jsb, jtc])
