"""Hardware nodes only (motor bus, IMUs, pad) in one component container, intra-process.

    ros2 launch humanoid_controller hardware.launch.py robot_config:=../config/robot/<robot>/robot.yaml

robot_config is the robot yaml of the plain executables; its motor_manager_config_file, sensor_manager_config_file
and joy_handler_config_file name the hardware yaml files (read only). Relative paths resolve against workdir (default:
the directory ros2 launch is started from), as with the plain executables started from build/. Set
motor_config / sensor_config / joy_config to use other files, or to "none" to leave a node out.

Nothing here moves a motor by itself: the motor bus sends zero commands until a controller node publishes.
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _resolve(workdir, path):
    return path if os.path.isabs(path) else os.path.normpath(os.path.join(workdir, path))


def _setup(context):
    workdir = LaunchConfiguration("workdir").perform(context) or os.getcwd()
    robot_config = LaunchConfiguration("robot_config").perform(context)
    files = {"motor": "", "sensor": "", "joy": ""}
    if robot_config:
        with open(_resolve(workdir, robot_config), encoding="utf-8") as f:
            robot = yaml.safe_load(f)
        files = {
            "motor": robot.get("motor_manager_config_file", ""),
            "sensor": robot.get("sensor_manager_config_file", ""),
            "joy": robot.get("joy_handler_config_file", ""),
        }
    for key in files:
        override = LaunchConfiguration(key + "_config").perform(context)
        if override:
            files[key] = "" if override == "none" else override

    intra = {"use_intra_process_comms": True}
    nodes = []
    if files["motor"]:
        nodes.append(ComposableNode(package="humanoid_controller", plugin="humanoid_controller::MotorBusNode",
                                    name="motor_bus", parameters=[{"config_file": _resolve(workdir, files["motor"])}],
                                    extra_arguments=[intra]))
    if files["sensor"]:
        nodes.append(ComposableNode(package="humanoid_controller", plugin="humanoid_controller::ImuNode",
                                    name="imu", parameters=[{"config_file": _resolve(workdir, files["sensor"])}],
                                    extra_arguments=[intra]))
    if files["joy"]:
        nodes.append(ComposableNode(package="humanoid_controller", plugin="humanoid_controller::JoyNode",
                                    name="joy", parameters=[{"config_file": _resolve(workdir, files["joy"])}],
                                    extra_arguments=[intra]))
    return [ComposableNodeContainer(name="hardware_container", namespace="", package="rclcpp_components",
                                    executable="component_container_mt", composable_node_descriptions=nodes,
                                    output="screen", cwd=workdir)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("workdir", default_value="", description="base of relative paths (default: cwd)"),
        DeclareLaunchArgument("robot_config", default_value="", description="robot yaml naming the hardware files"),
        DeclareLaunchArgument("motor_config", default_value="", description="motor yaml, or none"),
        DeclareLaunchArgument("sensor_config", default_value="", description="sensor yaml, or none"),
        DeclareLaunchArgument("joy_config", default_value="", description="pad yaml, or none"),
        OpaqueFunction(function=_setup),
    ])
