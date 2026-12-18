"""ARTI-H1: the whole robot in one component container (intra-process).

    cd ~/humanoid_controller/build
    ros2 launch humanoid_controller arti_h1.launch.py
    ros2 launch humanoid_controller arti_h1.launch.py robot_config:=../config/robot/ARTI-H1/robot_olaf.yaml \
        safety_link:=../config/robot/ARTI-H1/safety_link.yaml

Nodes: motor_bus, imu, joy, safety_link (only with a safety link config), arti_h1_controller.
The hardware yaml files come from the robot yaml (motor_manager_config_file, sensor_manager_config_file,
joy_handler_config_file), the safety link config from the safety_link argument or the robot yaml's
safety_link_config_file. Relative paths resolve against workdir (default: the directory ros2 launch is started
from), and the container runs in workdir, so the robot yaml's own relative paths (urdf, onnx, log_file) work as with
the plain executable started from build/. Node parameters: params (config/robot/ARTI-H1/ros2.yaml); single values
can be overridden with the arguments below.

imu_test_only:=true starts only the imu node and the controller (no motor bus, pad or safety link), as --no-homing.
When the controller's loop ends (Ctrl+C, a fall, an error) the whole launch ends.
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


def _bool(text):
    return text.strip().lower() in ("1", "true", "yes", "on")


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    workdir = arg("workdir") or os.getcwd()
    robot_config = _resolve(workdir, arg("robot_config"))
    params_file = _resolve(workdir, arg("params"))
    with open(robot_config, encoding="utf-8") as f:
        robot = yaml.safe_load(f)

    imu_test_only = _bool(arg("imu_test_only"))
    safety_file = arg("safety_link") or robot.get("safety_link_config_file", "") or ""
    if safety_file == "none" or imu_test_only:
        safety_file = ""

    intra = [{"use_intra_process_comms": True}]

    def node(plugin, name, extra):
        return ComposableNode(package="humanoid_controller", plugin="humanoid_controller::" + plugin, name=name,
                              parameters=[params_file, extra], extra_arguments=intra)

    controller = {
        "robot_config_file": robot_config,
        "use_safety_link": bool(safety_file),
        "safety_link_config_file": _resolve(workdir, safety_file) if safety_file else "",
        "imu_test_only": imu_test_only,
    }
    for name in ("model_file", "imu_calibration"):
        if arg(name):
            controller[name] = arg(name)
    for name in ("observe", "no_torque", "blind_imu", "use_ppo_model"):
        if arg(name):
            controller[name] = _bool(arg(name))
    if arg("i3"):
        controller["i3.enable"] = _bool(arg("i3"))

    nodes = [node("ImuNode", "imu", {"config_file": _resolve(workdir, robot["sensor_manager_config_file"])})]
    if not imu_test_only:
        nodes.append(node("MotorBusNode", "motor_bus",
                          {"config_file": _resolve(workdir, robot["motor_manager_config_file"])}))
        nodes.append(node("JoyNode", "joy", {"config_file": _resolve(workdir, robot["joy_handler_config_file"])}))
        if safety_file:
            nodes.append(node("SafetyLinkNode", "safety_link", {"config_file": _resolve(workdir, safety_file)}))
    # last: the controller waits for the hardware nodes' services / topics anyway
    nodes.append(node("ArtiH1ControllerNode", "arti_h1_controller", controller))

    return [ComposableNodeContainer(name="arti_h1_container", namespace="", package="rclcpp_components",
                                    executable="component_container_mt", composable_node_descriptions=nodes,
                                    output="screen", emulate_tty=True, cwd=workdir)]


def generate_launch_description():
    args = [
        ("workdir", "", "base of relative paths and the container's working directory (default: cwd)"),
        ("robot_config", "../config/robot/ARTI-H1/robot_olaf.yaml", "robot yaml"),
        ("params", "../config/robot/ARTI-H1/ros2.yaml", "node parameters"),
        ("safety_link", "", "safety_link.yaml; default robot yaml safety_link_config_file; none = no safety link"),
        ("imu_test_only", "false", "IMU test only (--no-homing)"),
        ("model_file", "", "ONNX policy instead of the robot yaml model_file (--model)"),
        ("use_ppo_model", "", "robot yaml ppo_model_file (--ppo)"),
        ("observe", "", "observation check (--observe)"),
        ("no_torque", "", "legs limp, homing offset report (--no-torque)"),
        ("blind_imu", "", "(--blind-imu)"),
        ("imu_calibration", "", "yaml | on | off"),
        ("i3", "", "autonomous mode available (i3.enable)"),
    ]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args] +
                             [OpaqueFunction(function=_setup)])
