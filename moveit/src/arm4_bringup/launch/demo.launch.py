import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from arm4_bringup.lifecycle import Lifecycle


def mock_nodes(move_group_env=None):
    description = Path(get_package_share_directory("arm4_description"))
    moveit = Path(get_package_share_directory("arm4_moveit_config")) / "config"
    bringup = Path(get_package_share_directory("arm4_bringup"))

    def load(name):
        return yaml.safe_load((moveit / name).read_text())

    robot = {"robot_description": (description / "urdf/arm4.urdf").read_text()}
    publisher = Node(package="robot_state_publisher", executable="robot_state_publisher",
                     parameters=[robot], output="screen")
    control = Node(package="controller_manager", executable="ros2_control_node",
                   parameters=[str(bringup / "config/ros2_controllers.yaml")],
                   remappings=[("~/robot_description", "/robot_description")], output="screen")
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      additional_env=move_group_env, parameters=[
        robot,
        {"robot_description_semantic": (moveit / "arm4.srdf").read_text(),
         "robot_description_kinematics": load("kinematics.yaml"),
         "robot_description_planning": load("joint_limits.yaml"),
         "planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl",
         "ompl": load("ompl_planning.yaml"), "allow_trajectory_execution": True,
         "trajectory_execution.execution_duration_monitoring": False,
         "trajectory_execution.allowed_start_tolerance": 0.01},
        load("moveit_controllers.yaml"),
    ])
    return publisher, control, move_group


def mock_cycle(output_dir, trials, bringup_timeout):
    demo = None if trials == 0 else Node(
        package="arm4_bringup", executable="pick_place_demo.py", output="screen",
        parameters=[{"output_dir": ParameterValue(output_dir, value_type=str),
                     "trials": ParameterValue(trials, value_type=int)}])
    spawner = Node(package="controller_manager", executable="spawner", output="screen",
                   arguments=["joint_state_broadcaster", "arm_controller", "--activate-as-group",
                              "--controller-manager-timeout", bringup_timeout,
                              "--service-call-timeout", bringup_timeout])

    shim = Path(get_package_prefix("arm4_bringup")) / "lib/arm4_bringup/libkeep_controller_plugin_mapped.so"
    if not shim.is_file():
        raise FileNotFoundError(shim)
    preload = " ".join(filter(None, (str(shim), os.environ.get("LD_PRELOAD"))))
    publisher, control, move_group = mock_nodes({"LD_PRELOAD": preload})
    components = dict(move_group=move_group, controller_manager=control, robot_state_publisher=publisher,
                      spawner=spawner)
    if demo is not None:
        components["demo"] = demo
    lifecycle = Lifecycle(components, Path(output_dir), trials)
    return lifecycle.actions() + [publisher, control, move_group, spawner], lifecycle


def generate_launch_description():
    def configure(context):
        output = LaunchConfiguration("output_dir").perform(context)
        trials = int(LaunchConfiguration("trials").perform(context))
        timeout = LaunchConfiguration("bringup_timeout").perform(context)
        return mock_cycle(output, trials, timeout)[0]

    return LaunchDescription([
        DeclareLaunchArgument("output_dir", default_value="results/live"),
        DeclareLaunchArgument("trials", default_value="1"),
        DeclareLaunchArgument("bringup_timeout", default_value="20"),
        OpaqueFunction(function=configure),
    ])
