from copy import copy, deepcopy
import math
from xml.etree import ElementTree

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_rsp_launch,
    generate_static_virtual_joint_tfs_launch,
)


def _launch_nodes(context):
    config = (
        MoveItConfigsBuilder("JGarm", package_name="arm_moveit_config")
        .planning_pipelines(
            pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"],
            default_planning_pipeline="ompl",
        )
        .to_moveit_configs()
    )
    robot = ElementTree.fromstring(config.robot_description["robot_description"])
    tcp_xyz = LaunchConfiguration("tcp_xyz").perform(context).split()
    if tcp_xyz:
        if len(tcp_xyz) != 3 or not all(math.isfinite(float(value)) for value in tcp_xyz):
            raise ValueError("tcp_xyz requires three finite Link7 coordinates in metres")
        robot.find("joint[@name='joint_tcp']/origin").set("xyz", " ".join(tcp_xyz))
    # KDL ignores the inertia of the fixed root. Omit it from the planning model.
    base = robot.find("link[@name='base_link']")
    inertia = base.find("inertial")
    if inertia is not None:
        base.remove(inertia)
    ElementTree.SubElement(
        robot.find("joint[@name='joint8']"), "mimic", joint="joint9", multiplier="-1"
    )
    config.robot_description["robot_description"] = ElementTree.tostring(robot, encoding="unicode")

    controllers = config.trajectory_execution["moveit_simple_controller_manager"]
    controllers["Gripper_controller"] = {
        "type": "GripperCommand",
        "action_ns": "gripper_cmd",
        "joints": ["joint9"],
    }

    rviz_config = copy(config)
    rviz_config.robot_description_kinematics = deepcopy(config.robot_description_kinematics)
    rviz_kinematics = rviz_config.robot_description_kinematics["robot_description_kinematics"]
    rviz_kinematics["JGarm"]["max_joint_step_rad"] = 0.20

    return [
        *generate_static_virtual_joint_tfs_launch(config).entities,
        *generate_rsp_launch(config).entities,
        *generate_move_group_launch(config).entities,
        GroupAction(
            actions=generate_moveit_rviz_launch(rviz_config).entities,
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
        DeclareLaunchArgument(
            "tcp_xyz", default_value="",
            description="Optional Link7 xyz of the TCP for this simulation, in metres",
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
