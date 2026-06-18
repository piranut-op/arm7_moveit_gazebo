"""Thesis Result 1 — MoveIt2 simulation + automated screenshot capture.

Brings up the MoveIt stack (move_group + ros2_control fake hardware + RViz with a
trail-enabled config) and, after a delay, runs the capture node that plans home->bend,
executes it, and screenshots start / planned-path / goal / flagged states.

    ros2 launch arm_moveit_config capture_moveit.launch.py
    ros2 launch arm_moveit_config capture_moveit.launch.py capture:=false   # stack only

Maximize the RViz window once it appears for the cleanest figures.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def launch_setup(context, *args, **kwargs):
    do_capture = LaunchConfiguration("capture").perform(context).lower() == "true"
    delay = float(LaunchConfiguration("delay").perform(context))

    moveit_config = (
        MoveItConfigsBuilder("arm_bot", package_name="arm_moveit_config")
        .robot_description(file_path="config/arm_bot.urdf.xacro")
        .robot_description_semantic(file_path="config/arm_bot.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
        arguments=["--ros-args", "--log-level", "info"],
    )

    rviz_path = os.path.join(
        get_package_share_directory("arm_moveit_config"), "config", "thesis_capture.rviz"
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory("arm_moveit_config"), "config", "ros2_controllers.yaml"
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "-c", "/controller_manager"],
        output="screen",
    )

    nodes = [
        rviz_node,
        robot_state_publisher,
        move_group_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
    ]

    if do_capture:
        capture_node = Node(
            package="arm_moveit_config",
            executable="capture_moveit_shots",
            name="capture_moveit_shots",
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.planning_pipelines,
                moveit_config.joint_limits,
                {"settle": 3.0},
            ],
        )
        nodes.append(TimerAction(period=delay, actions=[capture_node]))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "capture", default_value="true",
            description="Run the screenshot capture node (false = stack only)."),
        DeclareLaunchArgument(
            "delay", default_value="10.0",
            description="Seconds before the capture node starts (lets RViz/MoveIt come up)."),
        OpaqueFunction(function=launch_setup),
    ])
