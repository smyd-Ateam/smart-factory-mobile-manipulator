import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    mm_pkg = get_package_share_directory("mm_description")
    moveit_pkg = get_package_share_directory("dofbot_moveit_config")

    robot_xacro = os.path.join(
        mm_pkg, "urdf", "mm_robot.urdf.xacro"
    )

    config = (
        MoveItConfigsBuilder(
            "mm_robot",
            package_name="dofbot_moveit_config"
        )
        .robot_description(
            file_path=robot_xacro,
            mappings={
                "use_vj": "false",
                "fix_gripper": "false",
            }
        )
        .robot_description_semantic(
            file_path="config/mm_robot.srdf"
        )
        .robot_description_kinematics(
            file_path="config/kinematics.yaml"
        )
        .joint_limits(
            file_path="config/joint_limits.yaml"
        )
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
            moveit_manage_controllers=False
        )
        .planning_pipelines(
            pipelines=["ompl"],
            default_planning_pipeline="ompl"
        )
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            config.to_dict(),
            {"use_sim_time": True},
        ],
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="false"
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=[
            "-d",
            os.path.join(moveit_pkg, "config", "moveit.rviz")
        ],
        parameters=[
            config.robot_description,
            config.robot_description_semantic,
            config.robot_description_kinematics,
            config.planning_pipelines,
            config.joint_limits,
            {"use_sim_time": True},
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    # MoveIt2 Planning Scene 바닥 자동 등록
    floor_request = (
        "{scene: {is_diff: true, world: {collision_objects: [{"
        "id: test_floor, "
        "header: {frame_id: base_footprint}, "
        "pose: {position: {x: 0.0, y: 0.0, z: -0.05}, "
        "orientation: {w: 1.0}}, "
        "primitives: [{type: 1, dimensions: [4.0, 4.0, 0.1]}], "
        "primitive_poses: [{orientation: {w: 1.0}}]"
        "}]}}}"
    )

    floor_register = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/apply_planning_scene',
            'moveit_msgs/srv/ApplyPlanningScene',
            floor_request,
        ],
        output='screen',
    )

    return LaunchDescription([
        rviz_arg,
        move_group,
        TimerAction(
            period=5.0,
            actions=[floor_register],
        ),
        rviz,
    ])
