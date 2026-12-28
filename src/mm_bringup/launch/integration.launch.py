"""Integrated mobile-manipulator bringup.

Currently starts Gazebo (chassis + arm + RGB-D camera), Nav2 and the observe pose
server. The remaining components stay as TODO until they are verified together in
simulation. MoveIt2 is started separately; without it the observe pose server is up
but every pose request fails.

  Mac UTM VM : ros2 launch mm_bringup integration.launch.py software_gl:=true headless:=true rviz_gpu:=true
  WSL2       : ros2 launch mm_bringup integration.launch.py software_gl:=true

standalone:=false is fixed, so the chassis does not move without the state machine.
Other options (world, software_gl, headless, rviz, rviz_gpu, map, ...) are passed on as they are.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Return the integrated bringup launch description."""
    # The RGB-D camera only works with ogre2 (gray image, inf depth with ogre).
    # sim.launch.py keeps ogre as its own default, so ogre2 is passed from here.
    render_engine = DeclareLaunchArgument(
        'render_engine', default_value='ogre2',
        description='ogre2 is required for the RGB-D camera')

    # nav2.launch.py already includes mm_description sim.launch.py.
    # Do not include sim.launch.py here as well, or Gazebo starts twice.
    sim_and_nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mm_navigation'), 'launch', 'nav2.launch.py')),
        launch_arguments={
            'standalone': 'false',
            'render_engine': LaunchConfiguration('render_engine'),
        }.items(),
    )

    # /arm/observe_pose action server. It rejects every goal unless execute and
    # use_sim_time are true. No name= here: the process holds two nodes and a
    # name remap would give both the same name.
    observe_pose = Node(
        package='mm_grasp', executable='observe_pose_server',
        parameters=[{'use_sim_time': True, 'execute': True}],
        output='screen')

    # TODO: MoveIt2         -- dofbot_moveit_config gazebo_moveit.launch.py
    # TODO: YOLO detector   -- mm_perception detector.launch.py
    # TODO: base alignment  -- visual_servoing align_node (use_sim_time:=true)
    # TODO: state machine   -- mm_task_manager task_manager.launch.py
    # TODO: grasping        -- /grasp/execute action server is not implemented yet

    return LaunchDescription([render_engine, sim_and_nav2, observe_pose])
