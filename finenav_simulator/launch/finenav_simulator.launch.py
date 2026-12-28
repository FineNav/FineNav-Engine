#  Copyright (c) 2025-2026.
#  IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
#  All rights reserved.

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _as_launch_string(value):
    if isinstance(value, bool):
        return str(value).lower()
    return str(value)


def generate_launch_description():
    sim_dir = get_package_share_directory('finenav_simulator')
    launch_config_path = os.path.join(sim_dir, 'config', 'sim_launch.yaml')
    with open(launch_config_path, encoding='utf-8') as config_file:
        launch_config = yaml.safe_load(config_file) or {}

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value=_as_launch_string(launch_config.get('use_sim_time', True)),
        description='Use simulation (Gazebo) clock if true'
    )

    declare_world_name = DeclareLaunchArgument(
        'world_name',
        default_value=_as_launch_string(
            launch_config.get('world_name', 'flat_small_scale_maze.world')
        ),
        description='World file name under finenav_simulator/resource/worlds'
    )

    declare_enable_rviz = DeclareLaunchArgument(
        'enable_rviz',
        default_value=_as_launch_string(launch_config.get('enable_rviz', False)),
        description='Launch RViz2 with a pre-configured layout'
    )

    rviz_config_path = os.path.join(sim_dir, 'rviz', 'finenav.rviz')
    rviz_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config_path],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
                condition=IfCondition(LaunchConfiguration('enable_rviz')),
            )
        ],
    )

    # Gazebo world with embedded robot, bridge, and publisher nodes
    gazebo_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'simulation', 'gazebo_world.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'world_name': LaunchConfiguration('world_name'),
        }.items()
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_world_name)
    ld.add_action(declare_enable_rviz)
    ld.add_action(gazebo_world)
    ld.add_action(rviz_node)

    return ld
