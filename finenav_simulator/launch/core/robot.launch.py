import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

pkg_share_dir = get_package_share_directory("finenav_simulator")
scripts_dir = os.path.join(pkg_share_dir, "scripts")
if scripts_dir not in sys.path:
    sys.path.insert(0, scripts_dir)

from sdf_launch_utils import (
    generate_robot_sdf,
    generate_robot_urdf_from_sdf,
    normalize_robot_urdf_for_rviz,
)


def _launch_setup(context):
    pkg = get_package_share_directory("finenav_simulator")

    robot_name = "fine_robot"
    sdf_xmacro_path = os.path.join(pkg, "resource", "robot", "model.sdf.xacro")
    lidar_support_mesh_uri = f"model://{robot_name}/meshes/lidar_support_tri_prism.obj"
    bridge_config = os.path.join(pkg, "config", "sim_ros_gz_bridge.yaml")

    robot_xml = generate_robot_sdf(
        sdf_xmacro_path,
        mappings={"lidar_support_mesh_uri": lidar_support_mesh_uri},
    )
    robot_urdf_xml = normalize_robot_urdf_for_rviz(generate_robot_urdf_from_sdf(robot_xml))

    # The one bridge for the whole simulation: /clock plus the robot sensor and
    # control rules.  All ROS topic names in the config file are absolute, so no
    # namespace is needed.
    robot_ign_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_description": robot_urdf_xml,
        }],
    )

    sim_publishers = Node(
        package="finenav_simulator",
        executable="sim_publishers_node",
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # Ground-truth odometry is the only localization source now, so the
            # topic defaults in the helper components (/odom, publish_tf=true)
            # are used as-is and only the explicit switches stay here.
            "path_topic": "/path",
            "max_path_points": 2000,
            "teleop_output_topic": "/cmd_vel",
            "world_name": "default",
            "enable_path_publisher": True,
            # map->odom identity: with ground-truth localization there is no
            # drift to correct, so map is always odom.
            "enable_identity_map_to_odom": True,
        }],
    )

    return [
        robot_ign_bridge,
        robot_state_publisher,
        sim_publishers,
    ]


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation (Gazebo) clock if true",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "world_name",
            default_value="flat_small_scale_maze.world",
            description="World file name under finenav_simulator/resource/worlds",
        )
    )
    ld.add_action(OpaqueFunction(function=_launch_setup))
    return ld
