"""Run the vendored EGO-Planner 3D local planner against the Office simulation."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('sim_robot'), 'config', 'ego_planner.yaml')
    params = LaunchConfiguration('params_file')
    planner = Node(
        package='ego_planner', executable='ego_planner_node', name='ego_planner_node',
        output='screen', parameters=[params],
        remappings=[
            ('odom_world', '/wheel_odom'),
            ('grid_map/odom', '/wheel_odom'),
            ('grid_map/cloud', '/ego/cloud'),
            ('grid_map/occupancy_inflate', '/ego/grid_map/occupancy_inflate'),
            ('planning/bspline', '/ego/planning/bspline'),
            ('planning/data_display', '/ego/planning/data_display'),
            ('goal_point', '/ego/goal_point'),
        ],
    )
    traj = Node(
        package='ego_planner', executable='traj_server', name='ego_traj_server',
        output='screen', parameters=[params],
        remappings=[('planning/bspline', '/ego/planning/bspline')],
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default),
        planner, traj,
    ])
