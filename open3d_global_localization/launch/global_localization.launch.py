from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('open3d_global_localization')
    cfg = os.path.join(pkg_share, 'config', 'global_localization.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('path_map', default_value='/tmp/test_map.ply'),
        DeclareLaunchArgument('initialpose', default_value='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'),
        Node(
            package='open3d_global_localization',
            executable='global_localization_node',
            name='open3d_global_localization',
            parameters=[
                cfg,
                {'path_map': LaunchConfiguration('path_map')},
                # If you want to pass initialpose via launch arg, also add:
                # {'initialpose': LaunchConfiguration('initialpose')}
            ],
        ),
    ])
