from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('open3d_global_localization')
    params = os.path.join(pkg, 'config', 'global_localization.yaml')
    return LaunchDescription([
        Node(
            package='open3d_global_localization',
            executable='global_localization_node',
            name='open3d_global_localization',
            output='screen',
            parameters=[params]
        )
    ])
