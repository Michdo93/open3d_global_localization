from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ros2_laser_scan_matcher',
            executable='laser_scan_matcher',
            name='laser_scan_matcher',
            output='screen',
            parameters=['/home/user/ros2_ws/src/open3d_global_localization/open3d_global_localization/config/matcher_params.yaml'],
            remappings=[
                ('scan', '/bob_scan')  # change if your laser topic is different
            ],
        ),
    ])
