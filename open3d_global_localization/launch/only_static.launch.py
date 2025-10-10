from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    return LaunchDescription([
        # --- Static TFs (identity) ---
        # odom -> camera_init
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_init2odom',
            arguments=['0', '0', '0.1',  # x y z
                       '0', '0', '0', '1',  # qx qy qz qw
                       'base_link', 'imu_link'],
            output='screen',
        ),
        # base_link -> imu_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imulink2baselink',
            arguments=['0', '0', '0.05',
                       '0', '0', '0', '1',
                       'imu_link', 'livox_frame'],
            output='screen',
        ),
        Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', "/home/user/ros2_ws/src/fast_lio_ros2/rviz/loc_only.rviz"]
        ),

    ])
