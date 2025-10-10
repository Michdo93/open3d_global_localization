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
                       'base_link', 'livox_frame'],
            output='screen',
        ),


    ])
