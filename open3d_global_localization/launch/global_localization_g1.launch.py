from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = 'open3d_global_localization'
    pkg_share = get_package_share_directory(pkg)

    cfg_path = os.path.join(pkg_share, 'config', 'loc_param_g1.yaml')

    return LaunchDescription([
        # --- Static TFs (identity) ---
        # odom -> camera_init
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_init2odom',
            arguments=['0', '0', '0',  # x y z
                       '0', '0', '0', '1',  # qx qy qz qw
                       'odom', 'camera_init'],
            output='screen',
        ),
        # base_link -> imu_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imulink2baselink',
            arguments=['0', '0', '0',
                       '0', '0', '0', '1',
                       'base_link', 'imu_link'],
            output='screen',
        ),
        # motion_link -> base_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_center_broadcaster',
            arguments=['0', '0', '0',
                       '0', '0', '0', '1',
                       'motion_link', 'base_link'],
            output='screen',
        ),
        # MIG Added to connect everything body -> motion_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_center_broadcaster',
            arguments=['0', '0', '0',
                       '0', '0', '0', '1',
                       'body', 'motion_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_center_broadcaster',
            arguments=['0', '0', '0',
                       '0', '0', '0', '1',
                       'imu_link', 'livox_frame'],
            output='screen',
        ),

        # --- Global localization node ---
        Node(
            package=pkg,
            executable='global_localization_node',
            name='open3d_global_localization',
            parameters=[
                cfg_path,
                # keep explicit here for clarity; also present in YAML
                {'use_sim_time': True},
            ],
            output='screen',
        ),
    ])
