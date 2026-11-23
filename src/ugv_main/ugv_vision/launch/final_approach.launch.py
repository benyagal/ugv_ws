import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('ugv_vision'), 'config', 'final_approach.yaml')
    return LaunchDescription([
        # yolo runs in the detector container, so 'none' here
        DeclareLaunchArgument('detector', default_value='none', description='apriltag | none'),
        DeclareLaunchArgument('tag_id', default_value='0'),
        DeclareLaunchArgument('params_file', default_value=params),
        Node(package='ugv_vision', executable='apriltag_detector', output='screen',
             condition=LaunchConfigurationEquals('detector', 'apriltag'),
             parameters=[{'tag_id': LaunchConfiguration('tag_id')}]),
        Node(package='ugv_vision', executable='final_approach', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
