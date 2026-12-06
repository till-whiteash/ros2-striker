"""Run the whole striker: simulator, ball detector and behaviour tree."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('striker_bringup'), 'config', 'striker.yaml')
    record_dir = LaunchConfiguration('record_dir')
    detector = LaunchConfiguration('detector')
    return LaunchDescription([
        DeclareLaunchArgument('record_dir', default_value='',
                              description='Save top-down frames here (empty = off)'),
        DeclareLaunchArgument('detector', default_value='hsv', description='hsv or yolo'),
        Node(package='striker_sim', executable='field_sim', name='field_sim',
             parameters=[params, {'record_dir': record_dir}], output='screen'),
        Node(package='striker_vision', executable='ball_detector', name='ball_detector',
             parameters=[params, {'detector': detector}], output='screen'),
        Node(package='striker_brain', executable='striker_brain', name='striker_brain',
             parameters=[params], output='screen'),
    ])
