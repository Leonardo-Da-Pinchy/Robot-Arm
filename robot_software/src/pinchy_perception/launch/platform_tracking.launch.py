from pinchy_perception.paths import default_layout
"""Attach read-only platform perception to the existing shared TF/RViz stack."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default=str(default_layout())
    args=[DeclareLaunchArgument('layout',default_value=default),DeclareLaunchArgument('source',default_value='realsense'),DeclareLaunchArgument('camera_serial',default_value=''),DeclareLaunchArgument('camera_width',default_value='640'),DeclareLaunchArgument('camera_height',default_value='480'),DeclareLaunchArgument('camera_fps',default_value='30'),DeclareLaunchArgument('process_hz',default_value='10.0'),DeclareLaunchArgument('camera_view',default_value='true'),DeclareLaunchArgument('publish_debug_image',default_value=LaunchConfiguration('camera_view'))]
    params={name:LaunchConfiguration(name) for name in ['layout','source','camera_serial']}
    params.update(process_hz=ParameterValue(LaunchConfiguration('process_hz'),value_type=float),publish_debug_image=ParameterValue(LaunchConfiguration('publish_debug_image'),value_type=bool))
    params.update({name:ParameterValue(LaunchConfiguration(name),value_type=int) for name in ('camera_width','camera_height','camera_fps')})
    return LaunchDescription([*args,Node(package='pinchy_perception',executable='platform_tracker',parameters=[params],output='screen'),Node(package='pinchy_perception',executable='camera_view',condition=IfCondition(LaunchConfiguration('camera_view')),output='screen')])
