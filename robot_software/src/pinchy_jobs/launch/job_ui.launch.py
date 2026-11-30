from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('hardware',default_value='false'),
        Node(package='pinchy_jobs',executable='job_panel',output='screen',parameters=[{'hardware':ParameterValue(LaunchConfiguration('hardware'),value_type=bool)}])])
