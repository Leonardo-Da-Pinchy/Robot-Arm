from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pinchy_grabber.control import default_profile


def generate_launch_description():
    default=str(default_profile(get_package_share_directory('pinchy_grabber')))
    specs=[('hardware','false',bool),('config_file',default,str),('board_pin','33',int),('pinmux_confirmed','false',bool),('adopt_existing','false',bool),('require_arm_ready','false',bool)]
    return LaunchDescription([*[DeclareLaunchArgument(n,default_value=v) for n,v,_ in specs],
        Node(package='pinchy_grabber',executable='grabber_server',output='screen',parameters=[{n:ParameterValue(LaunchConfiguration(n),value_type=t) for n,_,t in specs}])])
