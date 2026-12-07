from pinchy_perception.paths import default_layout
"""Complete job application attached to an existing control stack; one planner/PWM owner."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config=Path(get_package_share_directory('pinchy_moveit_config'))
    names=('force_sensor','hardware','rviz','grabber','grabber_config','grabber_pinmux_confirmed','grabber_adopt_existing','scene','platform_tracking','platform_layout','camera_serial','camera_view')
    perception=Path(get_package_share_directory('pinchy_perception'))
    defaults=dict(force_sensor='true',camera_view='true',platform_tracking='false',platform_layout=str(default_layout()),camera_serial='',hardware='false',rviz='true',job_panel='true',grabber='true',grabber_config='',grabber_pinmux_confirmed='false',grabber_adopt_existing='false',scene=str(config/'config/scene.yaml'))
    return LaunchDescription([
        *[DeclareLaunchArgument(name,default_value=value) for name,value in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(config/'launch/planning.launch.py')),
            launch_arguments={**{name:LaunchConfiguration(name) for name in names},'panel':'false'}.items()),
        Node(package='pinchy_jobs',executable='job_panel',output='screen',condition=IfCondition(LaunchConfiguration('job_panel')),
             parameters=[{'hardware':ParameterValue(LaunchConfiguration('hardware'),value_type=bool)}])])
