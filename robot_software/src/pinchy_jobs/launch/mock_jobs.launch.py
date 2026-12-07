from pinchy_perception.paths import default_layout
"""Full mock control + the same job/planning/grabber application used physically."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package=lambda n:Path(get_package_share_directory(n))
    return LaunchDescription([
        DeclareLaunchArgument('force_sensor',default_value='true'),
        DeclareLaunchArgument('platform_tracking',default_value='false'),
        DeclareLaunchArgument('platform_layout',default_value=str(default_layout())),
        DeclareLaunchArgument('camera_serial',default_value=''),
        DeclareLaunchArgument('camera_view',default_value='true'),

        DeclareLaunchArgument('rviz',default_value='true'),DeclareLaunchArgument('job_panel',default_value='true'),
        DeclareLaunchArgument('calibration',default_value=''),
        DeclareLaunchArgument('grabber',default_value='true'),DeclareLaunchArgument('grabber_config',default_value=''),
        DeclareLaunchArgument('scene',default_value=str(package('pinchy_moveit_config')/'config/scene.yaml')),
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package('pinchy_bringup')/'launch/mock_control.launch.py')),
            launch_arguments={'rviz':'false','sliders':'false','calibration':LaunchConfiguration('calibration')}.items())]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package('pinchy_jobs')/'launch/jobs.launch.py')),
            launch_arguments={'hardware':'false',**{n:LaunchConfiguration(n) for n in ('force_sensor','rviz','job_panel','grabber','grabber_config','scene','platform_tracking','platform_layout','camera_serial','camera_view')}}.items())])
