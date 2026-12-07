from pinchy_perception.paths import default_layout
"""Complete mock planning workflow; never opens a serial port."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup=Path(get_package_share_directory('pinchy_bringup'))
    config=Path(get_package_share_directory('pinchy_moveit_config'))
    return LaunchDescription([
        DeclareLaunchArgument('force_sensor',default_value='true'),
        DeclareLaunchArgument('platform_tracking',default_value='false'),
        DeclareLaunchArgument('platform_layout',default_value=str(default_layout())),
        DeclareLaunchArgument('camera_serial',default_value=''),
        DeclareLaunchArgument('camera_view',default_value='true'),

        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('panel',default_value='true'),
        DeclareLaunchArgument('calibration',default_value=''),
        DeclareLaunchArgument('scene',default_value=str(config/'config/scene.yaml')),
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/mock_control.launch.py')),
            launch_arguments={'rviz':'false','sliders':'false','calibration':LaunchConfiguration('calibration')}.items())]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(config/'launch/planning.launch.py')),
            launch_arguments={'hardware':'false','rviz':LaunchConfiguration('rviz'),
                              'panel':LaunchConfiguration('panel'),'scene':LaunchConfiguration('scene'),**{n:LaunchConfiguration(n) for n in ('force_sensor','platform_tracking','platform_layout','camera_serial','camera_view')}}.items())])
