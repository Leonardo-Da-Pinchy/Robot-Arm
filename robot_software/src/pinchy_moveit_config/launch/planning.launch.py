"""Planning/application layer only; attaches to existing bringup without owning motors."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def grabber_setup(context):
    if LaunchConfiguration('grabber').perform(context).lower()!='true':return []
    hardware=LaunchConfiguration('hardware').perform(context).lower()=='true'
    package=Path(get_package_share_directory('pinchy_grabber'))
    requested=LaunchConfiguration('grabber_config').perform(context)
    if not requested:
        from pinchy_grabber.control import default_profile
        requested=str(default_profile(package) if hardware else package/'config/mock_demo.json')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(package/'launch/grabber.launch.py')),
        launch_arguments={'hardware':LaunchConfiguration('hardware'),'config_file':requested,
            'pinmux_confirmed':LaunchConfiguration('grabber_pinmux_confirmed'),
            'adopt_existing':LaunchConfiguration('grabber_adopt_existing'),
            'require_arm_ready':LaunchConfiguration('hardware')}.items())]


def generate_launch_description():
    hardware=ParameterValue(LaunchConfiguration('hardware'),value_type=bool)
    rviz=ParameterValue(LaunchConfiguration('rviz'),value_type=bool)
    scene=Path(get_package_share_directory('pinchy_moveit_config'))/'config/scene.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('hardware',default_value='false'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('panel',default_value='true'),
        DeclareLaunchArgument('scene',default_value=str(scene)),
        DeclareLaunchArgument('grabber',default_value='false',description='Start the shared auxiliary server; complete physical entry points enable this'),
        DeclareLaunchArgument('grabber_config',default_value=''),
        DeclareLaunchArgument('grabber_pinmux_confirmed',default_value='false'),
        DeclareLaunchArgument('grabber_adopt_existing',default_value='false'),
        OpaqueFunction(function=grabber_setup),
        Node(package='pinchy_moveit_config',executable='planning_stack.py',
             parameters=[{'hardware':hardware,'rviz':rviz}],output='screen'),
        Node(package='pinchy_motion',executable='motion_server',
             parameters=[{'hardware':hardware,'scene_file':LaunchConfiguration('scene')}],output='screen'),
        Node(package='pinchy_motion',executable='pose_panel',parameters=[{'hardware':hardware}],
             condition=IfCondition(LaunchConfiguration('panel')),output='screen')])
