from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetRemap


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace').perform(context)
    if namespace and not namespace.startswith('/'):
        namespace = '/' + namespace
    params_file = LaunchConfiguration('params_file').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')

    nav2_launch = PathJoinSubstitution([
        get_package_share_directory('turtlebot4_navigation'),
        'launch',
        'nav2.launch.py',
    ])

    return [
        GroupAction([
            # Route velocity_smoother output directly to <ns>/cmd_vel,
            # bypassing collision_monitor which drops cmd_vel over Zenoh.
            SetRemap(namespace + '/cmd_vel_smoothed', namespace + '/cmd_vel'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments=[
                    ('namespace', namespace),
                    ('params_file', params_file),
                    ('use_sim_time', use_sim_time),
                ],
            ),
        ])
    ]


def generate_launch_description():
    default_params = str(Path(__file__).resolve().parent.parent / 'config' / 'nav2_robot3.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot3'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
