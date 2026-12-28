#!/usr/bin/env python3
"""
Wrapper launch slam_toolbox che do LOCALIZATION cho tung TurtleBot 4 (/robot1../robot5).
Chay hoan toan tren laptop, thay the AMCL khi muon thu Scan-Matching truc tiep tren ban do .posegraph.

Vi du:
  ros2 launch $HOME/New_Era/ROS2-Learning/scripts/slam_localize.launch.py \
    namespace:=/robot2 map_file_name:=$HOME/New_Era/ROS2-Learning/maps/kltn_arena_boxes
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace, SetRemap
from nav2_common.launch import RewrittenYaml


def launch_setup(context, *args, **kwargs):
    ns_str = LaunchConfiguration('namespace').perform(context).strip()
    if ns_str and not ns_str.startswith('/'):
        ns_str = '/' + ns_str
    map_file = LaunchConfiguration('map_file_name').perform(context).strip()
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time')

    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    loc_launch = PathJoinSubstitution([pkg_slam_toolbox, 'launch', 'localization_launch.py'])

    rewrites = {
        'scan_topic': (ns_str + '/scan') if ns_str else '/scan',
    }
    if map_file:
        rewrites['map_file_name'] = map_file

    rewritten_params = RewrittenYaml(
        source_file=params_file,
        root_key=ns_str,
        param_rewrites=rewrites,
        convert_types=True,
    )

    actions = [PushRosNamespace(ns_str)] if ns_str else []
    if ns_str:
        actions.extend([
            SetRemap('/tf', ns_str + '/tf'),
            SetRemap('/tf_static', ns_str + '/tf_static'),
            SetRemap('/map', ns_str + '/map'),
        ])
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments=[
                ('use_sim_time', use_sim_time),
                ('slam_params_file', rewritten_params),
            ],
        )
    )
    return [GroupAction(actions)]


def generate_launch_description():
    default_params = os.path.expanduser('~/New_Era/ROS2-Learning/config/slam_localization_kltn.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot2'),
        DeclareLaunchArgument('map_file_name', default_value='',
                              description='Duong dan file posegraph KHONG kem duoi .posegraph'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
