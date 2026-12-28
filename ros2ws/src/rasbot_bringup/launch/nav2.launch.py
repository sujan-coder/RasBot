import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    bringup_dir = get_package_share_directory('rasbot_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')

    mode = LaunchConfiguration('mode')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    default_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='slam',
            description='Navigation mode: "slam" (expects SLAM Toolbox) or "localization" (launches map_server + AMCL)',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Path to map YAML file (required when mode:=localization)',
        ),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('autostart', default_value='true'),

        # Optional AMCL + map_server when navigating on a pre-saved map
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_dir, 'launch', 'localization_launch.py')
            ),
            launch_arguments={
                'map': map_yaml,
                'use_sim_time': 'false',
                'autostart': autostart,
                'params_file': params_file,
            }.items(),
            condition=IfCondition(PythonExpression(["'", mode, "' == 'localization'"])),
        ),

        # Nav2 planners, controller, velocity smoother, collision monitor, BT navigator
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_dir, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'false',
                'autostart': autostart,
                'params_file': params_file,
            }.items(),
        ),
    ])
