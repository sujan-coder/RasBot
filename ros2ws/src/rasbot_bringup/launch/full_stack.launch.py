import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    bringup_dir = get_package_share_directory('rasbot_bringup')
    slam_dir = get_package_share_directory('slam_toolbox')

    mode = LaunchConfiguration('mode')
    map_yaml = LaunchConfiguration('map')
    use_camera = LaunchConfiguration('use_camera')
    use_foxglove = LaunchConfiguration('use_foxglove')
    use_ekf = LaunchConfiguration('use_ekf')
    serial_port = LaunchConfiguration('serial_port')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    slam_params = os.path.join(bringup_dir, 'config', 'slam_toolbox_online_async.yaml')
    nav2_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='slam',
            description='"slam" for live SLAM + Nav2, or "localization" for saved-map AMCL + Nav2',
        ),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('camera_width', default_value='320'),
        DeclareLaunchArgument('camera_height', default_value='240'),
        DeclareLaunchArgument('use_foxglove', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'robot.launch.py')
            ),
            launch_arguments={
                'use_camera': use_camera,
                'camera_width': LaunchConfiguration('camera_width'),
                'camera_height': LaunchConfiguration('camera_height'),
                'use_foxglove': use_foxglove,
                'use_ekf': use_ekf,
                'serial_port': serial_port,
                'lidar_port': lidar_port,
                'lidar_yaw': lidar_yaw,
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_dir, 'launch', 'online_async_launch.py')
            ),
            launch_arguments={
                'slam_params_file': slam_params,
                'use_sim_time': 'false',
            }.items(),
            condition=IfCondition(PythonExpression(["'", mode, "' == 'slam'"])),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'nav2.launch.py')
            ),
            launch_arguments={
                'mode': mode,
                'map': map_yaml,
                'params_file': nav2_params,
            }.items(),
        ),
    ])
