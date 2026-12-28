import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory('rasbot_bringup')
    slam_dir = get_package_share_directory('slam_toolbox')

    use_camera = LaunchConfiguration('use_camera')
    use_foxglove = LaunchConfiguration('use_foxglove')
    use_ekf = LaunchConfiguration('use_ekf')
    serial_port = LaunchConfiguration('serial_port')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    slam_params = LaunchConfiguration('slam_params_file')
    default_slam_params = os.path.join(
        bringup_dir, 'config', 'slam_toolbox_online_async.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_foxglove', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'robot.launch.py')
            ),
            launch_arguments={
                'use_camera': use_camera,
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
        ),
    ])
