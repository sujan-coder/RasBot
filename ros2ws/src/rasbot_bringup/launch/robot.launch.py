import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_dir = get_package_share_directory('rasbot_bringup')
    rplidar_dir = get_package_share_directory('rplidar_ros')

    use_camera = LaunchConfiguration('use_camera')
    use_foxglove = LaunchConfiguration('use_foxglove')
    use_lidar = LaunchConfiguration('use_lidar')
    use_ekf = LaunchConfiguration('use_ekf')
    serial_port = LaunchConfiguration('serial_port')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    camera_width = LaunchConfiguration('camera_width')
    camera_height = LaunchConfiguration('camera_height')
    camera_format = LaunchConfiguration('camera_format')

    xacro_file = os.path.join(bringup_dir, 'urdf', 'rasbot.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' lidar_yaw:=', lidar_yaw]),
        value_type=str,
    )
    rasbot_params = os.path.join(bringup_dir, 'config', 'rasbot_params.yaml')
    ekf_params = os.path.join(bringup_dir, 'config', 'ekf.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_foxglove', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_width', default_value='640'),
        DeclareLaunchArgument('camera_height', default_value='480'),
        DeclareLaunchArgument('camera_format', default_value='BGR888'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),

        # Bridge publishes odom->base_footprint TF directly when EKF is disabled
        Node(
            package='rasbot_bridge',
            executable='uart_bridge',
            name='rasbot_uart_bridge',
            output='screen',
            parameters=[rasbot_params, {'port': serial_port, 'publish_odom_tf': True}],
            condition=UnlessCondition(use_ekf),
        ),

        # When EKF is enabled, let ekf_filter_node own the odom->base_footprint TF
        Node(
            package='rasbot_bridge',
            executable='uart_bridge',
            name='rasbot_uart_bridge',
            output='screen',
            parameters=[rasbot_params, {'port': serial_port, 'publish_odom_tf': False}],
            condition=IfCondition(use_ekf),
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params],
            remappings=[('odometry/filtered', '/odometry/filtered')],
            condition=IfCondition(use_ekf),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rplidar_dir, 'launch', 'rplidar_c1_launch.py')
            ),
            launch_arguments={
                'serial_port': lidar_port,
                'frame_id': 'laser',
            }.items(),
            condition=IfCondition(use_lidar),
        ),

        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            output='screen',
            parameters=[{
                'width': ParameterValue(camera_width, value_type=int),
                'height': ParameterValue(camera_height, value_type=int),
                'format': camera_format,
                'frame_id': 'camera_optical_frame',
            }],
            condition=IfCondition(use_camera),
        ),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'send_buffer_limit': 10000000,
                'ignore_unresponsive_param_nodes': True,
                # Omit parameter polling to keep logs quiet and reduce RPi 4 CPU/DDS load
                'capabilities': ['clientPublish', 'services', 'connectionGraph', 'assets'],
            }],
            condition=IfCondition(use_foxglove),
        ),
    ])
