from setuptools import find_packages, setup

package_name = 'rasbot_bridge'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rasbot',
    maintainer_email='sujangowda28@gmail.com',
    description='ROS 2 UART bridge for RasBot ESP32-C3 motor control, IMU, battery, odometry, E-stop, and diagnostics',
    license='MIT',
    entry_points={
        'console_scripts': [
            'uart_bridge = rasbot_bridge.uart_bridge_node:main',
        ],
    },
)
