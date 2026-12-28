import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'rasbot_bringup'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rasbot',
    maintainer_email='sujangowda28@gmail.com',
    description='URDF, EKF, SLAM Toolbox, Nav2, RViz, diagnostics, and bringup launch files for RasBot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'health_check = rasbot_bringup.health_check:main',
        ],
    },
)
