import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navbot_ros2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mrudu Bhashini CR',
    maintainer_email='mrudhuramraj@gmail.com',
    description='Closed-loop ESP32 + ROS 2 Humble mobile navigation package',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esp32_bridge = navbot_ros2.esp32_bridge_node:main',
            'odom_pid = navbot_ros2.odom_pid_node:main',
        ],
    },
)
