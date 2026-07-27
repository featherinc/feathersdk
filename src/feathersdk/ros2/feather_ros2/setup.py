from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'feather_ros2'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Feather',
    description='ROS 2 wrapper for the Feather humanoid robot SDK.',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'feather_robot_node = feather_ros2.robot_node:main',
        ],
    },
)
