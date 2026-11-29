from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'lidar_slam_bringup'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='monish',
    maintainer_email='monish@example.com',
    description=(
        'RPLIDAR A1 + RF2O + SLAM Toolbox bringup with automatic '
        'P1-P6 waypoint flags in RViz2'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'map_to_pointcloud = lidar_slam_bringup.map_to_pointcloud:main',
            'lidar_csv_recorder = lidar_slam_bringup.lidar_csv_recorder:main',
            'waypoint_marker = lidar_slam_bringup.waypoint_marker_node:main',
        ],
    },
)
