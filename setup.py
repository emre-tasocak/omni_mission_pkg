from setuptools import setup
import os
from glob import glob

package_name = 'omni_mission_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Emre Taşocak',
    maintainer_email='tasocak131@gmail.com',
    description='3-tekerli omni robot gelişmiş görev paketi',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lidar_analyzer    = omni_mission_pkg.lidar_analyzer:main',
            'quintic_planner   = omni_mission_pkg.quintic_planner:main',
            'mission_manager   = omni_mission_pkg.mission_manager:main',
            'simple_mission    = omni_mission_pkg.simple_mission:main',
        ],
    },
)
