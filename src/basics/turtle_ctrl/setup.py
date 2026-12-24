from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'turtle_ctrl'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mayank',
    maintainer_email='mayank@todo.todo',
    description='Turtlesim PID and path-tracking controllers',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go_to_goal = turtle_ctrl.go_to_goal:main',
            'plant_lag = turtle_ctrl.plant_lag:main',
            'pure_pursuit_node = turtle_ctrl.pure_pursuit_node:main',
            'trial_logger = turtle_ctrl.trial_logger:main',
            'waypoint_follower = turtle_ctrl.waypoint_follower:main',
        ],
    },
)
