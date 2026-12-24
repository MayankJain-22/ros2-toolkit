from glob import glob

import os

from setuptools import find_packages, setup

package_name = 'node_zoo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mayank',
    maintainer_email='145186228+MayankJain-22@users.noreply.github.com',
    description='ROS 2 demonstration nodes for publishers, subscribers and actions',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sensor_sim = node_zoo.sensor_sim:main',
            'monitor = node_zoo.monitor:main',
            'countdown_server = node_zoo.countdown_server:main',
            'countdown_client = node_zoo.countdown_client:main',
        ],
    },
)
