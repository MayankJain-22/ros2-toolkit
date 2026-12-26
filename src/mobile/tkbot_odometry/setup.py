from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tkbot_odometry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mayank Jain',
    maintainer_email='mayank.jain.professional@gmail.com',
    description='Wheel odometry, sensor noise, EKF fusion, and wall follower for tkbot.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_odom = tkbot_odometry.wheel_odom:main',
            'sensor_noise = tkbot_odometry.sensor_noise:main',
            'wall_follower = tkbot_odometry.wall_follower:main',
        ],
    },
)
