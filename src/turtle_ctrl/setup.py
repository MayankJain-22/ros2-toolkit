from setuptools import find_packages, setup

package_name = 'turtle_ctrl'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mayank',
    maintainer_email='145186228+MayankJain-22@users.noreply.github.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'go_to_goal = turtle_ctrl.go_to_goal:main',
            'plant_lag = turtle_ctrl.plant_lag:main',
            'trial_logger = turtle_ctrl.trial_logger:main',
        ],
    },
)
