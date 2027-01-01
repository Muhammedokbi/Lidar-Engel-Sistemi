from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'nav2_dry_run'

setup(
    name=package_name,
    version='0.1.0',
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
    maintainer='yapaygaca',
    maintainer_email='user@example.com',
    description=(
        'Nav2 dry-run launcher and human-readable command reporter. '
        'No command is published to /cmd_vel.'
    ),
    license='Muhammed Okbi License 1.0',
    entry_points={
        'console_scripts': [
            'command_reporter = nav2_dry_run.command_reporter:main',
            'lio_odom_bridge = nav2_dry_run.lio_odom_bridge:main',
        ],
    },
)
