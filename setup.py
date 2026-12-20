# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'diff_drive_kinematics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kaifuchi Mao',
    maintainer_email='s25c1024jb@chibatech.ac.jp',
    description='Wheel speed conversion and odometry for differential drive robots',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'diff_drive_kinematics = diff_drive_kinematics.diff_drive_node:main',
            'wheel_sim = diff_drive_kinematics.wheel_sim:main',
        ],
    },
)
