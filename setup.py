from setuptools import find_packages, setup

package_name = 'diff_drive_kinematics'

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
    maintainer='mao',
    maintainer_email='s25c1024jb@chibatech.ac.jp',
    description='TODO: Package description',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
         'diff_drive_kinematics = diff_drive_kinematics.diff_drive_node:main',
        ],
    },
)
