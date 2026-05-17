from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'open_manipulator_raiyan'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools', 'PyYAML>=5.1'],
    zip_safe=True,
    maintainer='atr-lab',
    maintainer_email='alwinsdon@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'joy_teleop = open_manipulator_raiyan.joy_teleop:main',
            'joint_recorder = open_manipulator_raiyan.joint_keyboard_recorder:main',
            'joint_player = open_manipulator_raiyan.joint_keyboard_player:main',
            'ee_pose_recorder = open_manipulator_raiyan.ee_pose_recorder:main',
            'ee_pose_player = open_manipulator_raiyan.ee_pose_player:main',
            'ee_random_dance = open_manipulator_raiyan.ee_random_dance:main',
            'motion_loop_recorder = open_manipulator_raiyan.motion_loop_recorder:main',
            'motion_loop_player = open_manipulator_raiyan.motion_loop_player:main',
        ],
    },
)
