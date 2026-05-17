from setuptools import find_packages, setup

package_name = 'atr_moveit_basic'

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
    maintainer='hoonywiz',
    maintainer_email='hoonywiz@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'open_maniplator_x_custom_teleop = atr_moveit_basic.open_maniplator_x_custom_teleop:main',
            'open_maniplator_x_joy_teleop = atr_moveit_basic.open_maniplator_x_joy_teleop:main',
            'open_maniplator_x_test_moveit = atr_moveit_basic.open_maniplator_x_test_moveit:main',
            'open_maniplator_x_end_effector_pose = atr_moveit_basic.open_maniplator_x_end_effector_pose:main'
        ],
    },
)
