from setuptools import find_packages, setup

package_name = 'turtle_joystick_action'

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
    maintainer='rashraf',
    maintainer_email='rashraf@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'action_server = turtle_joystick_action.action_server:main',
            'joystick_controller = turtle_joystick_action.joystick_controller:main',
            'action_client = turtle_joystick_action.action_client:main',
            'mad_turtle_control = turtle_joystick_action.mad_turtle_control:main',
            'multi_node_runner = turtle_joystick_action.multi_node_runner:main',
        ],
    },
)
