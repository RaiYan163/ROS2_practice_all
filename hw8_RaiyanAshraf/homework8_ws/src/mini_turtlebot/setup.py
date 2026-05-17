from setuptools import find_packages, setup
from glob import glob

package_name = 'mini_turtlebot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='atr-lab',
    maintainer_email='alwinsdon@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mini_turtle_tf_broadcaster = mini_turtlebot.mini_turtle_tf_broadcaster:main',
            'mini_turtle_joy_controller = mini_turtlebot.mini_turtle_joy_controller:main',
        ],
    },
)
