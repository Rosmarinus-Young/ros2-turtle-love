from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'turtle_love'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yym',
    maintainer_email='yym@todo.todo',
    description='Dual-turtle collaborative heart drawing with ROS 2 Humble',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'love_coordinator = turtle_love.love_coordinator:main',
            'love_drawer_left = turtle_love.turtle_drawer:main_left',
            'love_drawer_right = turtle_love.turtle_drawer:main_right',
        ],
    },
)
