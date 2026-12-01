import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'shore_laser_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rmartine',
    maintainer_email='todo@todo.todo',
    description='Line laser interface detection and arm tool following',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'interface_detector = shore_laser_follower.interface_detector:main',
            'arm_controller = shore_laser_follower.arm_controller:main',
        ],
    },
)
