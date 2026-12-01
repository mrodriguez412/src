import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'tool_height_control'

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
    maintainer='miguel',
    maintainer_email='mrodriguez412@gatech.edu',
    description='Objective 2b: tool height keeper from the kinect depth image',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'height_keeper = tool_height_control.height_keeper:main',
        ],
    },
)
