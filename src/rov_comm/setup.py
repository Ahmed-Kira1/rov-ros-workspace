import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'rov_comm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aya-hassan101',
    maintainer_email='ayah59776@gmail.com',
    description='ROS 2 hardware bridge for Raspberry Pi <-> Arduino Mega (4x BTS7960 + sensors).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rov_mega_bridge_node = rov_comm.mega_bridge_node:main',
            'rov_pid_pipe_node = rov_comm.pid_pipe_node:main',
        ],
    },
)
