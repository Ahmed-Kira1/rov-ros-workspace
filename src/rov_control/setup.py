from glob import glob

from setuptools import find_packages, setup

package_name = 'rov_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/routes',
         glob('config/routes/*.yaml') + glob('config/routes/*.csv')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ziad',
    maintainer_email='ziad@todo.todo',
    description='Depth, heading and surge control, and pipeline waypoint following.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ground_truth_state = rov_control.ground_truth_state_node:main',
            'depth_heading_controller = rov_control.controller_node:main',
            'waypoint_follower = rov_control.waypoint_follower_node:main',
            'scenario_runner = rov_control.scenario_runner:main',
            'plot_results = rov_control.plot_results:main',
        ],
    },
)
