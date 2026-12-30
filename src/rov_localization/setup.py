from glob import glob

from setuptools import find_packages, setup

package_name = 'rov_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + [
        (f'share/{package_name}/{folder}', files)
        for folder, files in (
            ('config', glob('config/*.yaml')),
            ('launch', glob('launch/*.launch.py')),
            ('rviz', glob('rviz/*.rviz')),
        ) if files
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ziad',
    maintainer_email='ziad@todo.todo',
    description='Depth and attitude estimation from simulated or vehicle sensors.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensor_simulator = rov_localization.sensor_simulator_node:main',
            'magnetic_gate = rov_localization.magnetic_gate_node:main',
            'depth_calibration = rov_localization.depth_node:main',
            'orientation_selector = rov_localization.orientation_selector_node:main',
            'operational_state = rov_localization.operational_state_node:main',
            'localization_evaluator = rov_localization.evaluator_node:main',
        ],
    },
)
