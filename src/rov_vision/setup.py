import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'rov_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*.onnx')),
        (os.path.join('share', package_name, 'models', 'pipe3_ncnn_model'),
         glob('models/pipe3_ncnn_model/*')),
        (os.path.join('share', package_name, 'models', 'pipe5_ncnn_model'),
         glob('models/pipe5_ncnn_model/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aya-hassan101',
    maintainer_email='ayah59776@gmail.com',
    description='ROS 2 computer vision package for ROV pipeline leak and crack detection.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rov_vision_node = rov_vision.vision_node:main',
            'pi_vision_bridge_node = rov_vision.pi_bridge_node:main',
        ],
    },
)
