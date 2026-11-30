from setuptools import find_packages, setup

package_name = 'rov_thrust_allocator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ziad',
    maintainer_email='ziad@todo.todo',
    description='Body wrench to per-thruster force allocation derived from thruster geometry.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'thrust_allocator = rov_thrust_allocator.allocator_node:main',
        ],
    },
)
