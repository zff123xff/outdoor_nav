from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robot_manager'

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
    maintainer='outdoor_nav contributors',
    maintainer_email='outdoor_nav@example.com',
    description='Robot-side manager and bounded Foxglove telemetry.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'robot_manager_node = robot_manager.manager_node:main',
        'telemetry_bridge_node = robot_manager.telemetry_node:main',
    ]},
)
