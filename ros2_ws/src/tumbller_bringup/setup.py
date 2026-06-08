from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tumbller_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ammar',
    maintainer_email='ammar@endwaste.io',
    description='Launch files for the ELEGOO Tumbller ROS2 platform',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
