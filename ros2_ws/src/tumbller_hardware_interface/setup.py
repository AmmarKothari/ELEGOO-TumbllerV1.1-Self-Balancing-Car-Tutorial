from setuptools import find_packages, setup

package_name = 'tumbller_hardware_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Ammar',
    maintainer_email='ammar@endwaste.io',
    description='Serial bridge between ELEGOO Tumbller firmware and ROS2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'serial_bridge = tumbller_hardware_interface.serial_bridge_node:main',
        ],
    },
)
