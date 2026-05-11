from setuptools import find_packages, setup

package_name = 'tumbller_sim'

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
    maintainer='Ammar',
    maintainer_email='ammar@endwaste.io',
    description='Hardware-free simulation of the ELEGOO Tumbller V1.1 for ROS2 development',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'sim_bridge = tumbller_sim.sim_bridge_node:main',
        ],
    },
)
