import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_charging_comm'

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
    maintainer='TODO',
    maintainer_email='todo@example.com',
    description='Rover side of the communication with the charging station (Python)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'charging_comm_node = rover_charging_comm.charging_comm_node:main',
        ],
    },
)
