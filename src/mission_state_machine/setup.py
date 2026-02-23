from setuptools import setup
import os
from glob import glob

package_name = 'mission_state_machine'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Siddhant',
    maintainer_email='siddhant@nus.edu.sg',
    description='AutoNav Mission State Machine for URC 2026 Mars Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_node = mission_state_machine.mission_node:main',
            'led_controller = mission_state_machine.led_controller:main',
        ],
    },
)
