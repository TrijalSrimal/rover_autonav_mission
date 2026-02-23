from setuptools import setup
import os
from glob import glob

package_name = 'swerve_drive_controller'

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
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Siddhant',
    maintainer_email='siddhant@nus.edu.sg',
    description='4-wheel swerve drive kinematics controller for URC 2026 Mars Rover',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'swerve_controller_node = swerve_drive_controller.swerve_controller_node:main',
            'odometry_node = swerve_drive_controller.odometry_node:main',
        ],
    },
)
