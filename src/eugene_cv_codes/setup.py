from setuptools import setup
import os
from glob import glob

package_name = 'eugene_cv_codes'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Siddhant',
    maintainer_email='siddhant@nus.edu.sg',
    description='Camera and detection nodes for SAR autonomous flow',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'zed_open = eugene_cv_codes.zed_open:main',
            'zed_image_capture = eugene_cv_codes.zed_image_capture:main',
            'detector_node = eugene_cv_codes.detector_node:main',
        ],
    },
)
