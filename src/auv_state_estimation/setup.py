import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'auv_state_estimation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'mesh'),
            glob('mesh/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zouyixu',
    maintainer_email='2025117964@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'state_estimator = auv_state_estimation.state_estimator:main',
            'format_converter = auv_state_estimation.format_converter:main',
            'trajectory_publisher = auv_state_estimation.trajectory_publisher:main',
            'marker_pub = auv_state_estimation.marker_pub:main',
            'model_pub = auv_state_estimation.model_pub:main',
        ],
    },
)
