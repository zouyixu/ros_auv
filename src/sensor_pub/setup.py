from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'sensor_pub'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*'))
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
            'csv_sensor_pub = sensor_pub.csv_sensor_pub:main',
            'moos_sensor_pub = sensor_pub.moos_sensor_pub:main',
            'sonar_sim = sensor_pub.sonar_sim:main',
            'test_depth_pub = sensor_pub.test_depth_pub:main',
            'test_depth_sub = sensor_pub.test_depth_sub:main',
        ],
    },
)
