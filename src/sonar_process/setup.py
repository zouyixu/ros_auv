from setuptools import find_packages, setup

package_name = 'sonar_process'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
            'ping_to_image_sim = sonar_process.ping_to_image_sim:main',
            'ping_to_image = sonar_process.ping_to_image:main',
            ],
    },
)
