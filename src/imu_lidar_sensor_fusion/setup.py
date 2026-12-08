from setuptools import setup
import os
from glob import glob

package_name = 'imu_lidar_sensor_fusion'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz2'), glob('rviz2/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robotpi',
    maintainer_email='robotpi@example.com',
    description='Fusion of Lidar and IMU data',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fusion_calculation_node = imu_lidar_sensor_fusion.fusion_calculation_node:main',
            'servo_node = imu_lidar_sensor_fusion.servo_node:main'
        ],
    },
)
