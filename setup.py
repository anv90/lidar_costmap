from glob import glob

from setuptools import find_packages, setup

package_name = 'lidar_costmap'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files and costmap parameters, so `ros2 launch lidar_costmap ...` finds them
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lidar_costmap team',
    maintainer_email='maintainer@example.com',
    description='RPLIDAR A1 to Nav2 local costmap block (config, launch, test tooling)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'test_script = lidar_costmap.test_script:main',
            'check_scan = lidar_costmap.check_scan:main',
        ],
    },
)
