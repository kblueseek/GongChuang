from setuptools import find_packages, setup

package_name = 'd6_lidar'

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
    maintainer='kblue',
    maintainer_email='kblueseek@users.noreply.github.com',
    description='D6 激光雷达 Pi 端驱动：整圈 LaserScan',
    license='MIT',
    entry_points={
        'console_scripts': [
            'd6_lidar_node = d6_lidar.d6_lidar_node:main',
        ],
    },
)
