from glob import glob
from setuptools import find_packages, setup

package_name = 'beast_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config/nav2', glob('config/nav2/*.yaml')),
        ('share/' + package_name + '/config/robot_localization', glob('config/robot_localization/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aditya Kamath (Kamath Robotics)',
    maintainer_email='adityakamath@live.com',
    description='Navigation stack for the Waveshare UGV Beast: sensor fusion, SLAM and Nav2',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav2_target_node = beast_navigation.nav2_target_node:main',
            'gyro_bias_node = beast_navigation.gyro_bias_node:main',
            'map_saver_node = beast_navigation.map_saver_node:main',
            'waypoint_recorder_node = beast_navigation.waypoint_recorder_node:main',
        ],
    },
)
