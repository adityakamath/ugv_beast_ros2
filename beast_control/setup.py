from glob import glob

from setuptools import find_packages, setup

package_name = 'beast_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aditya Kamath (Kamath Robotics)',
    maintainer_email='adityakamath@live.com',
    description='Control stack for the Waveshare UGV Beast: ESP32 control board interface and robot state',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'esp32_node = beast_control.esp32_node:main',
            'twist_switch_node = beast_control.twist_switch_node:main',
            'bool_toggle_node = beast_control.bool_toggle_node:main',
            'collision_toggle_node = beast_control.collision_toggle_node:main',
            'control_support_node = beast_control.control_support_node:main',
        ],
    },
)
