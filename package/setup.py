from glob import glob

from setuptools import find_packages, setup

package_name = 'insta360_link_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/calibration', glob('calibration/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gbrlb',
    maintainer_email='gbermudezar@gmail.com',
    description='Insta360 Link PTZ camera stream, PTZ control and TF for ROS 2 Humble',
    license='TODO',
    entry_points={
        'console_scripts': [
            'camera_mcap_recorder = insta360_link_ros.recorder_node:main',
            'insta360_camera = insta360_link_ros.obc_node:main',
            'insta360_owner = insta360_link_ros.linux_support:owner_main',
            'insta360_mock_camera = insta360_link_ros.mock_camera_node:main',
            'insta360_ptz = insta360_link_ros.ptz_node:main',
            'insta360_stream_supervisor = insta360_link_ros.stream_supervisor:main',
            'insta360_teleop = insta360_link_ros.teleop_node:main',
        ],
    },
)
