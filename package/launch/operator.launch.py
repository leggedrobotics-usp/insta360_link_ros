"""Launch the Insta360 operator stack: bringup, Foxglove and teleop."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PACKAGE = 'insta360_link_ros'


def launch_setup(context, share_dir=None, foxglove_share_dir=None):
    """Build includes after package share directories can be resolved."""
    share_dir = share_dir or get_package_share_directory(PACKAGE)
    foxglove_share_dir = foxglove_share_dir or get_package_share_directory(
        'foxglove_bridge')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'bringup.launch.py')),
            launch_arguments={
                'config': LaunchConfiguration('config'),
                'resolution': LaunchConfiguration('resolution'),
                'device': LaunchConfiguration('device'),
                'parent': LaunchConfiguration('parent'),
                'mount_xyz': LaunchConfiguration('mount_xyz'),
                'mount_rpy': LaunchConfiguration('mount_rpy'),
                'mock': LaunchConfiguration('mock'),
                'mock_bag': LaunchConfiguration('mock_bag'),
            }.items()),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                foxglove_share_dir, 'launch', 'foxglove_bridge_launch.xml')),
            launch_arguments={
                'port': LaunchConfiguration('foxglove_port'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('foxglove'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share_dir, 'launch', 'teleop.launch.py')),
            launch_arguments={
                'config': LaunchConfiguration('config'),
                'joy': LaunchConfiguration('joy'),
                'joy_device_id': LaunchConfiguration('joy_device_id'),
                'enable_button': LaunchConfiguration('enable_button'),
                'axis_pan': LaunchConfiguration('axis_pan'),
                'axis_tilt': LaunchConfiguration('axis_tilt'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('teleop'))),
    ]


def generate_launch_description():
    """Declare operator arguments and defer include construction."""
    default_config = os.path.join(
        get_package_share_directory(PACKAGE), 'config', 'insta360.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Package configuration file'),
        DeclareLaunchArgument('resolution', default_value='',
                              description='1080p or 2160p; empty uses the config value'),
        DeclareLaunchArgument('device', default_value='',
                              description='V4L2 device path; empty uses the config values'),
        DeclareLaunchArgument('parent', default_value='base_link',
                              description='Parent frame of insta360_mount_link'),
        DeclareLaunchArgument('mount_xyz', default_value='0 0 0',
                              description='Mount translation in the parent frame, metres'),
        DeclareLaunchArgument('mount_rpy', default_value='0 0 0',
                              description='Mount rotation in the parent frame, radians'),
        DeclareLaunchArgument('mock', default_value='false',
                              description='Run without a camera: false or true'),
        DeclareLaunchArgument('mock_bag', default_value='',
                              description='With mock:=true, a bag whose image is shown at home'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description='Start foxglove_bridge: false or true'),
        DeclareLaunchArgument('foxglove_port', default_value='8765',
                              description='Foxglove WebSocket port'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Start Insta360 teleop: false or true'),
        DeclareLaunchArgument('joy', default_value='false',
                              description='Start joy and teleop_twist_joy: false or true'),
        DeclareLaunchArgument('joy_device_id', default_value='0',
                              description='SDL joystick device index for joy_node'),
        DeclareLaunchArgument('enable_button', default_value='4',
                              description='Hold-to-enable gamepad button (4 is Xbox LB)'),
        DeclareLaunchArgument('axis_pan', default_value='0',
                              description='Gamepad axis mapped to angular.z (pan)'),
        DeclareLaunchArgument('axis_tilt', default_value='1',
                              description='Gamepad axis mapped to linear.x (tilt)'),
        OpaqueFunction(function=launch_setup),
    ])
