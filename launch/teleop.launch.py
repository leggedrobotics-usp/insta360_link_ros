"""Launch Twist teleoperation, optionally with an Xbox-style gamepad."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'insta360_link_ros'


def _boolean(value):
    value = value.lower()
    if value not in ('false', 'true'):
        raise ValueError(f'joy must be false or true, got {value!r}')
    return value == 'true'


def launch_setup(context, share_dir=None):
    """Build the teleop nodes after resolving launch arguments."""
    share_dir = share_dir or get_package_share_directory(PACKAGE)
    config = LaunchConfiguration('config').perform(context)
    actions = [Node(
        package=PACKAGE,
        executable='insta360_teleop',
        name='insta360_teleop',
        namespace='insta360',
        parameters=[config],
        output='screen',
    )]
    if not _boolean(LaunchConfiguration('joy').perform(context)):
        return actions

    actions.extend([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            namespace='insta360',
            parameters=[{
                'device_id': ParameterValue(
                    LaunchConfiguration('joy_device_id'), value_type=int),
                'device_name': '',
            }],
            output='screen',
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy',
            namespace='insta360',
            parameters=[{
                'axis_linear.x': ParameterValue(
                    LaunchConfiguration('axis_tilt'), value_type=int),
                'axis_angular.yaw': ParameterValue(
                    LaunchConfiguration('axis_pan'), value_type=int),
                'scale_linear.x': 1.0,
                'scale_angular.yaw': 1.0,
                'enable_button': ParameterValue(
                    LaunchConfiguration('enable_button'), value_type=int),
                'require_enable_button': True,
            }],
            remappings=[('cmd_vel', '/insta360/ptz/cmd_vel')],
            output='screen',
        ),
    ])
    return actions


def generate_launch_description():
    """Declare launch arguments and defer node construction to launch_setup."""
    default_config = os.path.join(
        get_package_share_directory(PACKAGE), 'config', 'insta360.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Package configuration file'),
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
