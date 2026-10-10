"""
Insta360 Link bringup under /insta360.

Includes stream.launch.py (stream supervisor with its gscam child) and runs
insta360_ptz and robot_state_publisher.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'insta360_link_ros'


def launch_setup(context, share_dir=None):
    share_dir = share_dir or get_package_share_directory(PACKAGE)
    config = LaunchConfiguration('config').perform(context)
    device = LaunchConfiguration('device').perform(context)
    ptz_parameters = [config] + ([{'device': device}] if device else [])
    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(share_dir, 'urdf', 'insta360.urdf.xacro'),
        ' parent:=', LaunchConfiguration('parent'),
        ' mount_xyz:="', LaunchConfiguration('mount_xyz'), '"',
        ' mount_rpy:="', LaunchConfiguration('mount_rpy'), '"',
    ]), value_type=str)
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share_dir, 'launch', 'stream.launch.py')),
            launch_arguments={
                'config': config,
                'resolution': LaunchConfiguration('resolution'),
                'device': device,
            }.items()),
        Node(
            package=PACKAGE,
            executable='insta360_ptz',
            name='insta360_ptz',
            namespace='insta360',
            parameters=ptz_parameters,
            output='screen',
        ),
        # Namespaced: subscribes to /insta360/joint_states and publishes
        # /insta360/robot_description, leaving the robot's own description alone.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='insta360_state_publisher',
            namespace='insta360',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
    ]


def generate_launch_description():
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
        OpaqueFunction(function=launch_setup),
    ])
