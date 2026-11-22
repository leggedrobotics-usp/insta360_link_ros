"""
Insta360 Link bringup under /insta360.

Includes stream.launch.py (stream supervisor with its gscam child) and runs
insta360_ptz and robot_state_publisher. With mock:=true no camera is used:
insta360_mock_camera replaces the stream and insta360_ptz runs on device
'mock'; mock_bag:=<bag> loops that bag's image into the mock view.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'insta360_link_ros'
IMAGE_TOPIC = '/insta360/camera/image_raw/compressed'
MOCK_SOURCE_TOPIC = '/insta360/mock/source/compressed'


def launch_setup(context, share_dir=None):
    share_dir = share_dir or get_package_share_directory(PACKAGE)
    config = LaunchConfiguration('config').perform(context)
    device = LaunchConfiguration('device').perform(context)
    mock = LaunchConfiguration('mock').perform(context).lower() == 'true'
    mock_bag = LaunchConfiguration('mock_bag').perform(context)
    if mock:
        device = 'mock'
    ptz_parameters = [config] + ([{'device': device}] if device else [])
    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(share_dir, 'urdf', 'insta360.urdf.xacro'),
        ' parent:=', LaunchConfiguration('parent'),
        ' mount_xyz:="', LaunchConfiguration('mount_xyz'), '"',
        ' mount_rpy:="', LaunchConfiguration('mount_rpy'), '"',
    ]), value_type=str)
    if mock:
        stream = [Node(
            package=PACKAGE,
            executable='insta360_mock_camera',
            name='insta360_mock_camera',
            namespace='insta360',
            parameters=[{'source_topic': MOCK_SOURCE_TOPIC if mock_bag else ''}],
            output='screen',
        )]
        if mock_bag:
            stream.append(ExecuteProcess(
                cmd=['ros2', 'bag', 'play', mock_bag, '--loop', '--topics', IMAGE_TOPIC,
                     '--remap', f'{IMAGE_TOPIC}:={MOCK_SOURCE_TOPIC}'],
                output='screen'))
    else:
        stream = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share_dir, 'launch', 'stream.launch.py')),
            launch_arguments={
                'config': config,
                'resolution': LaunchConfiguration('resolution'),
                'device': device,
            }.items())]
    return stream + [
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
        DeclareLaunchArgument('mock', default_value='false',
                              description='Run without a camera: false or true'),
        DeclareLaunchArgument('mock_bag', default_value='',
                              description='With mock:=true, a bag whose image is shown at home'),
        OpaqueFunction(function=launch_setup),
    ])
