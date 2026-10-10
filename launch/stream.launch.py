"""
Stage B: gscam JPEG passthrough for the Insta360 Link under /insta360.

gscam runs as /insta360/insta360_camera, a child of the stream supervisor,
which restarts it whenever camera_info stops.
"""

import os

from ament_index_python.packages import get_package_share_directory
from insta360_link_ros.stream_config import CAMERA_NODE_KEY
from insta360_link_ros.stream_config import gscam_parameters
from insta360_link_ros.stream_config import write_params_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

PACKAGE = 'insta360_link_ros'


def launch_setup(context, share_dir=None):
    share_dir = share_dir or get_package_share_directory(PACKAGE)
    config = LaunchConfiguration('config').perform(context)
    with open(config) as f:
        section = yaml.safe_load(f)[CAMERA_NODE_KEY]['ros__parameters']
    device = LaunchConfiguration('device').perform(context) or section['device']
    params = gscam_parameters(
        section, os.path.join(share_dir, 'calibration'),
        resolution=LaunchConfiguration('resolution').perform(context) or None,
        device=device)
    actions = []
    calibration = params['camera_info_url'][len('file://'):]
    if params['camera_info_url'].startswith('file://') and not os.path.exists(calibration):
        actions.append(LogInfo(
            msg=f'WARNING: calibration file {calibration} not found; '
                'camera_info will have no size or intrinsics'))
    # The supervisor reads its own section of the config file and starts
    # gscam_node with the generated parameters as /insta360/insta360_camera.
    # It switches the camera AI/gesture off on the streamed device first.
    actions.append(Node(
        package=PACKAGE,
        executable='insta360_stream_supervisor',
        name='insta360_stream_supervisor',
        namespace='insta360',
        parameters=[config, {'gscam_params_file': write_params_file(params),
                             'device': device}],
        respawn=True,
        respawn_delay=2.0,
        output='screen',
    ))
    return actions


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory(PACKAGE), 'config', 'insta360.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Package configuration file'),
        DeclareLaunchArgument('resolution', default_value='',
                              description='1080p or 2160p; empty uses the config value'),
        DeclareLaunchArgument('device', default_value='',
                              description='V4L2 device path; empty uses the config value'),
        OpaqueFunction(function=launch_setup),
    ])
