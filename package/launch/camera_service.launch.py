"""Run the managed Insta360 service with native stream and PTZ support."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from insta360_link_ros.stream_config import (
    CAMERA_NODE_KEY, gscam_parameters, write_params_file,
)


def setup(context):
    share = Path(get_package_share_directory("insta360_link_ros"))
    config = LaunchConfiguration("config").perform(context)
    device = LaunchConfiguration("device").perform(context)
    profile = LaunchConfiguration("resolution").perform(context)
    source = yaml.safe_load(Path(config).read_text())[CAMERA_NODE_KEY]["ros__parameters"]
    settings = gscam_parameters(source, str(share / "calibration"), profile, device)
    return [
        Node(package="insta360_link_ros", executable="insta360_stream_supervisor",
             namespace="insta360", name="insta360_stream_supervisor", output="screen",
             parameters=[config, {"gscam_params_file": write_params_file(settings),
                                  "device": device}],
             remappings=[
                 ("camera/image_raw/compressed", "_native/image"),
                 ("camera/camera_info", "_native/info"),
             ]),
        Node(package="insta360_link_ros", executable="insta360_camera",
             namespace="insta360", name="insta360_ptz", output="screen",
             parameters=[config, {"device": device, "service_profile": profile,
                                  "home_on_start": False}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace="insta360", name="insta360_state_publisher", output="screen",
             parameters=[{"robot_description": ParameterValue(Command([
                 "xacro ", str(share / "urdf" / "insta360.urdf.xacro"),
                 " parent:=insta360_base",
             ]), value_type=str)}]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("insta360_link_ros"))
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config" / "insta360.yaml")),
        DeclareLaunchArgument("device", default_value=os.environ.get(
            "INSTA360_DEVICE", "/dev/v4l/by-id/usb-Insta360_Insta360_Link-video-index0")),
        DeclareLaunchArgument("resolution", default_value=os.environ.get(
            "INSTA360_RESOLUTION", "2160p")),
        OpaqueFunction(function=setup),
    ])
