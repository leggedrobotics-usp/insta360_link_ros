"""
Build gscam parameters from the stream section of config/insta360.yaml.

Pure Python, used by launch/stream.launch.py and by the unit tests.
"""

import os
import tempfile

import yaml

CAMERA_NODE_KEY = '/insta360/insta360_camera'
PTZ_NODE_KEY = '/insta360/insta360_ptz'
SUPERVISOR_NODE_KEY = '/insta360/insta360_stream_supervisor'
TELEOP_NODE_KEY = '/insta360/insta360_teleop'

RESOLUTIONS = {
    '1080p': (1920, 1080),
    '2160p': (3840, 2160),
}

# Keys passed to gscam 2.0.2 unchanged.
GSCAM_KEYS = (
    'image_encoding',
    'frame_id',
    'camera_name',
    'use_gst_timestamps',
    'use_sensor_data_qos',
    'sync_sink',
)


def calibration_path(calibration_dir, resolution):
    """Return the calibration file path for one resolution (it may not exist yet)."""
    return os.path.join(calibration_dir, f'insta360_{resolution}.yaml')


def gscam_pipeline(device, width, height, framerate):
    """
    Return the GStreamer pipeline for MJPEG passthrough from a V4L2 device.

    The pipeline must end in an element, not in the caps. gst_parse_launch only
    turns caps into a capsfilter when an element follows them; gscam 2.0.2 then
    links its appsink with gst_element_link, so trailing caps are dropped and
    v4l2src fixates to the camera's preferred 3840x2160.
    The no-op identity element keeps the requested size.
    """
    return (f'v4l2src device={device} do-timestamp=true ! '
            f'image/jpeg,width={width},height={height},framerate={framerate}/1 ! '
            'identity silent=true')


def gscam_parameters(section, calibration_dir, resolution=None, device=None):
    """
    Return the gscam parameter dict for the camera node section.

    resolution and device override the section's values when given.
    camera_info_url is the section's value if non-empty, otherwise the
    package calibration file for the resolution.
    """
    resolution = resolution or section['resolution']
    if resolution not in RESOLUTIONS:
        raise ValueError(
            f'unsupported resolution {resolution!r}; expected one of {sorted(RESOLUTIONS)}')
    width, height = RESOLUTIONS[resolution]
    device = device or section['device']
    params = {key: section[key] for key in GSCAM_KEYS if key in section}
    params['gscam_config'] = gscam_pipeline(device, width, height, int(section['framerate']))
    params['camera_info_url'] = (section.get('camera_info_url')
                                 or 'file://' + calibration_path(calibration_dir, resolution))
    return params


def write_params_file(params, directory=None):
    """
    Write params as a ROS 2 parameter file for any node and return its path.

    The stream supervisor passes the file to its gscam child. The file is left
    in place (like launch_ros's own parameter files) because a respawned
    supervisor reads it again.
    """
    with tempfile.NamedTemporaryFile('w', prefix='insta360_gscam_', suffix='.yaml',
                                     dir=directory, delete=False) as f:
        yaml.safe_dump({'/**': {'ros__parameters': dict(params)}}, f)
    return f.name
