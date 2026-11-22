"""
insta360_mock_camera: a synthetic Insta360 stream for tests without a camera.

Run it in the /insta360 namespace with insta360_ptz on device 'mock'. The view
is a crop of a world grid (labelled in joint degrees) centred on the pan/tilt
read from /insta360/joint_states, so PTZ commands move the image like the real
head. Frames from source_topic (a played bag) are drawn at the home pose.
- sub /insta360/joint_states (sensor_msgs/JointState)
- sub <source_topic> (sensor_msgs/CompressedImage), optional
- pub /insta360/camera/image_raw/compressed (sensor_msgs/CompressedImage, JPEG)
- pub /insta360/camera/camera_info (sensor_msgs/CameraInfo, pinhole from hfov_deg)
Zoom is not simulated.
"""

import math
import sys

import cv2
from insta360_link_ros.conversion import PAN_JOINT
from insta360_link_ros.conversion import TILT_JOINT
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import JointState

# World extent in view degrees: right of home and below home are positive.
WORLD_RIGHT_DEG = (-190.0, 190.0)
WORLD_DOWN_DEG = (-135.0, 145.0)
WORLD_PX_PER_DEG = 8


def make_world():
    """Draw the grid once: lines every 10 deg, labels every 30 deg in joint degrees."""
    width = int((WORLD_RIGHT_DEG[1] - WORLD_RIGHT_DEG[0]) * WORLD_PX_PER_DEG)
    height = int((WORLD_DOWN_DEG[1] - WORLD_DOWN_DEG[0]) * WORLD_PX_PER_DEG)
    world = np.full((height, width, 3), (60, 45, 35), np.uint8)
    for deg in range(-180, 181, 10):
        x = int((deg - WORLD_RIGHT_DEG[0]) * WORLD_PX_PER_DEG)
        cv2.line(world, (x, 0), (x, height - 1), (200, 200, 200) if deg % 30 == 0
                 else (110, 110, 110), 1)
    for deg in range(-130, 141, 10):
        y = int((deg - WORLD_DOWN_DEG[0]) * WORLD_PX_PER_DEG)
        cv2.line(world, (0, y), (width - 1, y), (200, 200, 200) if deg % 30 == 0
                 else (110, 110, 110), 1)
    for right in range(-180, 181, 30):
        for down in range(-120, 141, 30):
            x = int((right - WORLD_RIGHT_DEG[0]) * WORLD_PX_PER_DEG) + 3
            y = int((down - WORLD_DOWN_DEG[0]) * WORLD_PX_PER_DEG) - 4
            # Joint angles: pan = -right, tilt = +down (REP-103 joints).
            cv2.putText(world, f'pan {-right} tilt {down}', (x, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 220, 255), 1, cv2.LINE_AA)
    return world


def view_offset(pan_rad, tilt_rad):
    """Return the view centre (right_deg, down_deg) for joint positions in radians."""
    return -math.degrees(pan_rad), math.degrees(tilt_rad)


class Insta360MockCameraNode(Node):
    """Publish a synthetic JPEG stream that follows the estimated pan/tilt."""

    def __init__(self, **kwargs):
        super().__init__('insta360_mock_camera', **kwargs)
        self.declare_parameter('width', 1920)
        self.declare_parameter('height', 1080)
        self.declare_parameter('framerate', 30.0)
        self.declare_parameter('hfov_deg', 80.0)
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('frame_id', 'insta360_optical_frame')
        self.declare_parameter('source_topic', '')
        p = {name: self.get_parameter(name).value for name in (
            'width', 'height', 'framerate', 'hfov_deg', 'jpeg_quality', 'frame_id',
            'source_topic')}
        self._width, self._height = p['width'], p['height']
        self._frame_id = p['frame_id']
        self._quality = p['jpeg_quality']
        self._px_per_deg = self._width / p['hfov_deg']
        self._world = make_world()
        self._pan = 0.0
        self._tilt = 0.0
        self._source = None

        self._image_pub = self.create_publisher(
            CompressedImage, 'camera/image_raw/compressed', qos_profile_sensor_data)
        self._info_pub = self.create_publisher(
            CameraInfo, 'camera/camera_info', qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_states', self._on_joint_state, 10)
        if p['source_topic']:
            self.create_subscription(CompressedImage, p['source_topic'], self._on_source,
                                     qos_profile_sensor_data)
        self.create_timer(1.0 / p['framerate'], self._on_timer)
        self.get_logger().info(
            f'insta360_mock_camera: {self._width}x{self._height} at {p["framerate"]} Hz, '
            f'source {p["source_topic"] or "none (grid only)"}; no camera is used')

    def _on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == PAN_JOINT:
                self._pan = position
            elif name == TILT_JOINT:
                self._tilt = position

    def _on_source(self, msg):
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is not None:
            self._source = cv2.resize(frame, (self._width, self._height))

    def render(self):
        """Return the current view as a BGR image."""
        right, down = view_offset(self._pan, self._tilt)
        scale = WORLD_PX_PER_DEG / self._px_per_deg
        cx = (right - WORLD_RIGHT_DEG[0]) * WORLD_PX_PER_DEG
        cy = (down - WORLD_DOWN_DEG[0]) * WORLD_PX_PER_DEG
        # Affine map from output pixels to world pixels, then a resampled crop.
        m = np.float32([[scale, 0, cx - scale * self._width / 2],
                        [0, scale, cy - scale * self._height / 2]])
        view = cv2.warpAffine(self._world, m, (self._width, self._height),
                              flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                              borderValue=(0, 0, 0))
        if self._source is not None:
            # The source frame sits at the home pose, one field of view wide.
            dx = int(round(-right * self._px_per_deg))
            dy = int(round(-down * self._px_per_deg))
            x0, x1 = max(dx, 0), min(dx + self._width, self._width)
            y0, y1 = max(dy, 0), min(dy + self._height, self._height)
            if x0 < x1 and y0 < y1:
                view[y0:y1, x0:x1] = self._source[y0 - dy:y1 - dy, x0 - dx:x1 - dx]
        cx, cy = self._width // 2, self._height // 2
        cv2.drawMarker(view, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 40, 2)
        cv2.putText(view, f'MOCK  pan {math.degrees(self._pan):6.1f}  '
                    f'tilt {math.degrees(self._tilt):6.1f} deg', (20, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3, cv2.LINE_AA)
        return view

    def camera_info(self, stamp):
        """Return a pinhole CameraInfo matching hfov_deg, without distortion."""
        f = (self._width / 2) / math.tan(math.radians(self._width / self._px_per_deg / 2))
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self._frame_id
        info.width, info.height = self._width, self._height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [f, 0.0, self._width / 2, 0.0, f, self._height / 2, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, self._width / 2, 0.0, 0.0, f, self._height / 2, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _on_timer(self):
        stamp = self.get_clock().now().to_msg()
        ok, jpeg = cv2.imencode('.jpg', self.render(),
                                [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self._frame_id
        msg.format = 'jpeg'
        msg.data = jpeg.tobytes()
        self._image_pub.publish(msg)
        self._info_pub.publish(self.camera_info(stamp))


def main(args=None):
    rclpy.init(args=args)
    node = Insta360MockCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
