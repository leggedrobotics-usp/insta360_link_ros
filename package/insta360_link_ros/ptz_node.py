"""
insta360_ptz: V4L2 pan/tilt/zoom control for the Insta360 Link.

Wires the pure-Python PtzController to ROS 2 and to the V4L2 device. Run it
in the /insta360 namespace so the relative topics resolve to:
- sub /insta360/ptz/command (sensor_msgs/JointState, radians)
- sub /insta360/camera/camera_info (stream-open detection)
- pub /insta360/joint_states (sensor_msgs/JointState, estimated pose of the
  joints whose pose is known; a joint is left out while its pose is unknown)
- pub /insta360/ptz/moving (std_msgs/Bool)
Zoom is the runtime parameter 'zoom' (device units, 100-400; -1 = untouched).
"""

import math
import sys

from insta360_link_ros.conversion import AxisConversion
from insta360_link_ros.conversion import CommandError
from insta360_link_ros.conversion import PAN_JOINT
from insta360_link_ros.conversion import parse_command
from insta360_link_ros.conversion import TILT_JOINT
from insta360_link_ros.ptz_controller import MotionModel
from insta360_link_ros.ptz_controller import PtzController
from insta360_link_ros.ptz_controller import ZOOM
from insta360_link_ros.v4l2 import MockV4l2Device
from insta360_link_ros.v4l2 import V4L2_CID_PAN_ABSOLUTE
from insta360_link_ros.v4l2 import V4L2_CID_TILT_ABSOLUTE
from insta360_link_ros.v4l2 import V4L2_CID_ZOOM_ABSOLUTE
from insta360_link_ros.v4l2 import V4l2Device
from insta360_link_ros.validation import ptz_parameter_errors
from insta360_link_ros.validation import StartupError
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

CONTROL_IDS = {
    PAN_JOINT: ('pan_absolute', V4L2_CID_PAN_ABSOLUTE),
    TILT_JOINT: ('tilt_absolute', V4L2_CID_TILT_ABSOLUTE),
    ZOOM: ('zoom_absolute', V4L2_CID_ZOOM_ABSOLUTE),
}

# Defaults mirror config/insta360.yaml; see the README for every parameter.
PARAMETERS = {
    'device': '/dev/v4l/by-id/usb-Insta360_Insta360_Link-video-index0',
    'home_on_start': False,
    'home_pan_rad': 0.0,
    'home_tilt_rad': 0.0,
    'step_units': 3600,
    'pan.sign': -1,
    'pan.units_per_degree': 3600.0,
    'pan.limits_deg': [-145.0, 145.0],
    'pan.device_range_deg': [-145.0, 145.0],
    'pan.speed_deg_s': 90.0,
    'pan.start_latency_s': 0.3,
    'pan.settle_margin_s': 0.3,
    'tilt.sign': -1,
    'tilt.units_per_degree': 3600.0,
    'tilt.limits_deg': [-90.0, 100.0],
    'tilt.device_range_deg': [-90.0, 100.0],
    'tilt.speed_deg_s': 90.0,
    'tilt.start_latency_s': 0.3,
    'tilt.settle_margin_s': 0.3,
    'zoom_limits': [100, 400],
    'zoom_bound_s': 1.0,
    'wake_delay_s': 2.5,
    'stream_gap_s': 1.0,
    'retry_period_s': 1.0,
    'publish_rate_hz': 20.0,
    'calibrated_zoom': 100,
}


class Insta360PtzNode(Node):
    """ROS 2 front end of PtzController."""

    def __init__(self, **kwargs):
        """Declare parameters, build the controller and wire topics; no device access."""
        super().__init__('insta360_ptz', **kwargs)
        for name, default in PARAMETERS.items():
            # One descriptor per parameter: rclpy stores it and sets its type.
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        self.declare_parameter('zoom', -1, ParameterDescriptor(
            description='Zoom in device units (100-400); -1 leaves zoom untouched'))
        self._device = None
        p = {name: self.get_parameter(name).value for name in (*PARAMETERS, 'zoom')}
        errors = ptz_parameter_errors(p)
        if not errors:
            try:
                self._ctrl = self._build_controller(p)
            except ValueError as error:
                errors.append(str(error))
        if errors:
            for error in errors:
                self.get_logger().fatal(f'invalid start-up parameter {error}')
            super().destroy_node()
            raise StartupError(errors)
        # device 'mock' runs the full controller without a camera.
        self._device = (MockV4l2Device() if p['device'] == 'mock'
                        else V4l2Device(p['device']))
        self._calibrated_zoom = p['calibrated_zoom']

        self._joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self._moving_pub = self.create_publisher(Bool, 'ptz/moving', 10)
        self.create_subscription(JointState, 'ptz/command', self._on_command, 10)
        self.create_subscription(
            CameraInfo, 'camera/camera_info', self._on_camera_info, qos_profile_sensor_data)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.create_timer(1.0 / p['publish_rate_hz'], self._on_timer)

        if p['home_on_start']:
            # Still deferred until the stream is open and awake.
            self._log_clamps(self._ctrl.accept(
                {PAN_JOINT: p['home_pan_rad'], TILT_JOINT: p['home_tilt_rad']}))
            zoom = self.get_parameter('zoom').value
            if zoom != -1:
                clamp = self._ctrl.set_zoom(zoom)
                self._log_clamps([clamp])
                self._warn_uncalibrated_zoom(clamp.applied if clamp else zoom)
            self.get_logger().info('home_on_start: homing once the stream is awake')
        self.get_logger().info(
            f'insta360_ptz ready on {p["device"]}; no device write until a command arrives'
            + (' (home_on_start)' if p['home_on_start'] else ''))

    @staticmethod
    def _build_controller(p):
        axes = {}
        for joint, prefix in ((PAN_JOINT, 'pan'), (TILT_JOINT, 'tilt')):
            limits = p[prefix + '.limits_deg']
            device_range = p[prefix + '.device_range_deg']
            conversion = AxisConversion(
                name=joint, min_deg=limits[0], max_deg=limits[1],
                sign=p[prefix + '.sign'], units_per_degree=p[prefix + '.units_per_degree'],
                step=p['step_units'],
                device_min_deg=device_range[0], device_max_deg=device_range[1])
            model = MotionModel(
                speed_deg_s=p[prefix + '.speed_deg_s'],
                start_latency_s=p[prefix + '.start_latency_s'],
                settle_margin_s=p[prefix + '.settle_margin_s'])
            axes[joint] = (conversion, model)
        return PtzController(
            axes, wake_delay_s=p['wake_delay_s'], stream_gap_s=p['stream_gap_s'],
            retry_period_s=p['retry_period_s'], zoom_limits=p['zoom_limits'],
            zoom_bound_s=p['zoom_bound_s'])

    def _log_clamps(self, clamps):
        for clamp in clamps:
            if clamp is None:
                continue
            if clamp.control == ZOOM:
                self.get_logger().warning(
                    f'zoom {clamp.requested} clamped to {clamp.applied}')
            else:
                self.get_logger().warning(
                    f'{clamp.control} command {clamp.requested:.4f} rad clamped to '
                    f'{clamp.applied:.4f} rad ({math.degrees(clamp.applied):.1f} deg)')

    def _on_command(self, msg):
        try:
            targets, unknown = parse_command(msg.name, msg.position)
        except CommandError as error:
            self.get_logger().warning(f'rejected PTZ command: {error}')
            return
        for name in unknown:
            self.get_logger().warning(f'ignoring unknown joint {name!r} in PTZ command')
        if not targets:
            return
        self._log_clamps(self._ctrl.accept(targets))
        self._apply_writes()

    def _on_camera_info(self, _msg):
        self._ctrl.on_camera_info()

    def _on_set_parameters(self, params):
        for param in params:
            if param.name != 'zoom':
                continue
            if not isinstance(param.value, int):
                return SetParametersResult(successful=False, reason='zoom must be an integer')
            if param.value != -1:
                clamp = self._ctrl.set_zoom(param.value)
                self._log_clamps([clamp])
                self._warn_uncalibrated_zoom(clamp.applied if clamp else param.value)
        return SetParametersResult(successful=True)

    def _warn_uncalibrated_zoom(self, zoom):
        # camera_info intrinsics are calibrated at one zoom only.
        if zoom != self._calibrated_zoom:
            self.get_logger().warning(
                f'zoom {zoom} differs from calibrated_zoom {self._calibrated_zoom}: '
                'camera_info intrinsics do not match the image until zoom returns to '
                f'{self._calibrated_zoom}')

    def _apply_writes(self):
        for write in self._ctrl.due_writes():
            label, control_id = CONTROL_IDS[write.control]
            try:
                self._device.set_control(control_id, write.value)
            except OSError as error:
                self._device.close()
                self.get_logger().error(
                    f'V4L2 write {label}={write.value} on {self._device.path} failed: {error}; '
                    'pose unknown, retrying', throttle_duration_sec=5.0)
                self._ctrl.write_result(write.control, False)
            else:
                self._ctrl.write_result(write.control, True)

    def _on_timer(self):
        self._apply_writes()
        # A joint whose pose is unknown is left out, so its TF goes missing
        # instead of showing a pose the head may not have.
        known = self._ctrl.pose_known()
        positions = {name: position for name, position in self._ctrl.joint_positions().items()
                     if known[name]}
        if positions:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(positions)
            msg.position = list(positions.values())
            self._joint_pub.publish(msg)
        self._moving_pub.publish(Bool(data=self._ctrl.moving()))

    def destroy_node(self):
        """Release the device before destroying the node."""
        if self._device is not None:
            self._device.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = Insta360PtzNode()
    except (StartupError, ParameterException) as error:
        # StartupError was already logged per parameter; a type mismatch was not.
        if not isinstance(error, StartupError):
            rclpy.logging.get_logger('insta360_ptz').fatal(
                f'invalid start-up parameter: {error}')
        rclpy.shutdown()
        return 1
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
