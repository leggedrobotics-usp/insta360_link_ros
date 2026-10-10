"""ROS 2 velocity teleoperation for the Insta360 Link PTZ node."""

import math
import sys

from geometry_msgs.msg import Twist
from insta360_link_ros.conversion import PAN_JOINT
from insta360_link_ros.conversion import TILT_JOINT
from insta360_link_ros.teleop import TeleopIntegrator
from insta360_link_ros.validation import StartupError
from insta360_link_ros.validation import teleop_parameter_errors
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.node import Node
from sensor_msgs.msg import JointState

PTZ_NODE = '/insta360/insta360_ptz'
ZOOM_LIMITS = (100, 400)
ZOOM_PERIOD_S = 0.2

# Defaults mirror config/insta360.yaml; see the README for every parameter.
PARAMETERS = {
    'pan_rate_deg_s': 60.0,
    'tilt_rate_deg_s': 45.0,
    'max_input': 1.0,
    'deadband': 0.05,
    'publish_rate_hz': 30.0,
    'input_timeout_s': 0.25,
    'stop_compensation_s': 0.1,
    'pan_limits_deg': [-145.0, 145.0],
    'tilt_limits_deg': [-90.0, 100.0],
    'zoom_rate': 0.0,
}


class Insta360TeleopNode(Node):
    """Convert Twist velocities into absolute PTZ joint commands."""

    def __init__(self, **kwargs):
        """Validate parameters and wire the velocity teleop topics."""
        super().__init__('insta360_teleop', **kwargs)
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(
                read_only=name != 'stop_compensation_s'))
        p = {name: self.get_parameter(name).value for name in PARAMETERS}
        errors = teleop_parameter_errors(p)
        if not errors:
            try:
                self._integrator = TeleopIntegrator(
                    pan_rate_deg_s=p['pan_rate_deg_s'],
                    tilt_rate_deg_s=p['tilt_rate_deg_s'],
                    max_input=p['max_input'], deadband=p['deadband'],
                    input_timeout_s=p['input_timeout_s'],
                    stop_compensation_s=p['stop_compensation_s'],
                    pan_limits_deg=p['pan_limits_deg'],
                    tilt_limits_deg=p['tilt_limits_deg'])
            except ValueError as error:
                errors.append(str(error))
        if errors:
            for error in errors:
                self.get_logger().fatal(f'invalid start-up parameter {error}')
            super().destroy_node()
            raise StartupError(errors)

        self._input_timeout = p['input_timeout_s']
        self._zoom_rate = p['zoom_rate']
        self._zoom_input = 0.0
        self._zoom_input_t = None
        self._zoom_step_t = None
        self._zoom_request_t = -math.inf
        self._zoom_target = None
        self._zoom_last_sent = None
        self._zoom_get_pending = False
        self._zoom_set_pending = False

        self._command_pub = self.create_publisher(JointState, 'ptz/command', 10)
        self.create_subscription(Twist, 'ptz/cmd_vel', self._on_twist, 10)
        self.create_subscription(JointState, 'joint_states', self._on_joint_state, 10)
        self._zoom_get_client = self.create_client(
            GetParameters, PTZ_NODE + '/get_parameters')
        self._zoom_set_client = self.create_client(
            SetParameters, PTZ_NODE + '/set_parameters')
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.create_timer(1.0 / p['publish_rate_hz'], self._on_timer)
        self.get_logger().info('insta360_teleop ready; no command is published until motion input')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_state(self, msg):
        positions = {
            name: position for name, position in zip(msg.name, msg.position)
            if name in (PAN_JOINT, TILT_JOINT) and math.isfinite(position)
        }
        self._integrator.update_joint_state(positions)

    def _on_twist(self, msg):
        now = self._now()
        self._integrator.set_input(msg.angular.z, msg.linear.x, now)
        self._zoom_input = self._integrator.condition_input(msg.linear.z)
        if self._zoom_input_t is None or now >= self._zoom_input_t + self._input_timeout:
            self._zoom_step_t = now
        self._zoom_input_t = now

    def _on_timer(self):
        now = self._now()
        target = self._integrator.step(now)
        if target is not None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = [PAN_JOINT, TILT_JOINT]
            msg.position = [target[PAN_JOINT], target[TILT_JOINT]]
            self._command_pub.publish(msg)
        self._update_zoom(now)

    def _on_set_parameters(self, params):
        for param in params:
            if param.name != 'stop_compensation_s':
                return SetParametersResult(
                    successful=False, reason=f'{param.name} is read-only')
            value = param.value
            if (not isinstance(value, (int, float)) or isinstance(value, bool)
                    or not math.isfinite(value) or value < 0):
                return SetParametersResult(
                    successful=False,
                    reason='stop_compensation_s must be a finite number >= 0')
        for param in params:
            self._integrator.set_stop_compensation_s(param.value)
        return SetParametersResult(successful=True)

    def _update_zoom(self, now):
        active = (self._zoom_rate > 0 and self._zoom_input_t is not None
                  and now < self._zoom_input_t + self._input_timeout
                  and self._zoom_input != 0.0)
        if not active:
            self._zoom_step_t = now
            return
        if self._zoom_target is None:
            self._request_zoom()
            self._zoom_step_t = now
            return
        if self._zoom_step_t is None:
            self._zoom_step_t = now
            return
        dt = now - self._zoom_step_t
        self._zoom_step_t = now
        low, high = ZOOM_LIMITS
        self._zoom_target = min(max(
            self._zoom_target + self._zoom_input * self._zoom_rate * dt, low), high)
        value = int(round(self._zoom_target))
        if (value == self._zoom_last_sent or self._zoom_set_pending
                or now - self._zoom_request_t < ZOOM_PERIOD_S
                or not self._zoom_set_client.service_is_ready()):
            return
        request = SetParameters.Request()
        request.parameters = [ParameterMsg(
            name='zoom', value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=value))]
        self._zoom_request_t = now
        self._zoom_set_pending = True
        future = self._zoom_set_client.call_async(request)
        future.add_done_callback(lambda done: self._zoom_set_done(done, value))

    def _request_zoom(self):
        if self._zoom_get_pending or not self._zoom_get_client.service_is_ready():
            return
        request = GetParameters.Request()
        request.names = ['zoom']
        self._zoom_get_pending = True
        future = self._zoom_get_client.call_async(request)
        future.add_done_callback(self._zoom_get_done)

    def _zoom_get_done(self, future):
        self._zoom_get_pending = False
        try:
            value = future.result().values[0]
        except (IndexError, RuntimeError) as error:
            self.get_logger().warning(f'could not read PTZ zoom parameter: {error}')
            return
        if value.type == ParameterType.PARAMETER_INTEGER and ZOOM_LIMITS[0] <= (
                value.integer_value) <= ZOOM_LIMITS[1]:
            self._zoom_target = float(value.integer_value)
            self._zoom_last_sent = value.integer_value
        else:
            # The PTZ default -1 means the physical zoom is unknown. Start from
            # the descriptor minimum before applying relative zoom input.
            self._zoom_target = float(ZOOM_LIMITS[0])
            self._zoom_last_sent = None
        self._zoom_step_t = self._now()

    def _zoom_set_done(self, future, value):
        self._zoom_set_pending = False
        try:
            result = future.result().results[0]
        except (IndexError, RuntimeError) as error:
            self.get_logger().warning(f'could not set PTZ zoom parameter: {error}')
            return
        if result.successful:
            self._zoom_last_sent = value
        else:
            self.get_logger().warning(f'PTZ zoom parameter rejected: {result.reason}')


def main(args=None):
    """Run the teleop node and return 1 when start-up parameters are invalid."""
    rclpy.init(args=args)
    try:
        node = Insta360TeleopNode()
    except (StartupError, ParameterException) as error:
        if not isinstance(error, StartupError):
            rclpy.logging.get_logger('insta360_teleop').fatal(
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
