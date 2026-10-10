"""
insta360_stream_supervisor: run gscam as a child process and restart it when the stream stalls.

gscam 2.0.2 never exits on stream problems, so
launch respawn alone cannot recover a lost or never-opened stream. This node
starts gscam_node as a child named insta360_camera in its own namespace,
subscribes to camera/camera_info, and when no camera_info arrives within
startup_grace_s of a start or for stale_timeout_s afterwards, it sends
SIGINT to the child, SIGKILL after stop_timeout_s, and starts it again after
restart_delay_s, forever. A child that exits on its own is restarted too.
The timing lives in StreamWatchdog. The child gets the supervisor's topic
remaps, so both use the same camera_info topic, and more than one publisher
on it is reported, because another source can mask a stalled child.
Before every start it switches the camera's AI/gesture functions off,
because the camera turns them on at every power-up and a
replug always ends in a restart. It also locks the focus (autofocus off,
focus_absolute fixed) so the intrinsic calibration stays valid.
"""

import ctypes
import os
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import PackageNotFoundError
from insta360_link_ros.stream_watchdog import EXITED
from insta360_link_ros.stream_watchdog import INTERRUPT
from insta360_link_ros.stream_watchdog import KILL
from insta360_link_ros.stream_watchdog import START
from insta360_link_ros.stream_watchdog import StreamWatchdog
from insta360_link_ros.uvc_xu import DEBUG
from insta360_link_ros.uvc_xu import DEFAULT_CLEAR_BITS
from insta360_link_ros.uvc_xu import disable_camera_ai
from insta360_link_ros.uvc_xu import ERROR
from insta360_link_ros.uvc_xu import UvcExtensionControl
from insta360_link_ros.uvc_xu import WARNING
from insta360_link_ros.v4l2 import lock_focus
from insta360_link_ros.v4l2 import V4l2Device
from insta360_link_ros.validation import StartupError
from insta360_link_ros.validation import supervisor_parameter_errors
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo

CAMERA_NODE_NAME = 'insta360_camera'
CHECK_PERIOD_S = 0.1
REPORT_PERIOD_S = 60.0
PR_SET_PDEATHSIG = 1
# --ros-args flags that take a value (Humble); only -r/--remap values are kept.
ROS_ARGS_WITH_VALUE = ('-p', '--param', '--params-file', '-e', '--enclave',
                       '--log-level', '--log-config-file')

# Defaults mirror config/insta360.yaml; gscam_params_file and device are set by
# stream.launch.py and an empty gscam_executable selects gscam's installed gscam_node.
PARAMETERS = {
    'stale_timeout_s': 3.0,
    'startup_grace_s': 5.0,
    'restart_delay_s': 1.0,
    'stop_timeout_s': 3.0,
    'disable_camera_ai': True,
    'clear_bits': list(DEFAULT_CLEAR_BITS),
    'focus_absolute': 90,
    'device': '',
    'gscam_params_file': '',
    'gscam_executable': '',
}


def gscam_command(executable, params_file, namespace, node_name=CAMERA_NODE_NAME, remaps=()):
    """Return the child command line: gscam_node renamed into the supervisor's namespace."""
    return [executable, '--ros-args',
            '-r', f'__node:={node_name}',
            '-r', f'__ns:={namespace}',
            *remaps,
            '--params-file', params_file]


def forwarded_remaps(argv, node_name):
    """
    Return the remapping rules in argv's --ros-args that gscam must share, as '-r' pairs.

    The supervisor listens on the same relative camera topics that gscam
    publishes, so gscam gets the same topic remaps. Rules
    for the node name or namespace (__node, __ns, ...) and rules for other
    nodes are dropped; a rule for node_name loses its node prefix.
    """
    rules = []
    in_ros_args = False
    tokens = iter(argv)
    for token in tokens:
        if token == '--ros-args':
            in_ros_args = True
        elif token == '--':
            in_ros_args = False
        elif in_ros_args and token in ('-r', '--remap'):
            rules.append(next(tokens, ''))
        elif in_ros_args and token in ROS_ARGS_WITH_VALUE:
            next(tokens, None)
    remaps = []
    for rule in rules:
        name, separator, _ = rule.partition(':=')
        if not separator:
            continue
        node, colon, rest = name.partition(':')
        if colon and not rest.startswith('//'):  # not rostopic://
            if node != node_name:
                continue
            rule, name = rule[len(node) + 1:], rest
        if not name.startswith('__'):
            remaps += ['-r', rule]
    return remaps


def find_gscam():
    """Return the path of the installed gscam_node executable."""
    return os.path.join(get_package_prefix('gscam'), 'lib', 'gscam', 'gscam_node')


def _pdeathsig_hook():
    # Resolved in the parent so the child only makes one libc call between
    # fork and exec: if the supervisor dies without stopping the child (for
    # example SIGKILL), the kernel sends the child SIGTERM, so no orphaned
    # gscam keeps the device open. The parent is the forking thread, which is
    # the executor thread.
    try:
        prctl = ctypes.CDLL(None, use_errno=True).prctl
    except (OSError, AttributeError):
        return None
    return lambda: prctl(PR_SET_PDEATHSIG, int(signal.SIGTERM))


class ChildProcess:
    """One restartable child process in its own session (only the supervisor signals it)."""

    def __init__(self, command):
        """Store the command; nothing is started yet."""
        self.command = list(command)
        self._proc = None
        self._preexec = _pdeathsig_hook()

    def start(self):
        """Start the command; raise OSError if it cannot be executed."""
        self._proc = None
        self._proc = subprocess.Popen(
            self.command, start_new_session=True, preexec_fn=self._preexec)

    @property
    def pid(self):
        """Return the pid of the last started process, or None."""
        return self._proc.pid if self._proc is not None else None

    @property
    def returncode(self):
        """Return the exit status of the last process (negative: signal), or None."""
        return self._proc.returncode if self._proc is not None else None

    def running(self):
        """Return True while the last started process has not exited (reaps it)."""
        return self._proc is not None and self._proc.poll() is None

    def signal(self, sig):
        """Send sig to the process if it is still running."""
        if self.running():
            self._proc.send_signal(sig)

    def stop(self, timeout_s):
        """Send SIGINT, wait up to timeout_s, then SIGKILL; return once the process is gone."""
        if not self.running():
            return
        self._proc.send_signal(signal.SIGINT)
        try:
            self._proc.wait(timeout_s)
        except subprocess.TimeoutExpired:
            self._proc.kill()
            self._proc.wait()


class StreamSupervisor(Node):
    """Keep one gscam child streaming; restart it whenever camera_info stops."""

    def __init__(self, clock=time.monotonic, argv=None, **kwargs):
        """
        Declare and validate parameters; the first timer tick starts gscam.

        argv holds the global arguments given to rclpy.init() (default
        sys.argv); their topic remaps are passed to gscam with those of cli_args.
        """
        super().__init__('insta360_stream_supervisor', **kwargs)
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))
        p = {name: self.get_parameter(name).value for name in PARAMETERS}
        errors = supervisor_parameter_errors(p)
        executable = p['gscam_executable']
        if not errors and not executable:
            try:
                executable = find_gscam()
            except PackageNotFoundError:
                errors.append("gscam_executable='': the gscam package is not installed")
        if not errors and not (os.path.isfile(executable) and os.access(executable, os.X_OK)):
            errors.append(f'gscam_executable={executable!r}: not an executable file')
        if not errors and not os.path.isfile(p['gscam_params_file']):
            errors.append(f'gscam_params_file={p["gscam_params_file"]!r}: file not found')
        if errors:
            for error in errors:
                self.get_logger().fatal(f'invalid start-up parameter {error}')
            super().destroy_node()
            raise StartupError(errors)

        self._stop_timeout_s = p['stop_timeout_s']
        self._monotonic = clock  # Node._clock is rclpy's ROS clock
        self._watchdog = StreamWatchdog(
            stale_timeout_s=p['stale_timeout_s'], startup_grace_s=p['startup_grace_s'],
            restart_delay_s=p['restart_delay_s'], stop_timeout_s=p['stop_timeout_s'],
            report_period_s=REPORT_PERIOD_S, clock=clock)
        # rcl applies the first matching rule, and node arguments before global ones.
        remaps = forwarded_remaps(kwargs.get('cli_args') or [], self.get_name())
        if kwargs.get('use_global_arguments', True):
            remaps += forwarded_remaps(sys.argv if argv is None else argv, self.get_name())
        self._child = ChildProcess(gscam_command(
            executable, p['gscam_params_file'], self.get_namespace(), remaps=remaps))
        self._xu = UvcExtensionControl(p['device']) if p['disable_camera_ai'] else None
        self._clear_bits = tuple(p['clear_bits'])
        self._focus = p['focus_absolute']
        self._focus_device = V4l2Device(p['device']) if self._focus != -1 else None
        self._report = True
        self._duplicate_t = None
        self._camera_info = self.create_subscription(
            CameraInfo, 'camera/camera_info', self._on_camera_info, qos_profile_sensor_data)
        self.create_timer(CHECK_PERIOD_S, self._on_timer)
        self.get_logger().info(
            f'supervising {executable} as {self._camera_fqn()} with {p["gscam_params_file"]}'
            + (f' and remaps {" ".join(remaps[1::2])}' if remaps else '')
            + f': restart when no {self._camera_info.topic_name} for '
            f'{p["startup_grace_s"]:g} s after a start or {p["stale_timeout_s"]:g} s afterwards')
        if self._xu is None:
            self.get_logger().info(
                'disable_camera_ai is false: camera AI/gesture is left as it is, '
                'so a palm gesture can move the head')
        else:
            self.get_logger().info(
                f'clearing camera AI/gesture bits {list(self._clear_bits)} on {p["device"]} '
                'before every gscam start')
        if self._focus_device is None:
            self.get_logger().info(
                'focus_absolute is -1: autofocus is left as it is, so camera_info '
                'intrinsics may not match the image')
        else:
            self.get_logger().info(
                f'locking focus at focus_absolute={self._focus} (autofocus off) on '
                f'{p["device"]} before every gscam start')

    def _camera_fqn(self):
        return self.get_namespace().rstrip('/') + '/' + CAMERA_NODE_NAME

    def _log(self, message, warning=False):
        # Failure cycles are reported in full once, then at most every
        # REPORT_PERIOD_S while the stream stays down; the rest goes to debug.
        logger = self.get_logger()
        if not self._report:
            logger.debug(message)
        elif warning:
            logger.warning(message)
        else:
            logger.info(message)

    def _on_camera_info(self, _msg):
        if not self._watchdog.on_camera_info():
            return
        restarts = self._watchdog.recovered()
        self._report = True
        if restarts:
            self.get_logger().info(f'stream recovered after {restarts} restart(s)')
        else:
            self.get_logger().info('stream up: camera_info is arriving')

    def _check_publishers(self):
        # A second camera_info publisher (another gscam, a bag replay) keeps
        # the watchdog fed while this gscam is stalled.
        topic = self._camera_info.topic_name
        count = self.count_publishers(topic)
        t = self._monotonic()
        if count > 1 and (self._duplicate_t is None
                          or t - self._duplicate_t >= REPORT_PERIOD_S):
            self._duplicate_t = t
            self.get_logger().warning(
                f'{count} publishers on {topic}: camera_info from another source can hide '
                f'a stalled gscam, so stream liveness may be wrong '
                f'(repeated at most every {REPORT_PERIOD_S:g} s)')

    def _switch_camera_ai_off(self):
        # The camera turns AI/gesture back on at every power-up. A
        # replug always ends in a start, so clearing the bits before each
        # start covers it; a failure here is retried before the next start.
        if self._xu is None:
            return
        self._log_level(*disable_camera_ai(self._xu, self._clear_bits))

    def _lock_focus(self):
        # Same pattern as the AI switch-off: the camera may turn autofocus on
        # again after a power-up, and a focus write made before the stream
        # opens holds.
        if self._focus_device is None:
            return
        self._log_level(*lock_focus(self._focus_device, self._focus))

    def _log_level(self, level, message):
        logger = self.get_logger()
        if level == WARNING:
            self._log(message, warning=True)
        elif level == ERROR:
            logger.error(message, throttle_duration_sec=REPORT_PERIOD_S)
        elif level == DEBUG:
            logger.debug(message)
        else:
            logger.info(message)

    def _on_timer(self):
        self._check_publishers()
        watchdog = self._watchdog
        action = watchdog.update(self._child.running())
        if action == START:
            self._switch_camera_ai_off()
            self._lock_focus()
            try:
                self._child.start()
            except OSError as error:
                # Not running: the next update reports EXITED and retries later.
                self.get_logger().error(
                    f'cannot start {self._child.command[0]}: {error}',
                    throttle_duration_sec=REPORT_PERIOD_S)
                return
            self._log(f'started gscam as {self._camera_fqn()} (pid {self._child.pid})')
        elif action in (INTERRUPT, EXITED):
            self._report = watchdog.report_due()
            if action == EXITED and self._child.returncode is None:
                detail = f'{watchdog.reason}: it could not be started'
            elif action == EXITED:
                detail = f'{watchdog.reason} with status {self._child.returncode}'
            else:
                detail = f'{watchdog.reason}; sending SIGINT to gscam (pid {self._child.pid})'
                self._child.signal(signal.SIGINT)
            self._log(
                f'{detail}; restarting in {watchdog.restart_delay_s:g} s '
                f'(restart {watchdog.failures} since the stream was last up; '
                f'repeats are logged at most every {REPORT_PERIOD_S:g} s)', warning=True)
        elif action == KILL:
            self._log(f'gscam (pid {self._child.pid}) ignored SIGINT for '
                      f'{watchdog.stop_timeout_s:g} s; sending SIGKILL', warning=True)
            self._child.signal(signal.SIGKILL)

    def destroy_node(self):
        """Stop the child before destroying the node."""
        self._child.stop(self._stop_timeout_s)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = StreamSupervisor(argv=args)
    except (StartupError, ParameterException) as error:
        # StartupError was already logged per parameter; a type mismatch was not.
        if not isinstance(error, StartupError):
            rclpy.logging.get_logger('insta360_stream_supervisor').fatal(
                f'invalid start-up parameter: {error}')
        rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
