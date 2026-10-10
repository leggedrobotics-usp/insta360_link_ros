"""Pure velocity-to-position integration for Insta360 Link teleoperation."""

import math

from insta360_link_ros.conversion import PAN_JOINT
from insta360_link_ros.conversion import TILT_JOINT

PUBLISH_THRESHOLD_RAD = math.radians(0.1)


def _joint_limits(device_limits_deg):
    """Convert ordered device-degree limits to ordered joint-radian limits."""
    low, high = device_limits_deg
    return math.radians(-high), math.radians(-low)


class TeleopIntegrator:
    """Integrate normalized pan and tilt velocity inputs into joint targets."""

    def __init__(self, pan_rate_deg_s=60.0, tilt_rate_deg_s=45.0,
                 max_input=1.0, deadband=0.05, input_timeout_s=0.5,
                 stop_compensation_s=0.4,
                 pan_limits_deg=(-145.0, 145.0),
                 tilt_limits_deg=(-90.0, 100.0)):
        """Store rates and DEVICE-degree limits; all targets are joint radians."""
        self._pan_rate = math.radians(pan_rate_deg_s)
        self._tilt_rate = math.radians(tilt_rate_deg_s)
        self._max_input = max_input
        self._deadband = deadband
        self._timeout = input_timeout_s
        self.set_stop_compensation_s(stop_compensation_s)
        self._limits = {
            PAN_JOINT: _joint_limits(pan_limits_deg),
            TILT_JOINT: _joint_limits(tilt_limits_deg),
        }
        self._seed = {PAN_JOINT: 0.0, TILT_JOINT: 0.0}
        self._target = None
        self._publish_reference = None
        self._input = (0.0, 0.0)
        self._input_t = None
        self._last_step_t = None
        self._needs_seed = True
        self._force_publish = False

    def set_stop_compensation_s(self, value):
        """Set the duration used to pull targets back when an axis stops."""
        if (not isinstance(value, (int, float)) or isinstance(value, bool)
                or not math.isfinite(value) or value < 0):
            raise ValueError('stop_compensation_s must be a finite number >= 0')
        self._stop_compensation_s = float(value)

    def condition_input(self, value):
        """Clamp one input and turn values inside the deadband into zero."""
        value = float(value)
        if not math.isfinite(value):
            return 0.0
        value = min(max(value, -self._max_input), self._max_input)
        return 0.0 if abs(value) <= self._deadband else value

    def update_joint_state(self, positions):
        """Store the latest seed, using zero for each absent or non-finite joint."""
        for name in (PAN_JOINT, TILT_JOINT):
            value = positions.get(name, 0.0)
            self._seed[name] = value if math.isfinite(value) else 0.0

    def set_input(self, angular_z, linear_x, now):
        """Apply a new Twist sample at monotonic time ``now``."""
        self._advance(now)
        new_input = (self.condition_input(angular_z),
                     self.condition_input(linear_x))
        self._compensate_stopped_axes(new_input)
        self._input = new_input
        self._input_t = now
        self._last_step_t = now
        if any(self._input) and self._needs_seed:
            self._target = dict(self._seed)
            self._publish_reference = dict(self._target)
            self._needs_seed = False

    def step(self, now):
        """Integrate to ``now`` and return both targets when publication is due."""
        self._advance(now)
        if self._target is None or self._publish_reference is None:
            return None
        changed = any(
            abs(self._target[name] - self._publish_reference[name])
            > PUBLISH_THRESHOLD_RAD
            for name in (PAN_JOINT, TILT_JOINT))
        if not changed and not self._force_publish:
            return None
        self._publish_reference = dict(self._target)
        self._force_publish = False
        return dict(self._target)

    @property
    def target(self):
        """Return a copy of the current target, or None before the first move."""
        return None if self._target is None else dict(self._target)

    def _advance(self, now):
        if self._last_step_t is not None and now < self._last_step_t:
            raise ValueError('time must not move backwards')
        if self._input_t is None:
            self._last_step_t = now
            return
        end = min(now, self._input_t + self._timeout)
        start = self._last_step_t
        if self._target is not None and end > start:
            dt = end - start
            pan_input, tilt_input = self._input
            rates = {
                PAN_JOINT: pan_input * self._pan_rate,
                TILT_JOINT: -tilt_input * self._tilt_rate,
            }
            for name, rate in rates.items():
                low, high = self._limits[name]
                self._target[name] = min(max(self._target[name] + rate * dt, low), high)
        self._last_step_t = now
        if now >= self._input_t + self._timeout:
            self._compensate_stopped_axes((0.0, 0.0))
            self._input = (0.0, 0.0)
            self._input_t = None
            # Re-seed from joint_states on the next move, so a pose commanded
            # by another source (a Foxglove Publish preset) is not undone.
            self._needs_seed = True

    def _compensate_stopped_axes(self, new_input):
        if self._target is None:
            return
        rates = {
            PAN_JOINT: self._input[0] * self._pan_rate,
            TILT_JOINT: -self._input[1] * self._tilt_rate,
        }
        for name, old_value, new_value in zip(
                (PAN_JOINT, TILT_JOINT), self._input, new_input):
            if old_value == 0.0 or new_value != 0.0:
                continue
            low, high = self._limits[name]
            self._target[name] = min(max(
                self._target[name] - rates[name] * self._stop_compensation_s,
                low), high)
            self._force_publish = True
