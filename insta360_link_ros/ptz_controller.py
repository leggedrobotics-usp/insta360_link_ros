"""
PTZ command state, wake handling, motion estimate and the moving flag.

Pure Python with an injectable clock: no ROS and no device access. The node
feeds it events (commands, camera_info arrivals, write results) and asks it
which device writes are due, what the estimated joint state is, and whether
the camera may be moving.

Camera behaviour this models:
- PTZ writes are ignored while no stream is open, and the head may park
  6-12 s after the last stream closes.
- On stream open the head restores its previous pose for about 2.3 s and
  overrides writes sent in that window, so the last accepted command is
  re-sent once the wake delay (default 2.5 s) has passed.
- Readback echoes the setpoint, so the joint state is an estimate: it holds
  for the start latency, then moves linearly and reaches the target exactly
  at the motion bound, never earlier.
"""

from collections import namedtuple
from dataclasses import dataclass
import math
import time

ZOOM = 'zoom'

# A due device write: control is a joint name or ZOOM, value is in device units.
Write = namedtuple('Write', ['control', 'value'])

# A clamped command: requested and applied are radians (joints) or zoom units.
Clamp = namedtuple('Clamp', ['control', 'requested', 'applied'])


@dataclass(frozen=True)
class MotionModel:
    """
    Per-axis motion model used for the estimate and the motion bound.

    bound(d) = start_latency_s + d / speed_deg_s + settle_margin_s, with d
    the worst-case angular distance of the head from the target.
    """

    speed_deg_s: float
    start_latency_s: float
    settle_margin_s: float

    def __post_init__(self):
        if not self.speed_deg_s > 0:
            raise ValueError('speed_deg_s must be positive')
        if self.start_latency_s < 0 or self.settle_margin_s < 0:
            raise ValueError('start_latency_s and settle_margin_s must not be negative')

    def bound(self, distance_rad):
        """Return the time from a write until the head has surely settled."""
        return (self.start_latency_s + math.degrees(abs(distance_rad)) / self.speed_deg_s
                + self.settle_margin_s)


class _Axis:
    """State of one pan or tilt axis."""

    def __init__(self, conversion, model):
        self.conversion = conversion
        self.model = model
        self.target_units = None  # last accepted setpoint, device units
        self.pending = False      # accepted or re-send due, not yet written successfully
        self.attempt_t = None     # time of the last failed attempt while pending
        self.modeled = False      # False: the physical pose is unknown
        self.from_rad = 0.0
        self.to_rad = 0.0
        self.write_t = -math.inf
        self.end_t = -math.inf

    def estimate(self, t):
        if t >= self.end_t:
            return self.to_rad
        start = self.write_t + self.model.start_latency_s
        if t <= start:
            return self.from_rad
        return self.from_rad + (self.to_rad - self.from_rad) * (t - start) / (self.end_t - start)

    def freeze(self, t):
        position = self.estimate(t)
        self.from_rad = self.to_rad = position
        self.write_t = self.end_t = t

    def start_motion(self, t):
        target = self.conversion.to_joint(self.target_units)
        if not self.modeled:
            # Unknown pose (start-up, after a park or a failed write): assume the
            # head may be anywhere in its hardware range.
            low, high = self.conversion.device_joint_range()
            distance = max(abs(target - low), abs(target - high))
        elif t < self.end_t:
            # Reversal or retarget mid-move: the head is somewhere between the
            # previous segment's endpoints, not necessarily at the estimate.
            distance = max(abs(target - self.from_rad), abs(target - self.to_rad))
        else:
            distance = abs(target - self.to_rad)
        self.from_rad = self.estimate(t)
        self.to_rad = target
        self.write_t = t
        self.end_t = t + self.model.bound(distance)
        self.modeled = True


class PtzController:
    """Own the desired PTZ command and derive device writes and the estimate from it."""

    def __init__(self, axes, wake_delay_s=2.5, stream_gap_s=1.0, retry_period_s=1.0,
                 zoom_limits=(100, 400), zoom_bound_s=1.0, clock=time.monotonic):
        """
        Create the controller.

        axes maps a joint name to (AxisConversion, MotionModel). clock returns
        monotonic seconds; tests inject a fake one.
        """
        self._axes = {name: _Axis(conv, model) for name, (conv, model) in axes.items()}
        self._wake_delay_s = wake_delay_s
        self._stream_gap_s = stream_gap_s
        self._retry_period_s = retry_period_s
        self._zoom_limits = (int(zoom_limits[0]), int(zoom_limits[1]))
        self._zoom_bound_s = zoom_bound_s
        self._clock = clock
        self._last_info_t = None
        self._open_t = None       # stream-open time; None while no stream is open
        self._resent = False      # wake re-send done for the current stream
        self._zoom_target = None
        self._zoom_pending = False
        self._zoom_attempt_t = None
        self._zoom_end_t = -math.inf

    @property
    def joint_names(self):
        """Return the joint names in a stable order."""
        return list(self._axes)

    # --- stream tracking -------------------------------------------------

    def _update_stream(self, t):
        if self._open_t is not None and t - self._last_info_t > self._stream_gap_s:
            self._close_stream(t)

    def _close_stream(self, t):
        # The camera may park: every pose becomes unknown and every accepted
        # target is re-sent after the next wake.
        self._open_t = None
        self._resent = False
        for axis in self._axes.values():
            axis.freeze(t)
            axis.modeled = False
            if axis.target_units is not None:
                axis.pending = True
                axis.attempt_t = None
        if self._zoom_target is not None:
            self._zoom_pending = True
            self._zoom_attempt_t = None

    def on_camera_info(self):
        """Record a camera_info arrival; the first one after a gap opens the stream."""
        t = self._clock()
        self._update_stream(t)
        if self._open_t is None:
            self._open_t = t
            self._resent = False
        self._last_info_t = t

    def stream_open(self):
        """Return True while camera_info keeps arriving within the gap."""
        self._update_stream(self._clock())
        return self._open_t is not None

    def _awake(self, t):
        return self._open_t is not None and t >= self._open_t + self._wake_delay_s

    def awake(self):
        """Return True once the wake delay has passed since the stream opened."""
        t = self._clock()
        self._update_stream(t)
        return self._awake(t)

    # --- commands ----------------------------------------------------------

    def accept(self, targets):
        """
        Accept validated joint targets in radians; return the list of Clamps.

        The write is due at once if the camera is awake, otherwise it is
        deferred to the wake re-send.
        """
        clamps = []
        for name, position in targets.items():
            axis = self._axes[name]
            units, clamped = axis.conversion.to_device(position)
            if clamped:
                clamps.append(Clamp(name, position, axis.conversion.to_joint(units)))
            axis.target_units = units
            axis.pending = True
            axis.attempt_t = None
        return clamps

    def set_zoom(self, value):
        """Accept a zoom target in device units; return a Clamp or None."""
        low, high = self._zoom_limits
        applied = min(max(int(value), low), high)
        self._zoom_target = applied
        self._zoom_pending = True
        self._zoom_attempt_t = None
        return Clamp(ZOOM, value, applied) if applied != value else None

    def target(self, name):
        """Return the accepted target of a joint in radians, or None."""
        axis = self._axes[name]
        if axis.target_units is None:
            return None
        return axis.conversion.to_joint(axis.target_units)

    def _retry_due(self, attempt_t, t):
        return attempt_t is None or t - attempt_t >= self._retry_period_s

    def due_writes(self):
        """Return the device writes to perform now; report each with write_result()."""
        t = self._clock()
        self._update_stream(t)
        if not self._awake(t):
            return []
        if not self._resent:
            self._resent = True
            for axis in self._axes.values():
                if axis.target_units is not None:
                    axis.pending = True
            if self._zoom_target is not None:
                self._zoom_pending = True
        writes = [Write(name, axis.target_units) for name, axis in self._axes.items()
                  if axis.pending and self._retry_due(axis.attempt_t, t)]
        if self._zoom_pending and self._retry_due(self._zoom_attempt_t, t):
            writes.append(Write(ZOOM, self._zoom_target))
        return writes

    def write_result(self, control, ok):
        """Report the outcome of a write returned by due_writes()."""
        t = self._clock()
        if control == ZOOM:
            if ok:
                self._zoom_pending = False
                self._zoom_end_t = t + self._zoom_bound_s
            else:
                self._zoom_attempt_t = t
            return
        axis = self._axes[control]
        if ok:
            axis.pending = False
            axis.attempt_t = None
            axis.start_motion(t)
        else:
            # Do not advance toward the failed target; the pose is unknown.
            axis.freeze(t)
            axis.modeled = False
            axis.attempt_t = t

    # --- outputs -------------------------------------------------------------

    def joint_positions(self):
        """Return the estimated joint positions in radians, keyed by joint name."""
        t = self._clock()
        return {name: axis.estimate(t) for name, axis in self._axes.items()}

    def pose_known(self):
        """
        Return, per joint, whether its estimate follows a completed write.

        False from start-up until the first successful write, after a stream
        close (the camera may park) and after a failed write. The pose is then
        unknown: readback cannot replace it, because it echoes the setpoint and
        still reports the park pose after a wake.
        """
        self._update_stream(self._clock())
        return {name: axis.modeled for name, axis in self._axes.items()}

    def moving(self):
        """
        Return True whenever the physical pose may differ from the estimate.

        That is: no stream open, inside the wake delay, a write pending or
        retried, a pose unknown (never commanded since the last wake, or a
        failed write), or a motion bound not yet elapsed.
        """
        t = self._clock()
        self._update_stream(t)
        if not self._awake(t):
            return True
        if not self._resent:
            return True
        if self._zoom_pending or t < self._zoom_end_t:
            return True
        return any(axis.pending or not axis.modeled or t < axis.end_t
                   for axis in self._axes.values())
