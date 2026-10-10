"""
Start-up parameter validation for the PTZ, teleop and stream supervisor nodes.

Pure Python: each check returns a list of messages of the form
'<parameter>=<value>: <reason>', empty when the parameters are valid. The
nodes log every message as FATAL and exit non-zero.
"""

import array
import math

from insta360_link_ros.uvc_xu import MASK_BITS

# rclpy may return array parameters as array.array.
SEQUENCES = (list, tuple, array.array)

# Pan and tilt limits are checked only against the configured
# <axis>.device_range_deg, so a newer firmware range is a config change.
# The zoom range has no parameter: descriptor 100..400,
# firmware v1.4.5.8.
AXES = ('pan', 'tilt')
DESCRIPTOR_ZOOM = (100, 400)


class StartupError(ValueError):
    """Invalid start-up parameters; the message lists every problem."""

    def __init__(self, errors):
        """Keep the individual messages in errors."""
        super().__init__('; '.join(errors))
        self.errors = list(errors)


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _finite(value):
    return _number(value) and math.isfinite(value)


def _message(name, value, reason):
    return f'{name}={value!r}: {reason}'


def check_positive(p, name, errors):
    """Require a finite value above zero."""
    if not (_finite(p[name]) and p[name] > 0):
        errors.append(_message(name, p[name], 'must be a finite number > 0'))


def check_non_negative(p, name, errors):
    """Require a finite value of zero or more."""
    if not (_finite(p[name]) and p[name] >= 0):
        errors.append(_message(name, p[name], 'must be a finite number >= 0'))


def check_ordered_pair(p, name, errors):
    """Require [low, high] with finite values and low < high; return it or None."""
    value = p[name]
    if isinstance(value, SEQUENCES):
        value = list(value)
    if (not isinstance(value, list) or len(value) != 2
            or not all(_finite(v) for v in value)):
        errors.append(_message(name, value, 'must be two finite numbers [low, high]'))
        return None
    if not value[0] < value[1]:
        errors.append(_message(name, value, 'low must be below high'))
        return None
    return value


def ptz_parameter_errors(p):
    """Return the problems in the insta360_ptz parameters (PARAMETERS keys plus zoom)."""
    errors = []
    if not isinstance(p['device'], str) or not p['device']:
        errors.append(_message('device', p['device'], 'must be a non-empty path'))
    check_positive(p, 'publish_rate_hz', errors)
    check_positive(p, 'stream_gap_s', errors)
    for name in ('wake_delay_s', 'retry_period_s', 'zoom_bound_s'):
        check_non_negative(p, name, errors)
    for name in ('home_pan_rad', 'home_tilt_rad'):
        if not _finite(p[name]):
            errors.append(_message(name, p[name], 'must be finite'))
    if not (isinstance(p['step_units'], int) and p['step_units'] > 0):
        errors.append(_message('step_units', p['step_units'], 'must be an integer > 0'))
    for axis in AXES:
        sign = f'{axis}.sign'
        if p[sign] not in (-1, 1) or isinstance(p[sign], bool):
            errors.append(_message(sign, p[sign], 'must be -1 or 1'))
        check_positive(p, f'{axis}.units_per_degree', errors)
        check_positive(p, f'{axis}.speed_deg_s', errors)
        check_non_negative(p, f'{axis}.start_latency_s', errors)
        check_non_negative(p, f'{axis}.settle_margin_s', errors)
        limits = check_ordered_pair(p, f'{axis}.limits_deg', errors)
        device_range = check_ordered_pair(p, f'{axis}.device_range_deg', errors)
        if limits and device_range and not (
                device_range[0] <= limits[0] and limits[1] <= device_range[1]):
            errors.append(_message(
                f'{axis}.limits_deg', limits,
                f'must lie inside {axis}.device_range_deg {device_range}'))
    zoom_limits = p['zoom_limits']
    if isinstance(zoom_limits, SEQUENCES):
        zoom_limits = list(zoom_limits)
    if (not isinstance(zoom_limits, list) or len(zoom_limits) != 2
            or not all(isinstance(v, int) and not isinstance(v, bool) for v in zoom_limits)
            or not DESCRIPTOR_ZOOM[0] <= zoom_limits[0] < zoom_limits[1] <= DESCRIPTOR_ZOOM[1]):
        errors.append(_message(
            'zoom_limits', zoom_limits,
            f'must be two integers {DESCRIPTOR_ZOOM[0]} <= low < high <= {DESCRIPTOR_ZOOM[1]}'))
    if not isinstance(p['zoom'], int) or isinstance(p['zoom'], bool):
        errors.append(_message('zoom', p['zoom'], 'must be an integer (-1 = untouched)'))
    calibrated = p['calibrated_zoom']
    if (isinstance(calibrated, bool) or not isinstance(calibrated, int)
            or not DESCRIPTOR_ZOOM[0] <= calibrated <= DESCRIPTOR_ZOOM[1]):
        errors.append(_message(
            'calibrated_zoom', calibrated,
            f'must be an integer {DESCRIPTOR_ZOOM[0]}..{DESCRIPTOR_ZOOM[1]}'))
    return errors


def teleop_parameter_errors(p):
    """Return the problems in the insta360_teleop parameters."""
    errors = []
    for name in ('pan_rate_deg_s', 'tilt_rate_deg_s', 'max_input',
                 'publish_rate_hz', 'input_timeout_s'):
        check_positive(p, name, errors)
    for name in ('deadband', 'stop_compensation_s', 'zoom_rate'):
        check_non_negative(p, name, errors)
    if (_finite(p['deadband']) and p['deadband'] >= 0
            and _finite(p['max_input']) and p['max_input'] > 0
            and p['deadband'] >= p['max_input']):
        errors.append(_message(
            'deadband', p['deadband'], 'must be smaller than max_input'))
    check_ordered_pair(p, 'pan_limits_deg', errors)
    check_ordered_pair(p, 'tilt_limits_deg', errors)
    return errors


def supervisor_parameter_errors(p):
    """Return the problems in the stream supervisor parameters."""
    errors = []
    check_positive(p, 'stale_timeout_s', errors)
    check_positive(p, 'startup_grace_s', errors)
    check_non_negative(p, 'restart_delay_s', errors)
    check_non_negative(p, 'stop_timeout_s', errors)
    if not isinstance(p['gscam_params_file'], str) or not p['gscam_params_file']:
        errors.append(_message('gscam_params_file', p['gscam_params_file'],
                               'must name the gscam parameter file (set by stream.launch.py)'))
    if p['disable_camera_ai']:
        bits = p['clear_bits']
        if isinstance(bits, SEQUENCES):
            bits = list(bits)
        if (not isinstance(bits, list) or not bits
                or not all(isinstance(b, int) and not isinstance(b, bool) and 0 <= b < MASK_BITS
                           for b in bits)):
            errors.append(_message(
                'clear_bits', bits, f'must be one or more bit numbers 0..{MASK_BITS - 1}'))
        if not isinstance(p['device'], str) or not p['device']:
            errors.append(_message(
                'device', p['device'],
                'must name the V4L2 device when disable_camera_ai is true '
                '(set by stream.launch.py)'))
    focus = p['focus_absolute']
    if isinstance(focus, bool) or not isinstance(focus, int) or not (
            focus == -1 or 0 <= focus <= 100):
        errors.append(_message('focus_absolute', focus, 'must be -1 (autofocus) or 0..100'))
    elif focus != -1 and not p['disable_camera_ai'] and (
            not isinstance(p['device'], str) or not p['device']):
        errors.append(_message(
            'device', p['device'],
            'must name the V4L2 device when focus_absolute is not -1 (set by stream.launch.py)'))
    return errors
