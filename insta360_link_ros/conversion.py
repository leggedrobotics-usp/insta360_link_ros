"""
Radian to V4L2 device-unit conversion, limit clamping and command validation.

Pure Python: no ROS and no device access, so it is unit-testable anywhere.

Conventions:
- Device (V4L2) angles: +pan turns the camera right, +tilt looks up, in
  arc seconds (3600 units per degree), with a device step of 3600.
- Joint angles (REP-103, radians): yaw = -pan, pitch = -tilt, so both
  joints default to sign -1.
- Limits are expressed in device degrees (the vendor guide's convention):
  pan -145..+145, tilt -45..+90.
"""

from dataclasses import dataclass
import math

PAN_JOINT = 'insta360_pan_joint'
TILT_JOINT = 'insta360_tilt_joint'
JOINT_NAMES = (PAN_JOINT, TILT_JOINT)


def round_to_step(value, step):
    """Round a device value to the nearest multiple of step, halves away from zero."""
    n = math.floor(abs(value) / step + 0.5)
    return int(math.copysign(n * step, value))


@dataclass(frozen=True)
class AxisConversion:
    """
    Map one joint (radians, REP-103) to one V4L2 control (device units).

    device = round_to_step(sign * degrees(joint) * units_per_degree, step),
    then clamped to [min_deg, max_deg] (device degrees). device_min_deg and
    device_max_deg are the hardware range reported by the descriptor; they
    bound where the head can physically be (for example the park pose).
    """

    name: str
    min_deg: float
    max_deg: float
    sign: int = -1
    units_per_degree: float = 3600.0
    step: int = 3600
    device_min_deg: float = None
    device_max_deg: float = None

    def __post_init__(self):
        if self.sign not in (-1, 1):
            raise ValueError(f'{self.name}: sign must be -1 or +1, got {self.sign}')
        if not self.units_per_degree > 0 or not self.step > 0:
            raise ValueError(f'{self.name}: units_per_degree and step must be positive')
        if not self.min_deg < self.max_deg:
            raise ValueError(f'{self.name}: min_deg must be below max_deg')
        if self.device_min_deg is None:
            object.__setattr__(self, 'device_min_deg', self.min_deg)
        if self.device_max_deg is None:
            object.__setattr__(self, 'device_max_deg', self.max_deg)
        if self.device_min_deg > self.min_deg or self.device_max_deg < self.max_deg:
            raise ValueError(f'{self.name}: limits must lie inside the device range')
        if self.min_units > self.max_units:
            raise ValueError(f'{self.name}: no device step lies inside the limits')

    @property
    def min_units(self):
        """Lowest allowed device value (a multiple of step, inside min_deg)."""
        return math.ceil(self.min_deg * self.units_per_degree / self.step) * self.step

    @property
    def max_units(self):
        """Highest allowed device value (a multiple of step, inside max_deg)."""
        return math.floor(self.max_deg * self.units_per_degree / self.step) * self.step

    def to_device(self, joint_rad):
        """Convert a joint angle to (device_units, clamped)."""
        units = round_to_step(
            self.sign * math.degrees(joint_rad) * self.units_per_degree, self.step)
        if units > self.max_units:
            return self.max_units, True
        if units < self.min_units:
            return self.min_units, True
        return units, False

    def to_joint(self, units):
        """Convert device units back to a joint angle in radians."""
        return self.sign * math.radians(units / self.units_per_degree)

    def device_joint_range(self):
        """Return the hardware range as (low, high) joint angles in radians."""
        a = self.sign * math.radians(self.device_min_deg)
        b = self.sign * math.radians(self.device_max_deg)
        return min(a, b), max(a, b)


class CommandError(ValueError):
    """A PTZ command that must be rejected as a whole."""


def parse_command(names, positions, known=JOINT_NAMES):
    """
    Validate a JointState-style command.

    Return (targets, unknown): targets maps known joint names to finite
    positions in radians; unknown lists the ignored names. Raise
    CommandError for a malformed message (length mismatch, NaN or infinite
    position, or a duplicated PTZ joint), in which case nothing is applied.
    """
    names = list(names)
    positions = list(positions)
    if len(names) != len(positions):
        raise CommandError(
            f'name and position lengths differ ({len(names)} != {len(positions)})')
    for name, position in zip(names, positions):
        if not math.isfinite(position):
            raise CommandError(f'non-finite position {position} for {name!r}')
    targets = {}
    unknown = []
    for name, position in zip(names, positions):
        if name not in known:
            unknown.append(name)
        elif name in targets:
            raise CommandError(f'joint {name!r} appears more than once')
        else:
            targets[name] = float(position)
    return targets, unknown
