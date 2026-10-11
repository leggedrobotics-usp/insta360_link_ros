"""
Minimal V4L2 control access through fcntl.ioctl.

The device is opened lazily, on the first control access, and never at
construction. Opening the node does not start a stream, and control writes
from this process do not disturb gscam's stream.
"""

import fcntl
import os
import struct

V4L2_CID_PAN_ABSOLUTE = 0x009A0908   # -522000..522000, step 3600 (arc seconds)
V4L2_CID_TILT_ABSOLUTE = 0x009A0909  # -324000..360000, step 3600 (arc seconds)
V4L2_CID_ZOOM_ABSOLUTE = 0x009A090D  # 100..400
V4L2_CID_FOCUS_ABSOLUTE = 0x009A090A  # 0..100
V4L2_CID_FOCUS_AUTO = 0x009A090C      # focus_automatic_continuous, bool

VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C

# struct v4l2_control { __u32 id; __s32 value; }
_V4L2_CONTROL = struct.Struct('=Ii')


class V4l2Device:
    """A V4L2 video node used only for control reads and writes."""

    def __init__(self, path, opener=os.open, closer=os.close, ioctl=fcntl.ioctl):
        """Remember the path; opener, closer and ioctl are injectable for tests."""
        self.path = path
        self._opener = opener
        self._closer = closer
        self._ioctl = ioctl
        self._fd = None

    @property
    def is_open(self):
        """Return True while a file descriptor is held."""
        return self._fd is not None

    def open(self):
        """Open the node if it is not open yet; raise OSError on failure."""
        if self._fd is None:
            self._fd = self._opener(self.path, os.O_RDWR | os.O_NONBLOCK)

    def close(self):
        """Close the node; ignore errors from a vanished device."""
        if self._fd is not None:
            fd, self._fd = self._fd, None
            try:
                self._closer(fd)
            except OSError:
                pass

    def set_control(self, control_id, value):
        """Write one control with VIDIOC_S_CTRL; raise OSError on failure."""
        self.open()
        buf = bytearray(_V4L2_CONTROL.pack(control_id, int(value)))
        self._ioctl(self._fd, VIDIOC_S_CTRL, buf, True)

    def get_control(self, control_id):
        """Read one control with VIDIOC_G_CTRL; raise OSError on failure."""
        self.open()
        buf = bytearray(_V4L2_CONTROL.pack(control_id, 0))
        self._ioctl(self._fd, VIDIOC_G_CTRL, buf, True)
        return _V4L2_CONTROL.unpack(buf)[1]


class MockV4l2Device:
    """Stand-in for V4l2Device without a camera: stores the written controls."""

    path = 'mock'
    is_open = True

    def __init__(self):
        """Start with every control at 0."""
        self.controls = {}

    def open(self):
        """Do nothing; there is no device to open."""

    def close(self):
        """Do nothing; there is no device to close."""

    def set_control(self, control_id, value):
        """Store one control value."""
        self.controls[control_id] = int(value)

    def get_control(self, control_id):
        """Return the stored value, 0 if never written."""
        return self.controls.get(control_id, 0)


def lock_focus(device, value):
    """
    Switch continuous autofocus off and set focus_absolute to value.

    Intrinsic calibration is only valid at a fixed focus, and the camera turns
    autofocus on at power-up. Return (level, message) for the
    caller to log, with the levels of uvc_xu; never raise for device problems.
    An absent device or a failed ioctl is a WARNING (the next start retries), a
    read-back that differs from the write an ERROR. The device is closed again.
    """
    from insta360_link_ros.uvc_xu import DEBUG, ERROR, INFO, WARNING
    try:
        before = (device.get_control(V4L2_CID_FOCUS_AUTO),
                  device.get_control(V4L2_CID_FOCUS_ABSOLUTE))
        if before == (0, value):
            return DEBUG, f'focus already locked at focus_absolute={value}'
        device.set_control(V4L2_CID_FOCUS_AUTO, 0)
        device.set_control(V4L2_CID_FOCUS_ABSOLUTE, value)
        after = (device.get_control(V4L2_CID_FOCUS_AUTO),
                 device.get_control(V4L2_CID_FOCUS_ABSOLUTE))
    except OSError as error:
        return WARNING, (f'cannot lock focus on {device.path}: {error}; '
                         'retrying before the next gscam start')
    finally:
        device.close()
    if after != (0, value):
        return ERROR, (f'focus not locked: wrote autofocus=0 focus_absolute={value}, '
                       f'read back autofocus={after[0]} focus_absolute={after[1]}')
    return INFO, (f'focus locked: autofocus {before[0]} -> 0, focus_absolute '
                  f'{before[1]} -> {value}')
