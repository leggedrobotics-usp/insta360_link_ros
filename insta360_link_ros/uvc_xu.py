"""
Switch the Insta360 Link's AI, gesture and tracking functions off without the SDK.

The switches are one 2-byte little-endian bitmask in UVC extension unit 9,
selector 27: bit n is the vendor SDK's ExtendFuction n (4 Ai, the gesture
master; 6 EnableStartupSetting; 7 EnableSingleTapTracking; 8 EnableTracking).
The SDK reads the mask and writes it back with bits cleared (GET_CUR 50 00,
SET_CUR 40 00 turns Ai off), measured with usbmon. The same read-modify-write
goes here through the uvcvideo driver (UVCIOC_CTRL_QUERY), which, unlike the
SDK, resets no other USB device.
The camera turns Ai back on at every power-up, so the stream supervisor
repeats it before every gscam start.
"""

import ctypes
import fcntl
import os

XU_UNIT = 9
XU_SELECTOR = 27
MASK_SIZE = 2
MASK_BITS = 8 * MASK_SIZE

BIT_AI = 4
BIT_STARTUP_SETTING = 6
BIT_SINGLE_TAP_TRACKING = 7
BIT_TRACKING = 8
DEFAULT_CLEAR_BITS = (BIT_AI, BIT_SINGLE_TAP_TRACKING, BIT_TRACKING)

# UVC request codes (UVC 1.5, table A-8) and GET_INFO capability bits (4.1.2).
UVC_SET_CUR = 0x01
UVC_GET_CUR = 0x81
UVC_GET_LEN = 0x85
UVC_GET_INFO = 0x86
INFO_GET = 0x01
INFO_SET = 0x02

# Log levels returned by disable_camera_ai.
DEBUG = 'debug'
INFO = 'info'
WARNING = 'warning'
ERROR = 'error'


class UvcXuControlQuery(ctypes.Structure):
    """struct uvc_xu_control_query (linux/uvcvideo.h)."""

    _fields_ = [('unit', ctypes.c_uint8),
                ('selector', ctypes.c_uint8),
                ('query', ctypes.c_uint8),
                ('size', ctypes.c_uint16),
                ('data', ctypes.POINTER(ctypes.c_uint8))]


# _IOWR('u', 0x21, struct uvc_xu_control_query): 0xc0107521 on 64-bit hosts.
UVCIOC_CTRL_QUERY = ((3 << 30) | (ctypes.sizeof(UvcXuControlQuery) << 16)
                     | (ord('u') << 8) | 0x21)


def cleared_mask(mask, bits):
    """Return mask with the given bit numbers cleared and every other bit kept."""
    for bit in bits:
        if not 0 <= bit < MASK_BITS:
            raise ValueError(f'bit {bit} is outside the {MASK_BITS}-bit mask')
        mask &= ~(1 << bit)
    return mask


def format_mask(mask):
    """Return the mask as 0x followed by four hex digits."""
    return f'0x{mask:04x}'


class UnexpectedControl(Exception):
    """The control does not look like the measured AI/gesture mask; nothing was written."""


class UvcExtensionControl:
    """
    One extension-unit control of a UVC video node.

    Every read_mask/write_mask opens the node and closes it again, so no file
    descriptor outlives a replug. opener, closer and ioctl are injectable for
    tests; ioctl receives a UvcXuControlQuery whose data it fills in.
    """

    def __init__(self, path, unit=XU_UNIT, selector=XU_SELECTOR,
                 opener=os.open, closer=os.close, ioctl=fcntl.ioctl):
        """Remember the path; nothing is opened yet."""
        self.path = path
        self.unit = unit
        self.selector = selector
        self._opener = opener
        self._closer = closer
        self._ioctl = ioctl

    def _query(self, fd, request, size, payload=b''):
        data = (ctypes.c_uint8 * size)(*payload)
        self._ioctl(fd, UVCIOC_CTRL_QUERY,
                    UvcXuControlQuery(self.unit, self.selector, request, size, data))
        return bytes(data)

    def _checked(self, fd):
        # Never read or write a control whose size or capabilities differ from
        # the measured ones (GET_LEN 2, GET_INFO 0x03): it is not the AI mask.
        length = int.from_bytes(self._query(fd, UVC_GET_LEN, 2), 'little')
        info = self._query(fd, UVC_GET_INFO, 1)[0]
        if length != MASK_SIZE or info & (INFO_GET | INFO_SET) != INFO_GET | INFO_SET:
            raise UnexpectedControl(
                f'XU unit {self.unit} selector {self.selector} on {self.path} has '
                f'GET_LEN {length} and GET_INFO 0x{info:02x}; expected GET_LEN {MASK_SIZE} '
                f'with GET and SET (0x{INFO_GET | INFO_SET:02x})')

    def _run(self, action):
        fd = self._opener(self.path, os.O_RDWR | os.O_NONBLOCK)
        try:
            self._checked(fd)
            return action(fd)
        finally:
            try:
                self._closer(fd)
            except OSError:
                pass

    def read_mask(self):
        """Return the mask; raise OSError or UnexpectedControl."""
        return self._run(self._read)

    def write_mask(self, mask):
        """Write the mask and return the value read back; raise OSError or UnexpectedControl."""
        def write(fd):
            self._query(fd, UVC_SET_CUR, MASK_SIZE, mask.to_bytes(MASK_SIZE, 'little'))
            return self._read(fd)
        return self._run(write)

    def _read(self, fd):
        return int.from_bytes(self._query(fd, UVC_GET_CUR, MASK_SIZE), 'little')


def disable_camera_ai(control, bits):
    """
    Clear bits in the camera's AI/gesture mask if any of them is set.

    Return (level, message) for the caller to log; never raise for device
    problems. An absent device or a failed ioctl is a WARNING (the next start
    retries), an unexpected control or a write that did not take an ERROR.
    """
    try:
        before = control.read_mask()
        wanted = cleared_mask(before, bits)
        if wanted == before:
            return DEBUG, f'camera AI/gesture already off: mask {format_mask(before)}'
        after = control.write_mask(wanted)
    except UnexpectedControl as error:
        return ERROR, f'camera AI/gesture not switched off: {error}'
    except OSError as error:
        return WARNING, (f'cannot switch camera AI/gesture off on {control.path}: {error}; '
                         'retrying before the next gscam start')
    if cleared_mask(after, bits) != after:
        return ERROR, (f'camera AI/gesture still on: mask {format_mask(before)}, wrote '
                       f'{format_mask(wanted)}, read back {format_mask(after)}')
    return INFO, (f'camera AI/gesture disabled: mask {format_mask(before)} -> '
                  f'{format_mask(after)}')
