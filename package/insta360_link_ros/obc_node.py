"""Insta360 Link camera services around the existing stream and PTZ controller."""

from collections import OrderedDict
import math
import time

from builtin_interfaces.msg import Time
from insta360_link_ros_interfaces import msg, srv
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

from .camera_service import CameraService, image_message, safe_file, spin_camera
from .linux_support import kernel_clock
from .policy import Refused, Request
from .ptz_node import Insta360PtzNode, parse_command


FRAME_TIMEOUT_SECONDS = 1
RECORD_STOP_RETRY_SECONDS = 3


class FramePairs:
    """Pair gscam's two same-stamp messages before publishing either one."""

    def __init__(self):
        self.pending = OrderedDict()

    def add(self, message, kind):
        stamp = message.header.stamp
        key = stamp.sec * 1_000_000_000 + stamp.nanosec
        pair = self.pending.setdefault(key, {})
        pair[kind] = message
        if len(pair) == 2:
            del self.pending[key]
            return key, pair["image"], pair["info"]
        while len(self.pending) > 8:
            self.pending.popitem(last=False)
        return None


class InstaCamera(CameraService, Insta360PtzNode):
    def __init__(self, *, mounts=None, recorder=None, clock_source=kernel_clock, **kwargs):
        super().__init__(**kwargs)
        if self.get_parameter("home_on_start").value:
            self.destroy_node()
            raise Refused("home_on_start must be false for the managed camera service")
        self.latest_frame = None
        self.latest_at = time.monotonic()
        self.retry_camera_stop_at = 0.0
        self.pairs = FramePairs()
        self.init_service("insta360", "insta360_base", (msg, srv), mounts=mounts,
                          recorder=recorder, clock_source=clock_source)
        self.initialize_policy_events()
        self.recover_live_bag()
        self.profile = self.declare_parameter("service_profile", "2160p").value
        self.image_pub = self.create_publisher(
            CompressedImage, "camera/image_raw/compressed", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(
            CameraInfo, "camera/camera_info", qos_profile_sensor_data)
        self.create_subscription(CompressedImage, "_native/image", self.native_frame,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "_native/info", self.native_info,
                                 qos_profile_sensor_data)
        # Keep controller callbacks in one callback group, with the existing PTZ timer.
        self.create_service(srv.PtzCommand, "ptz/execute",
                            self.callback("ptz", self.ptz, "expires_at_monotonic"))

    def native_frame(self, image):
        self.publish_pair(self.pairs.add(image, "image"))

    def native_info(self, info):
        self.publish_pair(self.pairs.add(info, "info"))

    def publish_pair(self, pair):
        if pair is None:
            return
        stamp, image, info = pair
        sec, ns = divmod(self.increasing_stamp(stamp), 1_000_000_000)
        image.header.stamp = info.header.stamp = Time(sec=sec, nanosec=ns)
        with self.data_lock:
            self.latest_frame = image
            self.latest_at = time.monotonic()
        self.image_pub.publish(image)
        self.info_pub.publish(info)

    def current_image(self):
        with self.data_lock:
            if not self.stream_available():
                raise Refused("Insta360 stream unavailable")
            return self.latest_frame

    def stream_available(self):
        return (self.latest_frame is not None
                and time.monotonic() - self.latest_at <= FRAME_TIMEOUT_SECONDS)

    def device_status(self):
        available = self.stream_available()
        return {"mode": "live" if available else "unavailable",
                "stream_available": available}

    def capture(self, request, message):
        jpeg = self.current_image()
        profile = message.profile or self.profile
        if profile != self.profile:
            raise Refused(f"stream is configured for {self.profile}")
        with self.activity():
            file = self.files.file(request.session, "jpg")
            metadata = self.begin(request, file.with_suffix(".jpg.json"), profile)
            stamp = jpeg.header.stamp
            metadata.data["frame_stamp_ns"] = stamp.sec * 1_000_000_000 + stamp.nanosec
            try:
                safe_file(file, lambda temp: temp.write_bytes(jpeg.data))
            except Exception as exc:
                metadata.finish(str(exc))
                raise
            metadata.finish(file=file.name)
        return file.name

    def record_start(self, request, message):
        if request.origin not in {"operator", "mission"}:
            raise Refused("recording is available to operator and mission origins")
        if request.origin == "mission" and not request.holder.strip():
            raise Refused("mission recording requires a holder")
        self.arb.require(request, {"recording"})
        self.current_image()
        self.retry_camera_stop_at = 0.0
        if message.profile and message.profile != self.profile:
            raise Refused(f"stream is configured for {self.profile}")
        try:
            self.start_live_bag(request, self.profile)
        finally:
            if self.bag is not None:
                self.arb.grant(request, "recording")
        return str(self.recording.path.parent)

    def record_stop(self, request, _message):
        if request.origin != "operator" or "recording" not in self.arb.holds:
            self.arb.owned(request, "recording")
        directory = str(self.recording.path.parent)
        error = self.stop_live_bag(f"live recording stopped by {request.origin}")
        if error:
            raise Refused(error)
        return directory

    def check_live_stream(self):
        if self.bag is None or self.bag.stop_result is not None:
            return
        now = time.monotonic()
        with self.data_lock:
            metadata = self.bag.metadata
            if now < self.retry_camera_stop_at:
                return
            failure = metadata.data.get("recording_failure")
            if not failure and now - self.latest_at <= FRAME_TIMEOUT_SECONDS:
                return
            self.retry_camera_stop_at = now + RECORD_STOP_RETRY_SECONDS
            if not failure:
                metadata.data["recording_failure"] = "Insta360 stream lost during recording"
                try:
                    metadata.write()
                except OSError as exc:
                    self.get_logger().error(f"cannot checkpoint camera loss: {exc}")
        self.stop_live_bag()

    def decoded(self, _request, _message):
        import cv2
        import numpy as np

        image = self.current_image()
        bgr = cv2.imdecode(np.frombuffer(image.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise Refused("Insta360 JPEG did not decode")
        return image_message(bgr, image.header)

    def prepare_preview(self, _request):
        self.current_image()
        return None

    def _on_command(self, message):
        request = Request.trusted("ptz/command", "/insta360/ptz/command")
        try:
            self.arb.run(request, lambda: self.apply_ptz(
                request, message.name, message.position))
        except (ValueError, OSError) as exc:
            self.get_logger().warning(f"rejected PTZ command: {exc}")

    def _on_set_parameters(self, params):
        if any(param.name == "zoom" for param in params):
            return SetParametersResult(successful=False, reason="use the origin-aware PTZ service")
        return super()._on_set_parameters(params)

    def apply_ptz(self, request, names, positions):
        if request.origin not in {"operator", "mission"}:
            raise Refused("PTZ is available to operator and mission origins")
        if "ptz hold" in self.arb.holds:
            self.arb.owned(request, "ptz hold")
        zoom = None
        if len(names) == len(positions) and "zoom" in names:
            zoom_index = list(names).index("zoom")
            zoom = positions[zoom_index]
            if names.count("zoom") != 1 or not math.isfinite(zoom) or zoom != int(zoom):
                raise Refused("zoom must be one finite integer in device units")
            names = [name for i, name in enumerate(names) if i != zoom_index]
            positions = [value for i, value in enumerate(positions) if i != zoom_index]
        if names or zoom is None:
            targets, unknown = parse_command(names, positions)
            for name in unknown:
                self.get_logger().warning(f"ignoring unknown joint {name!r} in PTZ command")
            self._log_clamps(self._ctrl.accept(targets))
        if zoom is not None:
            clamp = self._ctrl.set_zoom(zoom)
            self._log_clamps([clamp])
            self._warn_uncalibrated_zoom(clamp.applied if clamp else zoom)
        self._apply_writes()

    def ptz(self, request, message):
        action = message.action
        request = Request(f"ptz/{action}", request.origin, request.session, message.holder)
        if action == "command":
            self.apply_ptz(request, message.joint_names, message.positions)
        elif action == "hold" and request.origin == "operator":
            if "ptz hold" in self.arb.holds:
                return self.arb.renew(request, "ptz hold", message.lease_seconds)
            return self.arb.grant(request, "ptz hold", message.lease_seconds)
        elif action == "release":
            self.arb.stop(request, "ptz hold")
        else:
            raise Refused("PTZ requires command or an operator hold/release")
        return 0.0

    def close_camera(self):
        if self.bag is not None:
            try:
                self.stop_live_bag()
            finally:
                if self.bag is not None:
                    self.bag.activity.close()


def main(args=None):
    spin_camera(InstaCamera, args)
