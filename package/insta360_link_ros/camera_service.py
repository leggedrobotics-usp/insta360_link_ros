"""ROS adapters for the shared camera policy and session lifecycle."""

from array import array
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
from threading import RLock

from geometry_msgs.msg import PoseStamped, TransformStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from tf2_ros import StaticTransformBroadcaster

from .linux_support import (
    FileLock, RecorderClient, RecorderInactive, RecorderRejected, kernel_clock,
)
from .policy import Arbitration, PREVIEW_SECONDS, Refused, Request
from .session import (
    SESSION_FILE_MODE, CaptureClock, CaptureMetadata, PoseBuffer, Sessions, append_json,
    mounting_transform, write_json,
)


def checkpoint_mounts(directory, mounts):
    path = directory / "mounts.json"
    if path.exists() and json.loads(path.read_text()) != mounts:
        raise Refused("mount configuration differs from the start of this session")
    write_json(path, mounts)


def read_mounts():
    source = Path(os.environ.get("CAMERA_MOUNTS", "/config/mounts.json"))
    data = json.loads(source.read_text())
    return {child: mounting_transform("base", child,
                                      data[child]["translation"], data[child]["rotation"])
            for child in ("theta_link", "insta360_base")}


def image_message(bgr, header):
    return Image(header=header, height=bgr.shape[0], width=bgr.shape[1],
                 encoding="bgr8", step=bgr.shape[1] * 3, data=array("B", bgr.tobytes()))


def safe_file(path, writer):
    temp = path.with_suffix(path.suffix + ".part")
    fd = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, SESSION_FILE_MODE)
    os.close(fd)
    try:
        writer(temp)
        if not temp.stat().st_size:
            raise Refused("camera delivered an empty file")
        with temp.open("rb") as stream:
            os.fchmod(stream.fileno(), SESSION_FILE_MODE)
            os.fsync(stream.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


@dataclass
class LiveBag:
    path: Path
    metadata: CaptureMetadata
    activity: FileLock
    recorder_identity: tuple
    stop_result: dict | None = None


class CameraService:
    """Mixin for a camera node. The concrete node owns the device operations."""

    def init_service(self, camera, child, interfaces, *, clock_source=kernel_clock,
                     mounts=None, recorder=None):
        msg, srv = interfaces
        self.camera = camera
        self.commands = ReentrantCallbackGroup()
        self.data_lock = RLock()
        self.root = Path(os.environ.get("CAMERA_SESSION_ROOT", "/sessions")).resolve()
        self.files = Sessions(self.root, camera)
        self.arb = Arbitration(self.files.log)
        offset = self.declare_parameter(
            "pose_clock_offset_uncertainty_ns", 0,
            descriptor=ParameterDescriptor(read_only=True)).value
        self.poses = PoseBuffer(offset)
        self.capture_clock = CaptureClock(clock_source)
        self.mounts = mounts if mounts is not None else read_mounts()
        self.mount = self.mounts[child]
        self.recorder = recorder if recorder is not None else RecorderClient(
            self.root, os.environ.get("CAMERA_RECORDER_SOCKET", "/run/cameras/record.sock"))
        self.bag = None
        self.pose_log_dirty = False
        self.pending_bag = self.root / f".{camera}-recording.json"
        self.preview_end = ("", "")
        self.last_stamp = 0
        self.status_type = msg.Status
        self.status_pub = self.create_publisher(
            msg.Status, "status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate = self.create_publisher(
            Float64, "_preview_deadline",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.gate.publish(Float64(data=0.0))
        self.create_subscription(PoseStamped, "/app/robot_pose", self.pose_received, 1)
        self.mount_broadcaster = StaticTransformBroadcaster(self)
        self.publish_mount()
        self.create_timer(0.1, self.tick_service, clock=Clock(clock_type=ClockType.STEADY_TIME))
        for service_type, name, action, operation, reply in (
            (srv.Capture, "capture", "capture", self.capture, "file"),
            (srv.RecordStart, "record/start", "record/start", self.record_start, "directory"),
            (srv.RecordStop, "record/stop", "record/stop", self.record_stop, "directory"),
            (srv.PreviewLease, "preview/lease", "preview", self.preview, "expires_at_monotonic"),
            (srv.DecodedFrames, "decoded/request", "decoded/request", self.decoded, "image"),
        ):
            self.create_service(service_type, name, self.callback(action, operation, reply),
                                callback_group=self.commands)
        synchronized = self.capture_clock.sample().synchronized
        self.get_logger().info(f"system clock synchronized={synchronized}")

    @property
    def recording(self):
        return self.bag.metadata if self.bag is not None else None

    def publish_mount(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.mount["parent"]
        transform.child_frame_id = self.mount["child"]
        t = transform.transform
        t.translation.x, t.translation.y, t.translation.z = self.mount["translation"]
        t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = self.mount["rotation"]
        self.mount_broadcaster.sendTransform(transform)

    def callback(self, action, operation, field):
        def handle(message, response):
            preview = action == "preview"
            request = Request(
                f"{action}/{message.action}" if preview else action, message.origin,
                message.session_id, getattr(message, "holder", ""))
            try:
                result = self.arb.run(request, lambda: operation(request, message))
            except Exception as exc:
                response.reason = str(exc)
            else:
                setattr(response, "granted" if preview else "success", True)
                setattr(response, field, result)
            return response
        return handle

    def pose_received(self, message):
        p, q = message.pose.position, message.pose.orientation
        pose = {"position": [p.x, p.y, p.z], "orientation": [q.x, q.y, q.z, q.w]}
        if not all(math.isfinite(x) for values in pose.values() for x in values):
            return
        stamp = message.header.stamp
        with self.data_lock:
            sample = self.capture_clock.sample()
            self.poses.received(pose, message.header.frame_id,
                                stamp.sec * 1_000_000_000 + stamp.nanosec, sample)
            if self.recording:
                self.log_recording_pose(self.recording, sample, "received")

    def log_recording_pose(self, metadata, sample, kind):
        if metadata.data.get("pose_log_error") is not None:
            return
        try:
            self.log_pose(metadata, sample, kind)
        except OSError as exc:
            metadata.data["pose_log_error"] = str(exc)
            self.pose_log_dirty = True
            self.get_logger().error(f"pose log write failed: {exc}")
            try:
                metadata.write()
            except OSError as write_error:
                self.get_logger().error(f"cannot checkpoint pose log failure: {write_error}")
            else:
                self.pose_log_dirty = False

    def log_pose(self, metadata, sample, kind):
        pose, reason = self.poses.at(sample)
        raw = self.poses.latest
        received = None if raw is None else {
            "pose": raw[0], "frame_id": raw[1], "stamp_ns": raw[2],
            "arrival_steady_ns": raw[3].steady_ns,
        }
        append_json(metadata.path.parent / metadata.data["pose_log"], {
            "kind": kind, "pose": pose, "invalid_reason": reason, "received": received,
            "clock": asdict(sample),
        })

    def begin(self, request, path, profile, transfer=None):
        checkpoint_mounts(path.parent, self.mounts)
        return CaptureMetadata(path, request, self.camera, profile, self.mount,
                               self.capture_clock, self.poses, transfer)

    def begin_recording(self, request, profile):
        path = self.files.file(request.session, "json")
        metadata = self.begin(request, path, profile)
        metadata.data["pose_log"] = path.with_suffix(".pose.jsonl").name
        self.log_recording_pose(metadata, self.capture_clock.sample(), "start")
        metadata.write()
        self.pose_log_dirty = False
        return metadata

    def activity(self):
        return FileLock(self.root / ".activity.lock", shared=True)

    def start_live_bag(self, request, profile):
        identity = self.recorder.identity()
        if identity is None:
            raise Refused("MCAP recorder unavailable")
        activity = self.activity()
        try:
            with self.data_lock:
                metadata = self.begin_recording(request, profile)
                path = metadata.path.with_suffix("")
                live_bag = LiveBag(path, metadata, activity, identity)
                write_json(self.pending_bag, {
                    "metadata": str(metadata.path.relative_to(self.root)),
                    "holder": request.holder, "recorder_identity": identity,
                })
                self.bag = live_bag
        except Exception:
            activity.close()
            raise
        try:
            result = self.recorder.command("start", self.camera, path)
        except RecorderRejected as exc:
            live_bag.stop_result = {"error": str(exc)}
            self.finish_live_bag()
            raise
        mcap_path = self.root / result["file"]
        with self.data_lock:
            metadata.data["file"] = str(mcap_path.relative_to(metadata.path.parent))
            metadata.write()
            self.write_bag_sidecar(metadata.path, metadata.data)

    def recover_live_bag(self):
        try:
            pending = json.loads(self.pending_bag.read_text())
        except FileNotFoundError:
            return
        path = self.root / pending["metadata"]
        if (not path.is_relative_to(self.root) or path.resolve() != path
                or not path.name.startswith(f"{self.camera}_") or path.suffix != ".json"):
            raise Refused("invalid pending recording metadata path")
        data = json.loads(path.read_text())
        if data["end_stamp_ns"] is not None:
            self.write_bag_sidecar(path, data)
            self.pending_bag.unlink()
            return
        request = Request("record/start", data["origin"], data["session_id"] or "",
                          pending["holder"])
        activity = self.activity()
        try:
            metadata = CaptureMetadata.resume(path, data, self.capture_clock, self.poses)
        except Exception:
            activity.close()
            raise
        self.bag = LiveBag(path.with_suffix(""), metadata, activity,
                           tuple(pending["recorder_identity"]))
        self.arb.grant(request, "recording")
        self.get_logger().warning(f"recovered pending recording {self.bag.path}")
        self.check_live_recorder()

    def check_live_recorder(self):
        bag = self.bag
        if bag is None or bag.stop_result is not None:
            return
        if self.recorder.identity() != bag.recorder_identity:
            bag.stop_result = {"error": "MCAP recorder exited before recording was finalized"}
            self.finish_live_bag()

    def stop_live_bag(self, reason="live recording stopped"):
        live_bag = self.bag
        if live_bag.stop_result is None:
            try:
                live_bag.stop_result = self.recorder.command("stop", self.camera, live_bag.path)
            except RecorderInactive:
                live_bag.stop_result = {"error": "MCAP recorder confirms the bag is inactive"}
        return self.finish_live_bag(reason)

    def finish_live_bag(self, reason="live recording stopped"):
        live_bag = self.bag
        metadata = live_bag.metadata
        result = live_bag.stop_result
        with self.data_lock:
            error = metadata.data.get("recording_failure") or result["error"]
            file = metadata.data["file"]
            if not file:
                expected = live_bag.path / f"{live_bag.path.name}_0.mcap"
                if expected.is_file():
                    file = str(expected.relative_to(metadata.path.parent))
            metadata.finish(error, file=file, recording_stats=result)
            self.write_bag_sidecar(metadata.path, metadata.data)
            self.pending_bag.unlink(missing_ok=True)
            self.bag = None
            live_bag.activity.close()
        if "recording" in self.arb.holds:
            self.arb.end("recording", "failure" if error else "stop", error or reason)
        self.files.log(Request("recording_rate", metadata.data["origin"],
                               metadata.data["session_id"] or ""),
                       "measurement", json.dumps(result))
        return error

    def write_bag_sidecar(self, path, data):
        if data["file"]:
            write_json((path.parent / data["file"]).with_suffix(".mcap.json"), data)

    def preview(self, request, message):
        if not request.holder:
            raise Refused("preview holder is required")
        action = message.action
        if action == "start":
            self.arb.require(request, {"preview"})
            restore = self.prepare_preview(request)
            expires = self.arb.grant(request, "preview", PREVIEW_SECONDS, restore)
        elif action == "renew":
            expires = self.arb.renew(request, "preview", PREVIEW_SECONDS)
        elif action == "stop":
            self.arb.stop(request, "preview")
            expires = 0.0
        else:
            raise Refused("preview action must be start, renew or stop")
        self.gate.publish(Float64(data=expires))
        return expires

    def hold_event(self, request, outcome, reason=""):
        self.files.log(request, outcome, reason)
        if request.action == "preview/start" and outcome in {"expiry", "stop", "takeover"}:
            self.preview_end = (request.holder, reason)
            self.gate.publish(Float64(data=0.0))

    def tick_service(self):
        sample = self.capture_clock.sample()
        try:
            with self.data_lock:
                metadata = self.recording
                if metadata:
                    if metadata.data["profile"] == "5.7K30":
                        self.log_recording_pose(metadata, sample, "sample")
                    if self.pose_log_dirty or sample.generation > metadata.clock_generation:
                        metadata.checkpoint(sample)
                        self.pose_log_dirty = False
            if not self.arb.lock.acquire(blocking=False):
                return
            try:
                self.arb.expire()
                self.check_live_recorder()
                self.check_live_stream()
                preview = self.arb.holds.get("preview")
                holder, expiry = ("", 0.0) if preview is None else (
                    preview.request.holder, preview.expiry)
                ended, reason = self.preview_end
                hold = self.arb.holds.get("ptz hold") or self.arb.holds.get("recording")
                if not holder and hold is not None:
                    holder = hold.request.holder or hold.request.origin
                    expiry = hold.expiry or 0.0
                state = self.device_status()
                self.status_pub.publish(self.status_type(
                    holder=holder, lease_expires_at_monotonic=expiry,
                    recording=self.recording is not None, ended_preview_holder=ended,
                    preview_end_reason=reason, **state))
            finally:
                self.arb.lock.release()
        except Exception as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=3.0)

    def initialize_policy_events(self):
        self.arb.log = self.hold_event

    def increasing_stamp(self, candidate):
        with self.data_lock:
            self.last_stamp = max(self.last_stamp + 1, candidate)
            return self.last_stamp


def spin_camera(factory, args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = factory()
        executor.add_node(node)
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            try:
                node.close_camera()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()
