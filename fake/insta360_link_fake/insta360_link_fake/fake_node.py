"""Fake /insta360/capture_views for simulation: no camera, same interface."""
import json
import math
import os
import re
import threading
import time
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image

from insta360_link_ros_interfaces.msg import CaptureViewResult
from insta360_link_ros_interfaces.srv import CaptureViews

LABELS = ('left', 'front', 'right')
TILT_SOURCES = ('corridor', 'stop_override', 'lidar')
ORIGINS = ('mission', 'operator')
SESSION_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}')


def image_to_bgr(msg):
    """Convert a sensor_msgs/Image to a BGR array, or None for unknown encodings."""
    enc = msg.encoding.lower()
    channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1}.get(enc)
    if channels is None:
        return None
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
    img = rows.reshape(msg.height, msg.width, channels)
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if enc == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img.copy()


def placeholder(lines, width=640, height=480):
    img = np.full((height, width, 3), 90, dtype=np.uint8)
    for i, text in enumerate(lines):
        cv2.putText(img, text, (20, 60 + 40 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (255, 255, 255), 2, cv2.LINE_AA)
    return img


class FakeCaptureViews(Node):

    def __init__(self, **kwargs):
        super().__init__('insta360_fake', **kwargs)
        p = self.declare_parameter
        self.view_delay_s = p('view_delay_s', 3.0).value
        self.extra_delay_s = p('extra_delay_s', 0.0).value
        self.frame_wait_s = p('frame_wait_s', 1.0).value
        self.max_views = p('max_views', 6).value
        self.output_dir = os.path.expanduser(
            p('output_dir', '~/fake_camera_captures').value)
        self.fail_labels = list(p('fail_labels', ['']).value)
        self.fail_call = p('fail_call', False).value
        self.presets = {
            'left': math.radians(p('preset_left_deg', 90.0).value),
            'front': math.radians(p('preset_front_deg', 0.0).value),
            'right': math.radians(p('preset_right_deg', -90.0).value),
        }
        topics = {
            'left': p('left_image_topic', '/left_camera/image').value,
            'right': p('right_image_topic', '/right_camera/image').value,
            'front': p('front_image_topic', '').value,
        }
        self.group = ReentrantCallbackGroup()
        self.frames = {}
        self.frames_lock = threading.Lock()
        for label, topic in topics.items():
            if topic:
                self.create_subscription(
                    Image, topic, lambda m, lb=label: self._on_image(lb, m), 1,
                    callback_group=self.group)
        self.busy = threading.Lock()
        self.last_pan = 0.0
        self.create_service(CaptureViews, '/insta360/capture_views', self._serve,
                            callback_group=self.group)
        self.get_logger().info(
            f'fake /insta360/capture_views ready: {self.view_delay_s:.1f} s per view, '
            f'topics {topics}, output {self.output_dir}')

    def _on_image(self, label, msg):
        with self.frames_lock:
            self.frames[label] = (time.monotonic(), msg)

    def _frame(self, label, deadline):
        while True:
            with self.frames_lock:
                got = self.frames.get(label)
            if got and time.monotonic() - got[0] <= self.frame_wait_s:
                img = image_to_bgr(got[1])
                if img is not None:
                    return img
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.05)

    def _check(self, req):
        if req.origin not in ORIGINS:
            return f'origin {req.origin!r} not allowed (mission or operator)'
        if not req.session_id:
            return 'session_id is required'
        if req.session_id == 'unassigned' or not SESSION_ID.fullmatch(req.session_id):
            return 'invalid session ID'
        if not 1 <= len(req.views) <= self.max_views:
            return f'{len(req.views)} views; 1 to {self.max_views} allowed'
        for v in req.views:
            if v.label not in LABELS:
                return f'unknown label {v.label!r}'
            if v.tilt_source not in TILT_SOURCES:
                return f'unknown tilt_source {v.tilt_source!r}'
            if not math.isfinite(v.tilt_rad):
                return f'tilt of {v.label} is not finite'
        return ''

    def _serve(self, req, res):
        start = time.monotonic()
        reason = self._check(req)
        if reason:
            res.success, res.reason = False, reason
            return res
        if not self.busy.acquire(blocking=False):
            res.success, res.reason = False, 'busy: a capture sequence is running'
            return res
        try:
            self._run(req, res)
        finally:
            self.busy.release()
        res.duration_s = time.monotonic() - start
        return res

    def _run(self, req, res):
        views = []
        for i, v in enumerate(req.views):
            pan = self.presets[v.label] if math.isnan(v.pan_rad) else v.pan_rad
            views.append((i, v, pan))
        if req.nearest_first:
            views.sort(key=lambda t: (abs(t[2] - self.last_pan), t[0]))
        session = os.path.join(self.output_dir, req.session_id)
        os.makedirs(session, exist_ok=True)
        if self.extra_delay_s > 0:
            time.sleep(self.extra_delay_s)
        ok = True
        for order, (index, v, pan) in enumerate(views):
            view_start = time.monotonic()
            time.sleep(self.view_delay_s)
            self.last_pan = pan
            r = CaptureViewResult(
                label=v.label, cradle_id=v.cradle_id, pan_cmd_rad=pan,
                tilt_cmd_rad=v.tilt_rad, pan_read_rad=pan, tilt_read_rad=v.tilt_rad,
                settled=True, settle_s=float(self.view_delay_s))
            if v.label in self.fail_labels:
                r.saved, r.error = False, f'fault injected for {v.label}'
                ok = False
                res.results.append(r)
                continue
            img = self._frame(v.label, view_start + self.frame_wait_s)
            source = 'topic'
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
            if img is None:
                source = 'placeholder'
                img = placeholder(['FAKE INSTA360', f'{v.label}  {v.cradle_id}',
                                   f'stop {req.stop_id}', f'session {req.session_id}',
                                   stamp])
            name = f'insta360_{stamp}_{req.stop_id or "stop"}_{v.label}.jpg'
            path = os.path.join(session, name)
            cv2.imwrite(path, img)
            meta = {
                'fake': True, 'camera': 'insta360', 'image_source': source,
                'origin': req.origin, 'session_id': req.session_id,
                'sequence': {
                    'stop_id': req.stop_id, 'label': v.label, 'cradle_id': v.cradle_id,
                    'tilt_source': v.tilt_source, 'index': order, 'requested_index': index,
                    'pan_cmd_rad': pan, 'tilt_cmd_rad': v.tilt_rad,
                    'pan_read_rad': pan, 'tilt_read_rad': v.tilt_rad,
                    'settled': True, 'settle_s': self.view_delay_s,
                },
            }
            with open(path + '.json', 'w') as f:
                json.dump(meta, f, indent=2)
            r.saved, r.file = True, name
            res.results.append(r)
        if self.fail_call:
            ok = False
        res.success = ok
        failed = [r.label for r in res.results if not r.saved]
        res.reason = ('' if ok else
                      'fault injected' if not failed else f'not saved: {",".join(failed)}')


def main(args=None):
    rclpy.init(args=args)
    node = FakeCaptureViews()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
