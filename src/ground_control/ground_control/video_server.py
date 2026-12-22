from __future__ import annotations

import json
import re
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None  # type: ignore[assignment]

IMAGE_TYPES = {
    'sensor_msgs/msg/Image',
    'sensor_msgs/msg/CompressedImage',
}

MIN_FPS = 5
MAX_FPS = 30
DEFAULT_FPS = 24
DEFAULT_WIDTH = 960
DEFAULT_QUALITY = 75

LOCALHOST_ORIGIN_RE = re.compile(r'^https?://(localhost|127\.0\.0\.1)(:\d+)?$')


def _extract_jpeg_dimensions(data: bytes) -> tuple[int, int] | None:
    """Parse JPEG SOF header width and height without full pixel decoding."""
    n = len(data)
    if n < 4 or data[0] != 0xFF or data[1] != 0xD8:
        return None
    idx = 2
    while idx + 1 < n:
        if data[idx] != 0xFF:
            idx += 1
            continue
        while idx < n and data[idx] == 0xFF:
            idx += 1
        if idx >= n:
            break
        marker = data[idx]
        idx += 1
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7:
            continue
        if idx + 1 >= n:
            break
        seg_len = (data[idx] << 8) | data[idx + 1]
        if seg_len < 2 or idx + seg_len > n:
            break
        if marker in (
            0xC0, 0xC1, 0xC2, 0xC3,
            0xC5, 0xC6, 0xC7,
            0xC9, 0xCA, 0xCB,
            0xCD, 0xCE, 0xCF,
        ):
            if idx + 7 <= n:
                height = (data[idx + 3] << 8) | data[idx + 4]
                width = (data[idx + 5] << 8) | data[idx + 6]
                return width, height
            return None
        idx += seg_len
    return None


def _raw_image_to_bgr(msg: Image, bridge: Any | None) -> np.ndarray | None:
    """Convert sensor_msgs/msg/Image to OpenCV BGR uint8 array."""
    if msg.width == 0 or msg.height == 0 or len(msg.data) == 0:
        return None

    enc = (msg.encoding or 'bgr8').lower()
    if bridge is not None:
        try:
            if enc in ('bgr8', '8uc3'):
                return bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if enc == 'rgb8':
                rgb = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
                return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            if enc in ('mono8', '8uc1'):
                gray = bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
                return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            if enc in ('bgra8', '8uc4'):
                bgra = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
                return cv2.cvtColor(bgra, cv2.COLOR_BGRA2BGR)
            if enc == 'rgba8':
                rgba = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
                return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
        except Exception:
            pass

    buf = np.frombuffer(msg.data, dtype=np.uint8)
    h = int(msg.height)
    w = int(msg.width)
    step = int(msg.step) if msg.step else 0

    if enc in ('bgr8', 'rgb8', '8uc3'):
        row_bytes = step if step >= w * 3 else w * 3
        if buf.size < h * row_bytes:
            return None
        arr = buf[: h * row_bytes].reshape((h, row_bytes))[:, : w * 3].reshape((h, w, 3))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else arr.copy()

    if enc in ('mono8', '8uc1'):
        row_bytes = step if step >= w else w
        if buf.size < h * row_bytes:
            return None
        gray = buf[: h * row_bytes].reshape((h, row_bytes))[:, :w]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    if enc in ('bgra8', 'rgba8', '8uc4'):
        row_bytes = step if step >= w * 4 else w * 4
        if buf.size < h * row_bytes:
            return None
        arr = buf[: h * row_bytes].reshape((h, row_bytes))[:, : w * 4].reshape((h, w, 4))
        code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(arr, code)

    if enc in ('mono16', '16uc1'):
        buf16 = np.frombuffer(msg.data, dtype=np.uint16)
        if buf16.size < h * w:
            return None
        gray16 = buf16[: h * w].reshape((h, w))
        gray8 = cv2.convertScaleAbs(gray16, alpha=255.0 / 65535.0)
        return cv2.cvtColor(gray8, cv2.COLOR_GRAY2BGR)

    return None


def _build_waiting_jpeg(topic_name: str, width: int = 960, quality: int = 80) -> bytes:
    """Render a clean light-studio status frame while awaiting first ROS image."""
    w = max(320, min(1920, width if width > 0 else 960))
    h = int(round(w * 9 / 16))
    canvas = np.full((h, w, 3), (255, 248, 240), dtype=np.uint8)  # BGR soft sky-white
    cv2.rectangle(canvas, (16, 16), (w - 16, h - 16), (247, 230, 214), 2)
    cv2.putText(
        canvas,
        'MJPEG Video Stream Ready - Awaiting ROS Frames',
        (40, h // 2 - 16),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (42, 23, 15),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f'Topic: {topic_name}',
        (40, h // 2 + 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (105, 85, 71),
        1,
        cv2.LINE_AA,
    )
    ok, encoded = cv2.imencode(
        '.jpg', canvas, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
    )
    return encoded.tobytes() if ok else b''


class _TopicStreamSlot:
    """Thread-safe single-slot latest-frame overwrite buffer for one ROS image topic."""

    def __init__(self, topic_name: str, msg_type: str) -> None:
        self.topic_name = topic_name
        self.msg_type = msg_type
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.subscription: Any | None = None
        self.viewer_count: int = 0
        self.latest_msg: Any | None = None
        self.frame_seq: int = 0
        self.last_rx_mono: float = 0.0
        self._cached_key: tuple[int, int, int] | None = None
        self._cached_jpeg: bytes | None = None
        self._tx_timestamps: list[float] = []

    def push_message(self, msg: Any) -> None:
        now = time.monotonic()
        with self.condition:
            self.latest_msg = msg
            self.frame_seq += 1
            self.last_rx_mono = now
            self.condition.notify_all()

    def record_output_frame(self) -> None:
        now = time.monotonic()
        with self.lock:
            cutoff = now - 2.0
            self._tx_timestamps = [t for t in self._tx_timestamps if t >= cutoff]
            self._tx_timestamps.append(now)

    def measured_fps(self) -> float:
        now = time.monotonic()
        with self.lock:
            cutoff = now - 2.0
            self._tx_timestamps = [t for t in self._tx_timestamps if t >= cutoff]
            count = len(self._tx_timestamps)
            if count < 2:
                return 0.0
            span = self._tx_timestamps[-1] - self._tx_timestamps[0]
            return round((count - 1) / span, 1) if span > 0.05 else 0.0


class LocalMjpegVideoServer(Node):
    """Single-stream / lazy-subscribed localhost MJPEG server for ROS 2 image topics."""

    def __init__(self) -> None:
        super().__init__('ground_control_video_server')
        self.declare_parameter(
            'port',
            8080,
            ParameterDescriptor(description='Localhost TCP port for MJPEG HTTP server'),
        )
        self.declare_parameter(
            'default_fps',
            DEFAULT_FPS,
            ParameterDescriptor(description='Default MJPEG frame rate (clamped 5..30 FPS)'),
        )
        self.declare_parameter(
            'default_width',
            DEFAULT_WIDTH,
            ParameterDescriptor(description='Default output width in pixels (0 = unresized)'),
        )
        self.declare_parameter(
            'default_quality',
            DEFAULT_QUALITY,
            ParameterDescriptor(description='Default JPEG encoding quality (1..100)'),
        )

        self._port = int(self.get_parameter('port').value)
        if not 1 <= self._port <= 65535:
            raise ValueError('port must be between 1 and 65535')

        self._default_fps = max(
            MIN_FPS, min(MAX_FPS, int(self.get_parameter('default_fps').value))
        )
        self._default_width = max(0, int(self.get_parameter('default_width').value))
        self._default_quality = max(
            1, min(100, int(self.get_parameter('default_quality').value))
        )

        self._bridge = CvBridge() if CvBridge is not None else None
        self._slots_lock = threading.Lock()
        self._slots: dict[str, _TopicStreamSlot] = {}
        self._discovered_topics: dict[str, str] = {}
        self._http_server: ThreadingHTTPServer | None = None
        self._http_thread: threading.Thread | None = None

        self._discovery_timer = self.create_timer(1.5, self._refresh_image_topics)
        self._refresh_image_topics()

    @property
    def port(self) -> int:
        return self._port

    @property
    def default_fps(self) -> int:
        return self._default_fps

    @property
    def default_width(self) -> int:
        return self._default_width

    @property
    def default_quality(self) -> int:
        return self._default_quality

    def _refresh_image_topics(self) -> None:
        found: dict[str, str] = {}
        for topic_name, type_names in self.get_topic_names_and_types():
            if 'sensor_msgs/msg/CompressedImage' in type_names:
                found[topic_name] = 'sensor_msgs/msg/CompressedImage'
            elif 'sensor_msgs/msg/Image' in type_names:
                found[topic_name] = 'sensor_msgs/msg/Image'

        with self._slots_lock:
            self._discovered_topics = found
            for topic_name, slot in list(self._slots.items()):
                discovered_type = found.get(topic_name)
                if (
                    discovered_type is not None
                    and discovered_type != slot.msg_type
                    and slot.viewer_count > 0
                ):
                    if slot.subscription is not None:
                        self.destroy_subscription(slot.subscription)
                    slot.msg_type = discovered_type
                    slot.subscription = self._create_topic_subscription(slot)

    def get_discovered_topics(self) -> list[dict[str, str]]:
        with self._slots_lock:
            return [
                {'name': name, 'type': msg_type}
                for name, msg_type in sorted(self._discovered_topics.items())
            ]

    def get_health_snapshot(self) -> dict[str, Any]:
        with self._slots_lock:
            active_slots = [s for s in self._slots.values() if s.viewer_count > 0]
            discovered_count = len(self._discovered_topics)

        active_topics = [s.topic_name for s in active_slots]
        fps_by_topic = {s.topic_name: s.measured_fps() for s in active_slots}
        total_viewers = sum(s.viewer_count for s in active_slots)
        measured_fps = max(fps_by_topic.values(), default=0.0)

        return {
            'ok': True,
            'status': 'ok',
            'host': '127.0.0.1',
            'port': self._port,
            'active_topic': active_topics[0] if active_topics else None,
            'active_topics': active_topics,
            'measured_fps': measured_fps,
            'fps_by_topic': fps_by_topic,
            'active_clients': total_viewers,
            'viewer_count': total_viewers,
            'discovered_topic_count': discovered_count,
        }

    def _create_topic_subscription(self, slot: _TopicStreamSlot) -> Any:
        msg_cls = (
            CompressedImage
            if slot.msg_type == 'sensor_msgs/msg/CompressedImage'
            else Image
        )
        return self.create_subscription(
            msg_cls,
            slot.topic_name,
            slot.push_message,
            qos_profile_sensor_data,
        )

    def acquire_slot(self, requested_topic: str | None) -> _TopicStreamSlot | None:
        with self._slots_lock:
            topic_name = (requested_topic or '').strip()
            if not topic_name:
                if not self._discovered_topics:
                    return None
                topic_name = sorted(self._discovered_topics.keys())[0]

            slot = self._slots.get(topic_name)
            if slot is None:
                msg_type = self._discovered_topics.get(
                    topic_name, 'sensor_msgs/msg/Image'
                )
                slot = _TopicStreamSlot(topic_name, msg_type)
                self._slots[topic_name] = slot

            if slot.viewer_count == 0 or slot.subscription is None:
                slot.msg_type = self._discovered_topics.get(
                    topic_name, slot.msg_type
                )
                slot.subscription = self._create_topic_subscription(slot)
                self.get_logger().info(
                    f'Subscribed lazily to {slot.topic_name} ({slot.msg_type})'
                )

            slot.viewer_count += 1
            return slot

    def release_slot(self, slot: _TopicStreamSlot) -> None:
        with self._slots_lock:
            slot.viewer_count = max(0, slot.viewer_count - 1)
            if slot.viewer_count == 0:
                if slot.subscription is not None:
                    self.destroy_subscription(slot.subscription)
                    slot.subscription = None
                with slot.condition:
                    slot.latest_msg = None
                    slot._cached_key = None
                    slot._cached_jpeg = None
                    slot.condition.notify_all()
                self.get_logger().info(
                    f'Unsubscribed cleanly from {slot.topic_name} (0 active viewers)'
                )

    def encode_slot_jpeg(
        self, slot: _TopicStreamSlot, seq: int, msg: Any, width: int, quality: int
    ) -> bytes | None:
        cache_key = (seq, width, quality)
        with slot.lock:
            if slot._cached_key == cache_key and slot._cached_jpeg is not None:
                return slot._cached_jpeg

        jpeg_bytes = self._convert_msg_to_jpeg(msg, width=width, quality=quality)
        if jpeg_bytes is not None:
            with slot.lock:
                slot._cached_key = cache_key
                slot._cached_jpeg = jpeg_bytes
        return jpeg_bytes

    def _convert_msg_to_jpeg(
        self, msg: Any, width: int, quality: int
    ) -> bytes | None:
        if isinstance(msg, CompressedImage):
            raw = bytes(msg.data)
            if not raw:
                return None
            fmt = (msg.format or '').lower()
            is_jpeg = ('jpeg' in fmt or 'jpg' in fmt) or (
                len(raw) >= 2 and raw[0] == 0xFF and raw[1] == 0xD8
            )
            # Zero-reencode fast path when JPEG and unresized (or already matching width)
            if is_jpeg:
                if width <= 0:
                    return raw
                dims = _extract_jpeg_dimensions(raw)
                if dims is not None and dims[0] == width:
                    return raw

            arr = np.frombuffer(raw, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is None:
                return raw if is_jpeg else None
        elif isinstance(msg, Image):
            bgr = _raw_image_to_bgr(msg, self._bridge)
            if bgr is None:
                return None
        else:
            return None

        h, w = bgr.shape[:2]
        if width > 0 and w > 0 and w != width:
            target_h = max(1, int(round(h * (width / float(w)))))
            interp = cv2.INTER_AREA if width < w else cv2.INTER_LINEAR
            bgr = cv2.resize(bgr, (width, target_h), interpolation=interp)

        ok, encoded = cv2.imencode(
            '.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
        )
        return encoded.tobytes() if ok else None

    def start_http_server(self) -> None:
        server_node = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, fmt: str, *args: Any) -> None:
                return

            def _send_cors_headers(self) -> None:
                origin = self.headers.get('Origin', '')
                if origin and LOCALHOST_ORIGIN_RE.match(origin):
                    self.send_header('Access-Control-Allow-Origin', origin)
                    self.send_header('Vary', 'Origin')
                else:
                    self.send_header('Access-Control-Allow-Origin', 'http://127.0.0.1')
                self.send_header('Access-Control-Allow-Methods', 'GET, OPTIONS')
                self.send_header('Access-Control-Allow-Headers', 'Content-Type')
                self.send_header(
                    'Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0'
                )

            def _send_json(self, status: int, payload: Any) -> None:
                body = json.dumps(payload).encode('utf-8')
                self.send_response(status)
                self._send_cors_headers()
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_OPTIONS(self) -> None:
                self.send_response(HTTPStatus.NO_CONTENT)
                self._send_cors_headers()
                self.send_header('Content-Length', '0')
                self.end_headers()

            def do_GET(self) -> None:
                parsed = urlparse(self.path)
                route = parsed.path.rstrip('/') or '/'
                query = parse_qs(parsed.query)

                if route == '/topics':
                    self._send_json(HTTPStatus.OK, server_node.get_discovered_topics())
                    return

                if route == '/health':
                    self._send_json(HTTPStatus.OK, server_node.get_health_snapshot())
                    return

                if route == '/stream':
                    self._handle_mjpeg_stream(query)
                    return

                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {
                        'ok': False,
                        'error': f'Unknown endpoint: {route}',
                        'endpoints': ['/stream', '/topics', '/health'],
                    },
                )

            def _handle_mjpeg_stream(self, query: dict[str, list[str]]) -> None:
                topic_param = query.get('topic', [''])[0].strip()
                fps = _parse_clamped_int(
                    query.get('fps', [None])[0],
                    server_node.default_fps,
                    MIN_FPS,
                    MAX_FPS,
                )
                raw_width_str = query.get('width', [None])[0]
                if raw_width_str is None or raw_width_str == '':
                    # Preserve 0 (unresized) when CompressedImage passthrough is desired
                    width = server_node.default_width
                else:
                    width = _parse_clamped_int(raw_width_str, server_node.default_width, 0, 1920)

                quality = _parse_clamped_int(
                    query.get('quality', [None])[0],
                    server_node.default_quality,
                    1,
                    100,
                )

                slot = server_node.acquire_slot(topic_param)
                if slot is None:
                    self._send_json(
                        HTTPStatus.NOT_FOUND,
                        {
                            'ok': False,
                            'error': 'No ROS image topic specified and none discovered yet.',
                        },
                    )
                    return

                frame_interval = 1.0 / float(fps)
                last_sent_seq = -1
                next_frame_deadline = time.monotonic()
                waiting_jpeg: bytes | None = None

                try:
                    self.send_response(HTTPStatus.OK)
                    self._send_cors_headers()
                    self.send_header(
                        'Content-Type', 'multipart/x-mixed-replace; boundary=frame'
                    )
                    self.send_header('Connection', 'close')
                    self.end_headers()

                    while rclpy.ok():
                        now = time.monotonic()
                        sleep_rem = next_frame_deadline - now
                        if sleep_rem > 0.0:
                            time.sleep(sleep_rem)

                        with slot.condition:
                            if slot.frame_seq == last_sent_seq or slot.latest_msg is None:
                                slot.condition.wait(timeout=1.0)
                            seq = slot.frame_seq
                            msg = slot.latest_msg
                            is_compressed = (
                                slot.msg_type == 'sensor_msgs/msg/CompressedImage'
                            )

                        next_frame_deadline = time.monotonic() + frame_interval

                        if msg is None or seq == 0:
                            if waiting_jpeg is None:
                                waiting_jpeg = _build_waiting_jpeg(
                                    slot.topic_name, width=width or 960, quality=quality
                                )
                            if waiting_jpeg:
                                self._write_mjpeg_part(waiting_jpeg)
                            continue

                        if seq == last_sent_seq:
                            continue

                        # Use zero-reencode width=0 when CompressedImage had no explicit width query
                        eff_width = 0 if (is_compressed and raw_width_str is None) else width
                        jpeg_bytes = server_node.encode_slot_jpeg(
                            slot, seq, msg, width=eff_width, quality=quality
                        )
                        if not jpeg_bytes:
                            continue

                        self._write_mjpeg_part(jpeg_bytes)
                        last_sent_seq = seq
                        slot.record_output_frame()
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    pass
                finally:
                    server_node.release_slot(slot)

            def _write_mjpeg_part(self, jpeg_bytes: bytes) -> None:
                header = (
                    b'--frame\r\n'
                    b'Content-Type: image/jpeg\r\n'
                    + f'Content-Length: {len(jpeg_bytes)}\r\n\r\n'.encode('ascii')
                )
                self.wfile.write(header)
                self.wfile.write(jpeg_bytes)
                self.wfile.write(b'\r\n')
                self.wfile.flush()

        class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._http_server = _ReusableThreadingHTTPServer(('127.0.0.1', self._port), _Handler)
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever,
            name='mjpeg_http_server',
            daemon=True,
        )
        self._http_thread.start()
        self.get_logger().info(
            f'Local MJPEG video server listening on http://127.0.0.1:{self._port} '
            f'(default {self._default_fps} FPS, range {MIN_FPS}..{MAX_FPS} FPS)'
        )

    def stop_http_server(self) -> None:
        if self._http_server is not None:
            try:
                self._http_server.shutdown()
                self._http_server.server_close()
            except Exception:
                pass
            self._http_server = None


def _parse_clamped_int(
    raw: str | None, default: int, minimum: int, maximum: int
) -> int:
    if raw is None:
        return default
    try:
        val = int(float(raw))
    except (TypeError, ValueError):
        return default
    return max(minimum, min(maximum, val))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: LocalMjpegVideoServer | None = None
    try:
        node = LocalMjpegVideoServer()
        node.start_http_server()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop_http_server()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
