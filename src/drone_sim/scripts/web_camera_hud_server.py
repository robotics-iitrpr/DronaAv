#!/usr/bin/env python3
"""
Web Camera (getUserMedia) Bridge & Live Swarm HUD Server (Port 8080).
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.

Satisfies Drona Airlink Docker requirement:
- Serves a dark-themed web dashboard at `http://localhost:8080`
- Captures the host machine's USB webcam (e.g., Logitech C920) in the browser via
  `navigator.mediaDevices.getUserMedia(...)` (no `--device /dev/video0` needed)
  and posts JPEG frames to `/api/webcam_frame`, publishing them onto
  `/overhead_camera/image_raw` and `/overhead_camera/camera_info`.
- Streams the live 1000x640 ArUco HUD (`/overhead_camera/aruco_debug`) to the browser.
- Provides browser buttons for Task 1 (Line Wave), Task 2 (Circular Wave), Land, Restart, & Randomize.
"""

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Empty, String


DASHBOARD_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Drona Swarm Web HUD &amp; Camera Bridge</title>
  <style>
    :root {
      --bg: #0f1218;
      --panel: #171c26;
      --border: #2a3344;
      --text: #e6edf7;
      --muted: #93a3ba;
      --accent: #38bdf8;
      --green: #22c55e;
      --amber: #f59e0b;
      --red: #ef4444;
    }
    * { box-sizing: border-box; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; }
    body { margin: 0; padding: 18px; background: var(--bg); color: var(--text); }
    .container { max-width: 1120px; margin: 0 auto; }
    header {
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
      gap: 12px; margin-bottom: 14px; padding-bottom: 10px; border-bottom: 1px solid var(--border);
    }
    h1 { font-size: 1.15rem; margin: 0; letter-spacing: 0.02em; }
    .badge {
      padding: 4px 10px; border-radius: 999px; font-size: 0.78rem;
      background: #1e293b; color: var(--accent); border: 1px solid var(--border);
    }
    .toolbar {
      display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 14px;
      padding: 12px; background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
      align-items: center;
    }
    button, select {
      background: #232b3a; color: var(--text); border: 1px solid var(--border);
      border-radius: 6px; padding: 8px 12px; font-size: 0.85rem; cursor: pointer;
    }
    button:hover { border-color: var(--accent); }
    .btn-primary { background: #0369a1; border-color: #38bdf8; }
    .btn-green { background: #15803d; border-color: #4ade80; }
    .btn-amber { background: #b45309; border-color: #fbbf24; }
    .btn-red { background: #b91c1c; border-color: #f87171; }
    .hud-wrap {
      background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
      padding: 10px; text-align: center;
    }
    #hudImg { max-width: 100%; height: auto; border-radius: 6px; background: #090b0f; }
    .cam-status { margin-left: auto; font-size: 0.82rem; color: var(--muted); }
    video, canvas { display: none; }
  </style>
</head>
<body>
<div class="container">
  <header>
    <h1>DRONA SWARM CONTROL &amp; 10ft ARUCO MONITOR</h1>
    <span class="badge" id="connBadge">ROS 2 Bridge: Connected (Port 8080)</span>
  </header>

  <div class="toolbar">
    <button class="btn-primary" onclick="sendCmd('line_wave')">Task 1: Line Wave</button>
    <button class="btn-primary" onclick="sendCmd('circle_wave')">Task 2: Circle Wave</button>
    <button class="btn-red" onclick="sendCmd('land')">Safe Land</button>
    <button class="btn-green" onclick="sendCmd('restart')">Restart Sim</button>
    <button class="btn-amber" onclick="sendCmd('randomize')">Randomize Spawns</button>
  </div>

  <div class="toolbar">
    <select id="camSelect"><option value="">Default Webcam</option></select>
    <button id="webcamBtn" class="btn-green" onclick="toggleWebcam()">Start Host Webcam (getUserMedia -&gt; Container)</button>
    <span class="cam-status" id="camStatus">Host webcam idle (using Gazebo camera if running).</span>
  </div>

  <div class="hud-wrap">
    <img id="hudImg" src="/api/hud.jpg" alt="Swarm Monitor HUD" />
  </div>

  <video id="webcamVideo" autoplay playsinline muted></video>
  <canvas id="webcamCanvas"></canvas>
</div>

<script>
  const hudImg = document.getElementById('hudImg');
  const camSelect = document.getElementById('camSelect');
  const webcamBtn = document.getElementById('webcamBtn');
  const camStatus = document.getElementById('camStatus');
  const videoEl = document.getElementById('webcamVideo');
  const canvasEl = document.getElementById('webcamCanvas');
  const ctx = canvasEl.getContext('2d');

  // Smooth continuous polling of /api/hud.jpg (fallback-free across all browsers)
  let polling = true;
  function refreshHud() {
    if (!polling) return;
    const next = new Image();
    next.onload = () => {
      hudImg.src = next.src;
      setTimeout(refreshHud, 75);
    };
    next.onerror = () => setTimeout(refreshHud, 400);
    next.src = '/api/hud.jpg?t=' + Date.now();
  }
  refreshHud();

  async function sendCmd(cmd) {
    try {
      const res = await fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ cmd })
      });
      const data = await res.json();
      camStatus.textContent = 'Sent command: ' + (data.cmd || cmd);
    } catch (err) {
      camStatus.textContent = 'Command error: ' + err;
    }
  }

  async function populateCameras() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.enumerateDevices) return;
    try {
      const devices = await navigator.mediaDevices.enumerateDevices();
      const vids = devices.filter(d => d.kind === 'videoinput');
      if (vids.length > 0) {
        camSelect.innerHTML = '';
        vids.forEach((d, idx) => {
          const opt = document.createElement('option');
          opt.value = d.deviceId;
          opt.textContent = d.label || ('Camera ' + (idx + 1));
          camSelect.appendChild(opt);
        });
      }
    } catch (_) {}
  }
  populateCameras();

  let stream = null;
  let camTimer = null;
  let framesSent = 0;

  async function toggleWebcam() {
    if (stream) {
      stopWebcam();
      return;
    }
    try {
      const deviceId = camSelect.value;
      const constraints = {
        video: deviceId
          ? { deviceId: { exact: deviceId }, width: { ideal: 1920 }, height: { ideal: 1080 } }
          : { width: { ideal: 1920 }, height: { ideal: 1080 } },
        audio: false
      };
      stream = await navigator.mediaDevices.getUserMedia(constraints);
      await populateCameras();
      videoEl.srcObject = stream;
      await videoEl.play();
      webcamBtn.textContent = 'Stop Host Webcam';
      webcamBtn.className = 'btn-red';
      framesSent = 0;

      camTimer = setInterval(() => {
        if (!stream || videoEl.videoWidth === 0) return;
        canvasEl.width = videoEl.videoWidth;
        canvasEl.height = videoEl.videoHeight;
        ctx.drawImage(videoEl, 0, 0);
        canvasEl.toBlob(async (blob) => {
          if (!blob) return;
          try {
            await fetch('/api/webcam_frame', {
              method: 'POST',
              headers: { 'Content-Type': 'image/jpeg' },
              body: blob
            });
            framesSent += 1;
            camStatus.textContent = `Streaming host camera (${canvasEl.width}x${canvasEl.height}) | Frames: ${framesSent}`;
          } catch (_) {}
        }, 'image/jpeg', 0.85);
      }, 50);
    } catch (err) {
      camStatus.textContent = 'Webcam error (use localhost/HTTPS): ' + err.message;
    }
  }

  function stopWebcam() {
    if (camTimer) { clearInterval(camTimer); camTimer = null; }
    if (stream) {
      stream.getTracks().forEach(t => t.stop());
      stream = null;
    }
    webcamBtn.textContent = 'Start Host Webcam (getUserMedia -> Container)';
    webcamBtn.className = 'btn-green';
    camStatus.textContent = 'Host webcam stopped.';
  }
</script>
</body>
</html>
"""


class WebCameraHudServer(Node):
    def __init__(self):
        super().__init__('web_camera_hud_server')

        self.declare_parameter('port', 8080)
        self.declare_parameter('webcam_hfov_rad', 1.23)  # ~70.4 deg HFOV (Logitech C920)
        self.port = int(self.get_parameter('port').value)
        self.webcam_hfov_rad = float(self.get_parameter('webcam_hfov_rad').value)

        self.hud_lock = threading.Lock()
        self.hud_sub_lock = threading.Lock()
        self.hud_sub = None
        self.last_browser_poll_time = 0.0
        self.latest_hud_jpeg = None
        self.webcam_frame_count = 0

        # Publish /overhead_camera/image_raw & camera_info when host browser sends webcam frames
        self.cam_img_pub = self.create_publisher(Image, '/overhead_camera/image_raw', 10)
        self.cam_info_pub = self.create_publisher(CameraInfo, '/overhead_camera/camera_info', 10)
        self.task_pub = self.create_publisher(String, '/swarm/set_task', 10)
        self.restart_pub = self.create_publisher(String, '/swarm/request_restart', 10)
        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)

        self.hud_idle_timer = self.create_timer(1.0, self._check_hud_sub_idle)

        # Build default placeholder JPEG before first HUD message arrives
        placeholder = np.full((640, 1000, 3), 24, dtype=np.uint8)
        cv2.putText(
            placeholder, 'Drona Swarm Monitor: Waiting for ArUco HUD stream...',
            (220, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (200, 220, 240), 2, cv2.LINE_AA
        )
        ok, enc = cv2.imencode('.jpg', placeholder)
        if ok:
            self.latest_hud_jpeg = enc.tobytes()

        self.httpd = self._start_http_server()
        self.get_logger().info(
            f'Web Camera & Swarm HUD Server running at http://0.0.0.0:{self.port} '
            '(supports browser getUserMedia -> Container HTTP)'
        )

    def ensure_hud_subscription(self):
        with self.hud_sub_lock:
            self.last_browser_poll_time = time.time()
            if self.hud_sub is None:
                self.hud_sub = self.create_subscription(
                    Image, '/overhead_camera/aruco_debug', self.hud_image_cb, 2
                )

    def _check_hud_sub_idle(self):
        with self.hud_sub_lock:
            if self.hud_sub is not None and (time.time() - self.last_browser_poll_time) > 5.0:
                try:
                    self.destroy_subscription(self.hud_sub)
                except Exception:
                    pass
                self.hud_sub = None

    def hud_image_cb(self, msg: Image):
        if msg.width == 0 or msg.height == 0:
            return
        channels = max(1, len(msg.data) // (msg.width * msg.height))
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, channels))
        if channels == 3 and msg.encoding.lower() != 'bgr8':
            bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        elif channels == 1:
            bgr = cv2.cvtColor(arr[:, :, 0], cv2.COLOR_GRAY2BGR)
        else:
            bgr = arr

        ok, enc = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if ok:
            with self.hud_lock:
                self.latest_hud_jpeg = enc.tobytes()

    def ingest_webcam_jpeg(self, jpeg_bytes: bytes):
        buf = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if bgr is None:
            return False

        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        h, w, _ = rgb.shape
        stamp = self.get_clock().now().to_msg()

        img_msg = Image()
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = 'overhead_camera'
        img_msg.height = h
        img_msg.width = w
        img_msg.encoding = 'rgb8'
        img_msg.is_bigendian = 0
        img_msg.step = w * 3
        img_msg.data = rgb.tobytes()
        self.cam_img_pub.publish(img_msg)

        fx = (w / 2.0) / math.tan(self.webcam_hfov_rad / 2.0)
        info_msg = CameraInfo()
        info_msg.header = img_msg.header
        info_msg.height = h
        info_msg.width = w
        info_msg.k = [fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0]
        info_msg.p = [fx, 0.0, w / 2.0, 0.0, 0.0, fx, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.cam_info_pub.publish(info_msg)

        self.webcam_frame_count += 1
        return True

    def handle_web_command(self, cmd: str):
        cmd_clean = cmd.strip().lower()
        if cmd_clean in ('line_wave', 'circle_wave', 'land'):
            self.task_pub.publish(String(data=cmd_clean))
        elif cmd_clean in ('restart', 'randomize'):
            self.restart_pub.publish(String(data=cmd_clean))
            if cmd_clean == 'restart':
                self.reset_pub.publish(Empty())

    def _start_http_server(self):
        node = self

        class RequestHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass  # Suppress per-frame HTTP access logs

            def do_GET(self):
                path = urlparse(self.path).path
                if path == '/' or path == '/index.html':
                    body = DASHBOARD_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif path == '/api/hud.jpg':
                    node.ensure_hud_subscription()
                    with node.hud_lock:
                        jpeg = node.latest_hud_jpeg
                    if jpeg is None:
                        self.send_response(503)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(jpeg)))
                    self.end_headers()
                    self.wfile.write(jpeg)
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self):
                path = urlparse(self.path).path
                length = int(self.headers.get('Content-Length', '0'))
                body = self.rfile.read(length) if length > 0 else b''

                if path == '/api/webcam_frame':
                    ok = node.ingest_webcam_jpeg(body)
                    self.send_response(200 if ok else 400)
                    self.send_header('Content-Type', 'application/json')
                    self.end_headers()
                    self.wfile.write(b'{"ok":true}' if ok else b'{"ok":false}')
                elif path == '/api/command':
                    try:
                        payload = json.loads(body.decode('utf-8'))
                        cmd = str(payload.get('cmd', ''))
                        node.handle_web_command(cmd)
                        resp = json.dumps({'ok': True, 'cmd': cmd}).encode('utf-8')
                        self.send_response(200)
                    except Exception as exc:
                        resp = json.dumps({'ok': False, 'error': str(exc)}).encode('utf-8')
                        self.send_response(400)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(resp)))
                    self.end_headers()
                    self.wfile.write(resp)
                else:
                    self.send_response(404)
                    self.end_headers()

        ThreadingHTTPServer.allow_reuse_address = True
        server = ThreadingHTTPServer(('0.0.0.0', self.port), RequestHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self):
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebCameraHudServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
