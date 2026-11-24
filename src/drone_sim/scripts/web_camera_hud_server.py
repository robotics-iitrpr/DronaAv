#!/usr/bin/env python3
"""
Web Camera (getUserMedia + Direct V4L2) Bridge & Live Swarm HUD Server (Port 8080).

Real-Life & Airlink Hardened Features:
1. Backpressure-Guarded Browser Webcam Streaming (`inFlight` lock):
   Prevents overlapping HTTP POST queue buildup over high-RTT remote Airlink links,
   with live RTT/FPS display and resolution selector (720p / 480p WAN / 1080p).
2. Optional Direct Linux V4L2 USB Capture (`CAMERA_DEVICE`, `EAST_CAMERA_DEVICE`, `WEST_CAMERA_DEVICE`):
   Sub-10ms `MJPG` `CAP_PROP_BUFFERSIZE=1` capture for local/Docker `--device /dev/videoX` single or 3-cam T-bar rigs.
3. One-Click Floor & Camera Tilt Auto-Calibration (`Calibrate Floor / Tilt` button -> `/aruco/calibrate_floor`).
4. Tags live hardware frames with `frame_id='host_webcam'` to prevent clock-domain collisions with Gazebo sim time.
"""

import json
import math
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Empty, Int32, String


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
    button, select, input[type="text"] {
      background: #232b3a; color: var(--text); border: 1px solid var(--border);
      border-radius: 6px; padding: 8px 12px; font-size: 0.84rem;
    }
    button, select { cursor: pointer; }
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
    .cam-status { margin-left: auto; font-size: 0.81rem; color: var(--muted); }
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
    <button class="btn-amber" onclick="sendCmd('land')">Safe Land</button>
    <button class="btn-red" onclick="sendCmd('estop')">E-STOP (Kill Motors)</button>
    <button class="btn-green" onclick="sendCmd('calibrate_floor')">Calibrate Floor / Tilt</button>
    <button class="btn-green" onclick="sendCmd('restart')">Restart Sim</button>
    <button class="btn-amber" onclick="sendCmd('randomize')">Randomize Spawns</button>
    <span style="margin-left:auto; display:inline-flex; align-items:center; gap:6px;">
      <span style="font-size:0.82rem; color:var(--accent); font-weight:600;">Drones:</span>
      <button onclick="stepDrones(-1)" title="Decrease drones">-</button>
      <select id="droneCountSelect" onchange="setDroneCount(this.value)">
        <option value="1">1 Drone</option>
        <option value="2">2 Drones</option>
        <option value="3">3 Drones</option>
        <option value="4" selected>4 Drones</option>
        <option value="5">5 Drones</option>
        <option value="6">6 Drones</option>
        <option value="7">7 Drones</option>
        <option value="8">8 Drones</option>
        <option value="9">9 Drones</option>
        <option value="10">10 Drones</option>
      </select>
      <button onclick="stepDrones(1)" title="Increase drones">+</button>
    </span>
  </div>

  <div class="toolbar">
    <select id="camSelect"><option value="">Default Webcam</option></select>
    <select id="resSelect">
      <option value="1280x720" selected>1280x720 (Low-Latency Recommended)</option>
      <option value="960x540">960x540 (Remote Airlink WAN)</option>
      <option value="1920x1080">1920x1080 (Full HD)</option>
    </select>
    <button id="webcamBtn" class="btn-green" onclick="toggleWebcam()">Start Host Webcam (getUserMedia -&gt; Container)</button>
    <span class="cam-status" id="camStatus">Host webcam idle (using V4L2 or Gazebo camera if active).</span>
  </div>

  <div class="toolbar">
    <input id="droneIpsInput" type="text" placeholder="Pluto IPs: 192.168.4.1 or ip1,ip2" style="min-width:210px;" />
    <button class="btn-primary" onclick="applyDroneIps()">Connect Pluto IPs</button>
    <select id="markerSizeSelect" onchange="applyArucoConfig()">
      <option value="0.070">Tag: 7.0 cm</option>
      <option value="0.050">Tag: 5.0 cm</option>
      <option value="0.040">Tag: 4.0 cm</option>
    </select>
    <select id="ceilHeightSelect" onchange="applyArucoConfig()">
      <option value="3.048">Ceiling: 10ft (3.05m)</option>
      <option value="2.743">Ceiling: 9ft Airlink (2.74m)</option>
    </select>
    <a href="/api/telemetry.csv" download="drona_swarm_telemetry.csv" style="text-decoration:none;"><button type="button">Download CSV</button></a>
    <a href="/api/rubric_plot.png" target="_blank" style="text-decoration:none;"><button type="button" class="btn-green">Rubric Plot (9.4)</button></a>
    <span class="cam-status" id="hwStatus">MSP Bridge: Sim Standby</span>
  </div>

  <div class="hud-wrap">
    <img id="hudImg" src="/api/hud.jpg" alt="Swarm Monitor HUD" />
  </div>

  <video id="webcamVideo" autoplay playsinline muted></video>
  <canvas id="webcamCanvas"></canvas>
</div>

<script>
  const hudImg = document.getElementById('hudImg');
  const droneCountSelect = document.getElementById('droneCountSelect');
  const droneIpsInput = document.getElementById('droneIpsInput');
  const markerSizeSelect = document.getElementById('markerSizeSelect');
  const ceilHeightSelect = document.getElementById('ceilHeightSelect');
  const hwStatusEl = document.getElementById('hwStatus');
  const camSelect = document.getElementById('camSelect');
  const resSelect = document.getElementById('resSelect');
  const webcamBtn = document.getElementById('webcamBtn');
  const camStatus = document.getElementById('camStatus');
  const videoEl = document.getElementById('webcamVideo');
  const canvasEl = document.getElementById('webcamCanvas');
  const ctx = canvasEl.getContext('2d');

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

  async function sendCmd(cmd, extra = {}) {
    try {
      const res = await fetch('/api/command', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ cmd, ...extra })
      });
      const data = await res.json();
      if (data.num_drones) droneCountSelect.value = String(data.num_drones);
      camStatus.textContent = 'Sent command: ' + (data.cmd || cmd) + (data.num_drones ? ` (N=${data.num_drones})` : '');
    } catch (err) {
      camStatus.textContent = 'Command error: ' + err;
    }
  }

  function setDroneCount(val) {
    const n = Math.max(1, Math.min(10, parseInt(val, 10) || 4));
    droneCountSelect.value = String(n);
    sendCmd('set_drones', { count: n });
  }

  function stepDrones(delta) {
    const cur = parseInt(droneCountSelect.value, 10) || 4;
    setDroneCount(cur + delta);
  }

  function applyDroneIps() {
    sendCmd('set_drone_ips', { ips: droneIpsInput.value.trim() });
  }

  function applyArucoConfig() {
    sendCmd('set_aruco_config', {
      marker_size_m: parseFloat(markerSizeSelect.value),
      ceiling_height_m: parseFloat(ceilHeightSelect.value)
    });
  }

  async function syncServerState() {
    try {
      const res = await fetch('/api/state');
      const data = await res.json();
      if (data.num_drones && document.activeElement !== droneCountSelect) {
        droneCountSelect.value = String(data.num_drones);
      }
      if (typeof data.drone_ips === 'string' && document.activeElement !== droneIpsInput) {
        droneIpsInput.value = data.drone_ips;
      }
      if (typeof data.marker_size_m === 'number' && document.activeElement !== markerSizeSelect) {
        const mkStr = Number(data.marker_size_m).toFixed(3);
        if ([...markerSizeSelect.options].some(o => o.value === mkStr)) {
          markerSizeSelect.value = mkStr;
        }
      }
      if (typeof data.ceiling_height_m === 'number' && document.activeElement !== ceilHeightSelect) {
        const chStr = Number(data.ceiling_height_m).toFixed(3);
        if ([...ceilHeightSelect.options].some(o => o.value === chStr)) {
          ceilHeightSelect.value = chStr;
        }
      }
      if (typeof data.hw_status === 'string') {
        hwStatusEl.textContent = data.hw_status;
      }
    } catch (_) {}
  }
  syncServerState();
  setInterval(syncServerState, 1500);

  async function populateCameras() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.enumerateDevices) return;
    try {
      const devices = await navigator.mediaDevices.enumerateDevices();
      const vids = devices.filter(d => d.kind === 'videoinput');
      if (vids.length > 0) {
        const prev = camSelect.value;
        camSelect.innerHTML = '';
        vids.forEach((d, idx) => {
          const opt = document.createElement('option');
          opt.value = d.deviceId;
          opt.textContent = d.label || ('Camera ' + (idx + 1));
          camSelect.appendChild(opt);
        });
        if (prev) camSelect.value = prev;
      }
    } catch (_) {}
  }
  populateCameras();

  let stream = null;
  let streamingActive = false;
  let inFlight = false;
  let framesSent = 0;

  async function pumpNextFrame() {
    if (!streamingActive || !stream) return;
    if (inFlight || videoEl.videoWidth === 0) {
      setTimeout(pumpNextFrame, 12);
      return;
    }
    inFlight = true;
    const t0 = performance.now();
    canvasEl.width = videoEl.videoWidth;
    canvasEl.height = videoEl.videoHeight;
    ctx.drawImage(videoEl, 0, 0);
    canvasEl.toBlob(async (blob) => {
      if (!blob) {
        inFlight = false;
        if (streamingActive) setTimeout(pumpNextFrame, 25);
        return;
      }
      try {
        await fetch('/api/webcam_frame', {
          method: 'POST',
          headers: { 'Content-Type': 'image/jpeg' },
          body: blob
        });
        const rtt = Math.round(performance.now() - t0);
        framesSent += 1;
        camStatus.textContent = `Live ${canvasEl.width}x${canvasEl.height} | RTT: ${rtt}ms | Frames: ${framesSent}`;
      } catch (_) {}
      inFlight = false;
      const elapsed = performance.now() - t0;
      if (streamingActive) setTimeout(pumpNextFrame, Math.max(4, 45 - elapsed));
    }, 'image/jpeg', 0.82);
  }

  async function toggleWebcam() {
    if (stream) {
      stopWebcam();
      return;
    }
    try {
      const deviceId = camSelect.value;
      const [rw, rh] = (resSelect.value || '1280x720').split('x').map(Number);
      const vidCfg = { width: { ideal: rw }, height: { ideal: rh }, frameRate: { ideal: 25, max: 30 } };
      if (deviceId) vidCfg.deviceId = { exact: deviceId };
      stream = await navigator.mediaDevices.getUserMedia({ video: vidCfg, audio: false });
      await populateCameras();
      videoEl.srcObject = stream;
      await videoEl.play();
      webcamBtn.textContent = 'Stop Host Webcam';
      webcamBtn.className = 'btn-red';
      framesSent = 0;
      streamingActive = true;
      inFlight = false;
      pumpNextFrame();
    } catch (err) {
      camStatus.textContent = 'Webcam error (use localhost/HTTPS): ' + err.message;
    }
  }

  function stopWebcam() {
    streamingActive = false;
    inFlight = false;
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


def _parse_opencv_calib_file(path: str):
    """Lightweight OpenCV/ROS YAML or JSON camera calibration loader (zero PyYAML dependency)."""
    if not path or not os.path.isfile(path):
        return None, None
    try:
        txt = open(path, 'r', encoding='utf-8').read()
        if path.lower().endswith('.json'):
            obj = json.loads(txt)
            k_list = obj.get('camera_matrix', obj.get('K'))
            d_list = obj.get('distortion_coefficients', obj.get('D', []))
            if k_list and len(k_list) == 9:
                return [float(x) for x in k_list], [float(x) for x in d_list]
        # Parse standard ROS camera_calibration / OpenCV YAML `data: [ ... ]` blocks
        blocks = re.findall(r'data:\s*\[([^\]]+)\]', txt, flags=re.MULTILINE)
        if blocks:
            k_vals = [float(v.strip()) for v in blocks[0].split(',') if v.strip()]
            d_vals = [float(v.strip()) for v in blocks[1].split(',') if v.strip()] if len(blocks) >= 2 else []
            if len(k_vals) == 9:
                return k_vals, d_vals
    except Exception:
        pass
    return None, None


class WebCameraHudServer(Node):
    def __init__(self):
        super().__init__('web_camera_hud_server')

        self.declare_parameter('port', 8080)
        self.declare_parameter('num_drones', int(os.environ.get('NUM_DRONES', '4')))
        self.declare_parameter('drone_ips', os.environ.get('DRONE_IPS', ''))
        self.declare_parameter('marker_size_m', float(os.environ.get('MARKER_SIZE_M', '0.070')))
        self.declare_parameter('ceiling_height_m', float(os.environ.get('CEILING_HEIGHT_M', '3.048')))
        self.declare_parameter('webcam_hfov_rad', float(os.environ.get('WEBCAM_HFOV_RAD', '1.23')))
        self.declare_parameter('camera_calib_yaml', os.environ.get('CAMERA_CALIB_YAML', ''))
        self.declare_parameter('camera_device', os.environ.get('CAMERA_DEVICE', ''))
        self.declare_parameter('east_camera_device', os.environ.get('EAST_CAMERA_DEVICE', ''))
        self.declare_parameter('west_camera_device', os.environ.get('WEST_CAMERA_DEVICE', ''))
        self.declare_parameter('usb_width', int(os.environ.get('USB_CAM_WIDTH', '1280')))
        self.declare_parameter('usb_height', int(os.environ.get('USB_CAM_HEIGHT', '720')))
        self.declare_parameter('usb_fps', float(os.environ.get('USB_CAM_FPS', '25.0')))

        self.port = int(self.get_parameter('port').value)
        self.num_drones = max(1, min(10, int(self.get_parameter('num_drones').value)))
        self.drone_ips = str(self.get_parameter('drone_ips').value).strip()
        self.marker_size_m = max(0.02, min(0.25, float(self.get_parameter('marker_size_m').value)))
        self.ceiling_height_m = max(1.2, min(6.0, float(self.get_parameter('ceiling_height_m').value)))
        self.hw_status_text = 'MSP Bridge: Sim Standby' if not self.drone_ips else f'MSP Bridge: Waiting ({self.drone_ips})'
        self.webcam_hfov_rad = float(self.get_parameter('webcam_hfov_rad').value)
        calib_path = str(self.get_parameter('camera_calib_yaml').value).strip()
        self.calib_k, self.calib_d = _parse_opencv_calib_file(calib_path)

        self.hud_lock = threading.Lock()
        self.plot_lock = threading.Lock()
        self.hud_sub_lock = threading.Lock()
        self.hud_sub = None
        self.last_browser_poll_time = 0.0
        self.latest_hud_jpeg = None
        self.webcam_frame_count = 0
        self._stop_v4l2 = threading.Event()
        self._v4l2_threads = []

        self.cam_pubs = {
            'overhead': (
                self.create_publisher(Image, '/overhead_camera/image_raw', 5),
                self.create_publisher(CameraInfo, '/overhead_camera/camera_info', 5),
            ),
            'east': (
                self.create_publisher(Image, '/side_camera_east/image_raw', 5),
                self.create_publisher(CameraInfo, '/side_camera_east/camera_info', 5),
            ),
            'west': (
                self.create_publisher(Image, '/side_camera_west/image_raw', 5),
                self.create_publisher(CameraInfo, '/side_camera_west/camera_info', 5),
            ),
        }
        self.task_pub = self.create_publisher(String, '/swarm/set_task', 10)
        self.restart_pub = self.create_publisher(String, '/swarm/request_restart', 10)
        self.req_drones_pub = self.create_publisher(Int32, '/swarm/request_num_drones', 10)
        self.set_ips_pub = self.create_publisher(String, '/swarm/set_drone_ips', 10)
        self.aruco_cfg_pub = self.create_publisher(String, '/aruco/set_config', 10)
        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)
        self.estop_pub = self.create_publisher(Empty, '/swarm/emergency_stop', 10)
        self.calib_floor_pub = self.create_publisher(Empty, '/aruco/calibrate_floor', 10)
        self.create_subscription(Int32, '/swarm/set_num_drones', self._sync_drones_cb, 10)
        self.create_subscription(String, '/swarm/hw_status', self._hw_status_cb, 10)

        self.hud_idle_timer = self.create_timer(1.0, self._check_hud_sub_idle)

        placeholder = np.full((640, 1000, 3), 24, dtype=np.uint8)
        cv2.putText(
            placeholder, 'Drona Swarm Monitor: Waiting for ArUco HUD stream...',
            (220, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (200, 220, 240), 2, cv2.LINE_AA
        )
        ok, enc = cv2.imencode('.jpg', placeholder)
        if ok:
            self.latest_hud_jpeg = enc.tobytes()

        if self.calib_k is not None:
            self.get_logger().info(f'Loaded calibrated camera intrinsics from {calib_path}')

        for cam_key, param_name in (
            ('overhead', 'camera_device'),
            ('east', 'east_camera_device'),
            ('west', 'west_camera_device'),
        ):
            dev = str(self.get_parameter(param_name).value).strip()
            if dev:
                th = threading.Thread(target=self._v4l2_capture_loop, args=(cam_key, dev), daemon=True)
                th.start()
                self._v4l2_threads.append(th)

        self.httpd = self._start_http_server()
        self.get_logger().info(
            f'Web Camera & Swarm HUD Server running at http://0.0.0.0:{self.port} '
            '(backpressure getUserMedia + optional V4L2 direct capture)'
        )

    def _publish_bgr_frame(self, cam_key: str, bgr: np.ndarray):
        h, w = bgr.shape[:2]
        stamp = self.get_clock().now().to_msg()
        img_pub, info_pub = self.cam_pubs[cam_key]

        img_msg = Image()
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = 'host_webcam' if cam_key == 'overhead' else f'host_{cam_key}'
        img_msg.height = h
        img_msg.width = w
        img_msg.encoding = 'bgr8'
        img_msg.is_bigendian = 0
        img_msg.step = w * 3
        img_msg.data = bgr.tobytes()
        img_pub.publish(img_msg)

        info_msg = CameraInfo()
        info_msg.header = img_msg.header
        info_msg.height = h
        info_msg.width = w
        if self.calib_k is not None and cam_key == 'overhead':
            info_msg.k = list(self.calib_k)
            info_msg.d = list(self.calib_d or [])
            fx, fy, cx, cy = self.calib_k[0], self.calib_k[4], self.calib_k[2], self.calib_k[5]
            info_msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        else:
            # Diagonal/horizontal FOV mapping appropriate for 16:9 or 4:3 USB webcams (e.g. Logitech C920)
            fx = (w / 2.0) / math.tan(self.webcam_hfov_rad / 2.0)
            info_msg.k = [fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0]
            info_msg.d = []
            info_msg.p = [fx, 0.0, w / 2.0, 0.0, 0.0, fx, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        info_pub.publish(info_msg)

    def _v4l2_capture_loop(self, cam_key: str, dev_str: str):
        dev_arg = int(dev_str) if dev_str.isdigit() else dev_str
        w_req = int(self.get_parameter('usb_width').value)
        h_req = int(self.get_parameter('usb_height').value)
        fps_req = max(5.0, float(self.get_parameter('usb_fps').value))
        min_dt = 1.0 / fps_req

        self.get_logger().info(f'[V4L2] Opening {dev_str} for {cam_key} ({w_req}x{h_req} @ {fps_req:.0f}fps)...')
        while not self._stop_v4l2.is_set():
            cap = cv2.VideoCapture(dev_arg, getattr(cv2, 'CAP_V4L2', cv2.CAP_ANY))
            if not cap.isOpened():
                cap.release()
                time.sleep(1.5)
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w_req)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h_req)
            cap.set(cv2.CAP_PROP_FPS, fps_req)

            while not self._stop_v4l2.is_set():
                t0 = time.monotonic()
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                self._publish_bgr_frame(cam_key, frame)
                rem = min_dt - (time.monotonic() - t0)
                if rem > 0.002:
                    time.sleep(rem)
            cap.release()
            time.sleep(0.5)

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
        self._publish_bgr_frame('overhead', bgr)
        self.webcam_frame_count += 1
        return True

    def _sync_drones_cb(self, msg: Int32):
        self.num_drones = max(1, min(10, int(msg.data)))

    def _hw_status_cb(self, msg: String):
        try:
            obj = json.loads(msg.data)
            drones = obj.get('drones', [])
            if not drones:
                self.hw_status_text = 'MSP Bridge: Sim Standby'
                return
            parts = []
            for d in drones:
                tag = 'ARM' if d.get('armed') else ('CONN' if d.get('connected') else 'WAIT')
                bat = f" {d['battery_v']:.2f}V" if d.get('battery_v') is not None else ''
                parts.append(f"D{d.get('id')} {d.get('endpoint')} [{tag}{bat}]")
            self.hw_status_text = 'MSP: ' + ' | '.join(parts)
        except Exception:
            pass

    def _active_csv_path(self):
        for cand in (
            Path('/tmp/drona_swarm_telemetry.csv'),
            Path(__file__).resolve().parents[3] / 'telemetry_logs' / 'swarm_flight_log.csv',
        ):
            try:
                if cand.is_file() and cand.stat().st_size > 80:
                    return cand
            except OSError:
                pass
        return None

    def handle_web_command(self, cmd: str, payload: dict = None):
        cmd_clean = cmd.strip().lower()
        if cmd_clean in ('line_wave', 'circle_wave', 'land'):
            self.task_pub.publish(String(data=cmd_clean))
        elif cmd_clean == 'set_drones' and payload is not None:
            new_n = max(1, min(10, int(payload.get('count', self.num_drones))))
            self.num_drones = new_n
            self.req_drones_pub.publish(Int32(data=new_n))
        elif cmd_clean == 'set_drone_ips' and payload is not None:
            ips = str(payload.get('ips', '')).strip()
            self.drone_ips = ips
            self.hw_status_text = 'MSP Bridge: Sim Standby' if not ips else f'MSP Bridge: Connecting ({ips})'
            self.set_ips_pub.publish(String(data=ips))
        elif cmd_clean == 'set_aruco_config' and payload is not None:
            cfg = {}
            if payload.get('marker_size_m') is not None:
                ms = float(payload['marker_size_m'])
                if 0.02 <= ms <= 0.25:
                    self.marker_size_m = ms
                    cfg['marker_size_m'] = ms
            if payload.get('ceiling_height_m') is not None:
                ch = float(payload['ceiling_height_m'])
                if 1.2 <= ch <= 6.0:
                    self.ceiling_height_m = ch
                    cfg['ceiling_height_m'] = ch
            if cfg:
                self.aruco_cfg_pub.publish(String(data=json.dumps(cfg)))
        elif cmd_clean == 'estop':
            self.estop_pub.publish(Empty())
        elif cmd_clean == 'calibrate_floor':
            self.calib_floor_pub.publish(Empty())
        elif cmd_clean in ('restart', 'randomize'):
            self.restart_pub.publish(String(data=cmd_clean))
            if cmd_clean == 'restart':
                self.reset_pub.publish(Empty())

    def _start_http_server(self):
        node = self

        class RequestHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def _send_json_bytes(self, status_code: int, raw: bytes, no_store: bool = True):
                self.send_response(status_code)
                self.send_header('Content-Type', 'application/json')
                if no_store:
                    self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self):
                path = urlparse(self.path).path
                if path == '/' or path == '/index.html':
                    body = DASHBOARD_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif path == '/api/state':
                    body = json.dumps({
                        'ok': True,
                        'num_drones': node.num_drones,
                        'drone_ips': node.drone_ips,
                        'marker_size_m': node.marker_size_m,
                        'ceiling_height_m': node.ceiling_height_m,
                        'hw_status': node.hw_status_text,
                    }).encode('utf-8')
                    self._send_json_bytes(200, body)
                elif path == '/api/telemetry.csv':
                    csv_path = node._active_csv_path()
                    if csv_path is None:
                        self._send_json_bytes(404, b'{"ok":false,"error":"No telemetry CSV recorded yet"}')
                        return
                    csv_bytes = csv_path.read_bytes()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/csv; charset=utf-8')
                    self.send_header('Content-Disposition', 'attachment; filename="drona_swarm_telemetry.csv"')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(csv_bytes)))
                    self.end_headers()
                    self.wfile.write(csv_bytes)
                elif path == '/api/rubric_plot.png':
                    csv_path = node._active_csv_path()
                    if csv_path is None:
                        self._send_json_bytes(404, b'{"ok":false,"error":"No telemetry CSV recorded yet"}')
                        return
                    try:
                        scripts_dir = str(Path(__file__).resolve().parent)
                        if scripts_dir not in sys.path:
                            sys.path.insert(0, scripts_dir)
                        from evaluate_rubric_metrics import analyze_and_plot
                        out_png = Path('/tmp/rubric_evaluation_plots.png')
                        ev_path = Path('/tmp/drona_swarm_events.log')
                        with node.plot_lock:
                            analyze_and_plot(csv_path, ev_path, out_png)
                            png_bytes = out_png.read_bytes()
                        self.send_response(200)
                        self.send_header('Content-Type', 'image/png')
                        self.send_header('Cache-Control', 'no-store')
                        self.send_header('Content-Length', str(len(png_bytes)))
                        self.end_headers()
                        self.wfile.write(png_bytes)
                    except Exception as exc:
                        self._send_json_bytes(404, json.dumps({'ok': False, 'error': str(exc)}).encode('utf-8'))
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
                    self._send_json_bytes(200 if ok else 400, b'{"ok":true}' if ok else b'{"ok":false}', no_store=False)
                elif path == '/api/command':
                    try:
                        payload = json.loads(body.decode('utf-8'))
                        cmd = str(payload.get('cmd', ''))
                        node.handle_web_command(cmd, payload)
                        resp = json.dumps({
                            'ok': True,
                            'cmd': cmd,
                            'num_drones': node.num_drones,
                            'drone_ips': node.drone_ips,
                            'marker_size_m': node.marker_size_m,
                            'ceiling_height_m': node.ceiling_height_m,
                            'hw_status': node.hw_status_text,
                        }).encode('utf-8')
                        self._send_json_bytes(200, resp, no_store=False)
                    except Exception as exc:
                        resp = json.dumps({'ok': False, 'error': str(exc)}).encode('utf-8')
                        self._send_json_bytes(400, resp, no_store=False)
                else:
                    self.send_response(404)
                    self.end_headers()

        ThreadingHTTPServer.allow_reuse_address = True
        server = ThreadingHTTPServer(('0.0.0.0', self.port), RequestHandler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self):
        self._stop_v4l2.set()
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebCameraHudServer()
    ext_exc = getattr(rclpy.executors, 'ExternalShutdownException', KeyboardInterrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ext_exc):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
