"""Static Web Portal Server for ground_control.

Serves the production React/Three.js bundle from `web_portal/dist/` (auto-building
it via `npm` on startup if `dist/` is missing on a fresh clone or stale after a
`git pull`). If Node.js/npm is unavailable or offline before `dist/` is built,
falls back to a minimal zero-dependency live cockpit with an explicit notice.
"""

import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import shutil
import subprocess
from typing import Optional

FALLBACK_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>Pluto Swarm GCS — Daylight Studio Live Cockpit</title>
<style>
  :root { --bg:#F0F7FF; --card:#FFFFFF; --sub:#F8FBFF; --bdr:#D6E6F7; --ink:#0F172A; --mut:#475569; --sky:#0284C7; --ok:#059669; --warn:#D97706; --err:#E11D48; }
  * { box-sizing: border-box; }
  body { font-family: system-ui, -apple-system, sans-serif; margin: 0; background: var(--bg); color: var(--ink); }
  header { display:flex; flex-wrap:wrap; align-items:center; justify-content:space-between; gap:10px;
           background:var(--card); border-bottom:1px solid var(--bdr); padding:10px 16px; position:sticky; top:0; z-index:20; box-shadow:0 1px 3px rgba(15,23,42,.05); }
  .pill { padding:4px 10px; border-radius:999px; font-size:11px; font-weight:800; display:inline-flex; align-items:center; gap:5px; }
  .ok { background:#DCFCE7; color:#166534; border:1px solid #86EFAC; }
  .warn { background:#FEF3C7; color:#92400E; border:1px solid #FCD34D; }
  .err { background:#FFE4E6; color:#9F1239; border:1px solid #FDA4AF; }
  .sky { background:#E0F2FE; color:#075985; border:1px solid #7DD3FC; }
  .btn { border:1px solid #CBDCEB; background:#fff; color:var(--ink); padding:6px 11px; border-radius:8px; font-weight:700; cursor:pointer; font-size:11px; transition:.15s; }
  .btn:hover { background:#F1F6FC; }
  .btn-arm { background:#ECFDF5; border-color:#6EE7B7; color:#047857; }
  .btn-land { background:#EFF6FF; border-color:#93C5FD; color:#0284C7; }
  .btn-disarm { background:#FFF1F2; border-color:#FDA4AF; color:#BE123C; }
  .btn-estop { background:#E11D48; border-color:#BE123C; color:#fff; padding:8px 15px; font-size:12px; font-weight:800; }
  .switch-lbl { display:inline-flex; align-items:center; gap:7px; padding:5px 10px; border-radius:8px; border:1px solid var(--bdr); background:var(--sub); font-size:11px; font-weight:800; cursor:pointer; user-select:none; }
  .switch-lbl.active { background:#FEF3C7; border-color:#F59E0B; color:#92400E; }
  main { display:grid; grid-template-columns:1.25fr 1fr; gap:12px; padding:12px 16px; max-width:1680px; margin:0 auto; }
  .card { background:var(--card); border:1px solid var(--bdr); border-radius:14px; padding:12px; box-shadow:0 1px 2px rgba(15,23,42,.04); }
  .grid2 { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
  .drone-card { border:1px solid #D6E6F7; border-radius:12px; padding:10px; background:var(--sub); position:relative; overflow:hidden; }
  canvas.arena { width:100%; height:310px; border:1px solid #E2EDF8; border-radius:10px; background:#FAFDFE; display:block; }
  canvas.gyro { width:100%; height:155px; border:1px solid #E2EDF8; border-radius:10px; background:#FAFDFE; display:block; margin-top:6px; }
  .checks { max-height:310px; overflow-y:auto; font-size:11px; border:1px solid #E2EDF8; border-radius:10px; background:var(--sub); }
  .chk { display:flex; justify-content:space-between; align-items:center; gap:8px; padding:6px 8px; border-bottom:1px solid #E8F1FB; }
  .mono { font-family:ui-monospace, SFMono-Regular, Menlo, monospace; font-variant-numeric:tabular-nums; }
  @media (max-width:1024px) { main { grid-template-columns:1fr; } .grid2 { grid-template-columns:1fr; } }
</style>
</head>
<body>
<header>
  <div style="display:flex;flex-wrap:wrap;align-items:center;gap:8px;">
    <strong style="font-size:14px;">Pluto Swarm Mission Control</strong>
    <span class="pill warn" title="web_portal/dist is not built or npm failed — run: cd src/ground_control/web_portal && npm install && npm run build">FALLBACK UI (Build web_portal/dist for Full GCS)</span>
    <span id="wsBadge" class="pill err">WS DISCONNECTED</span>
    <span id="pfBadge" class="pill warn">PREFLIGHT: PENDING</span>
    <span id="latchBadge" class="pill sky" style="display:none;">IN-FLIGHT LATCH (LOW-BAT LIVE)</span>
  </div>
  <div style="display:flex;flex-wrap:wrap;gap:7px;align-items:center;">
    <label id="bypLbl" class="switch-lbl" title="Mask localization errors & unlock single-drone in-place arming without camera">
      <input type="checkbox" id="bypChk" onchange="toggleBypass(this.checked)" />
      <span id="bypTxt">Bypass Localization (No-Cam Arm)</span>
    </label>
    <button class="btn btn-arm" onclick="armAll(true)">ARM SWARM</button>
    <button class="btn btn-land" onclick="landAll()">SAFE LAND ALL</button>
    <button class="btn btn-disarm" onclick="armAll(false)">DISARM ALL</button>
    <button class="btn btn-estop" onclick="estop()">REMOTE E-STOP (KILL ALL)</button>
  </div>
</header>
<main>
  <section class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
      <strong style="font-size:13px;">Live Trajectory Arena — Actual (/dN_odom) vs Target &amp; Planned Path</strong>
      <span class="mono" style="font-size:10px;color:var(--mut);">Solid=Actual · Dashed=Planned Path · Ring=Setpoint</span>
    </div>
    <canvas id="arena" class="arena" width="760" height="320"></canvas>

    <div style="display:flex;justify-content:space-between;align-items:center;margin-top:10px;">
      <strong style="font-size:12px;">Live 3-Axis Gyroscope Stream — ωx (Roll) · ωy (Pitch) · ωz (Yaw) [dps]</strong>
      <select id="gyroDroneSel" class="btn mono" style="padding:3px 8px;">
        <option value="d1">d1</option><option value="d2">d2</option><option value="d3">d3</option><option value="d4">d4</option>
      </select>
    </div>
    <canvas id="gyroCanvas" class="gyro" width="760" height="155"></canvas>

    <h4 style="margin:12px 0 8px;font-size:12px;text-transform:uppercase;color:var(--mut);">Swarm Fleet Telemetry, Attitude Horizon &amp; Per-Drone Controls</h4>
    <div id="fleet" class="grid2"></div>
  </section>

  <section class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
      <strong style="font-size:13px;">MagisV2 Pre-Flight Validation Matrix (Advisory / Non-Blocking)</strong>
      <button class="btn" onclick="resetPreflight()">Reset Matrix</button>
    </div>
    <div id="checks" class="checks"><div style="padding:10px;color:var(--mut);">Waiting for <code>/swarm/preflight_status</code> on <code>ws://127.0.0.1:8765</code>...</div></div>

    <h4 style="margin:12px 0 6px;font-size:12px;text-transform:uppercase;color:var(--mut);">Overhead ArUco Camera Feed (MJPEG :8080)</h4>
    <img id="cam" style="width:100%;max-height:230px;object-fit:contain;border-radius:10px;border:1px solid #E2EDF8;background:#0F172A;"
         src="http://127.0.0.1:8080/stream?topic=/overhead_camera/aruco_debug&fps=15"
         onerror="this.alt='Camera stream idle (enable Bypass Localization for No-Cam bench test)'" />
  </section>
</main>
<script>
const WS_URL = `ws://${location.hostname || '127.0.0.1'}:8765`;
const COLORS = ['#0284C7', '#059669', '#D97706', '#7C3AED'];
const drones = {};
for (let i = 1; i <= 4; i++) {
  drones[`d${i}`] = {
    id: i, ns: `d${i}`, color: COLORS[i-1], odom: null, sp: null, path: [], trail: [],
    armed: null, bat: null, roll: 0, pitch: 0, yaw: 0, gx: 0, gy: 0, gz: 0,
    i2c: null, cyc: null, modes: [], motors: [], gyroHist: []
  };
}
let ws = null, preflight = null, bypassLoc = false;

function pushGyro(d, gx, gy, gz) {
  d.gx = gx; d.gy = gy; d.gz = gz;
  d.gyroHist.push({ gx, gy, gz });
  if (d.gyroHist.length > 180) d.gyroHist.shift();
}

function connect() {
  ws = new WebSocket(WS_URL);
  ws.onopen = () => {
    document.getElementById('wsBadge').textContent = 'WS LIVE (:8765)';
    document.getElementById('wsBadge').className = 'pill ok';
    if (bypassLoc) toggleBypass(true);
  };
  ws.onclose = () => {
    document.getElementById('wsBadge').textContent = 'WS RECONNECTING...';
    document.getElementById('wsBadge').className = 'pill err';
    setTimeout(connect, 1500);
  };
  ws.onmessage = (ev) => {
    try {
      const env = JSON.parse(ev.data);
      const t = env.topic || '';
      const m = env.msg || {};
      if (t === '/swarm/preflight_status' && typeof m.data === 'string') {
        preflight = JSON.parse(m.data);
        renderPreflight();
      }
      const dm = t.match(/^\/(d[1-4])_(odom|trajectory_setpoint|trajectory_path|armed|sensor_data|fc_status)$/);
      if (dm) {
        const d = drones[dm[1]];
        if (dm[2] === 'odom' && m.pose?.pose?.position) {
          const p = m.pose.pose.position;
          d.odom = { x: p.x, y: p.y, z: p.z };
          d.trail.push(d.odom); if (d.trail.length > 220) d.trail.shift();
        } else if (dm[2] === 'trajectory_setpoint' && m.pose?.pose?.position) {
          const p = m.pose.pose.position;
          d.sp = { x: p.x, y: p.y, z: p.z };
        } else if (dm[2] === 'trajectory_path' && Array.isArray(m.poses)) {
          d.path = m.poses.map(it => it.pose?.position).filter(Boolean);
        } else if (dm[2] === 'armed' && typeof m.data === 'boolean') {
          d.armed = m.data;
        } else if (dm[2] === 'sensor_data') {
          if (typeof m.battery === 'number') d.bat = m.battery;
          if (typeof m.roll === 'number') d.roll = m.roll;
          if (typeof m.pitch === 'number') d.pitch = m.pitch;
          if (typeof m.yaw === 'number') d.yaw = m.yaw;
          if (typeof m.gyro_x === 'number') pushGyro(d, m.gyro_x/16.4, (m.gyro_y||0)/16.4, (m.gyro_z||0)/16.4);
        } else if (dm[2] === 'fc_status' && typeof m.data === 'string') {
          const fc = JSON.parse(m.data);
          if (typeof fc.armed === 'boolean') d.armed = fc.armed;
          if (typeof fc.battery_v === 'number') d.bat = fc.battery_v;
          if (typeof fc.roll_deg === 'number') d.roll = fc.roll_deg;
          if (typeof fc.pitch_deg === 'number') d.pitch = fc.pitch_deg;
          if (typeof fc.yaw_deg === 'number') d.yaw = fc.yaw_deg;
          if (typeof fc.gyro_x === 'number') pushGyro(d, fc.gyro_x/16.4, (fc.gyro_y||0)/16.4, (fc.gyro_z||0)/16.4);
          if (fc.i2c_errors !== undefined) d.i2c = fc.i2c_errors;
          if (fc.cycle_time_us !== undefined) d.cyc = fc.cycle_time_us;
          if (Array.isArray(fc.active_modes)) d.modes = fc.active_modes;
          if (Array.isArray(fc.msp_motor)) d.motors = fc.msp_motor;
        }
      }
    } catch (_) {}
  };
}
function sendRaw(obj) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj)); }
function toggleBypass(enabled) {
  bypassLoc = Boolean(enabled);
  document.getElementById('bypLbl').className = bypassLoc ? 'switch-lbl active' : 'switch-lbl';
  document.getElementById('bypTxt').textContent = bypassLoc ? 'No-Cam Arm: ON (Loc Bypassed)' : 'Bypass Localization (No-Cam Arm)';
  sendRaw({ op: 'publish', topic: '/swarm/bypass_localization', type: 'std_msgs/msg/Bool', msg: { data: bypassLoc } });
  sendRaw({ op: 'publish', topic: '/swarm/preflight_ack', type: 'std_msgs/msg/String', msg: { data: JSON.stringify({ action: 'SET_BYPASS_LOCALIZATION', enabled: bypassLoc }) } });
}
function resetPreflight() {
  sendRaw({ op: 'publish', topic: '/swarm/preflight_ack', type: 'std_msgs/msg/String', msg: { data: JSON.stringify({ action: 'RESET_FLIGHT' }) } });
}
function armOne(i, val) {
  sendRaw({ op: 'call_service', service: `/d${i}_arm`, type: 'std_srvs/srv/SetBool', args: { data: val } });
  sendRaw({ op: 'publish', topic: `/d${i}_arm`, type: 'std_msgs/msg/Bool', msg: { data: val } });
}
function landOne(i) { sendRaw({ op: 'publish', topic: `/d${i}_land`, type: 'std_msgs/msg/Empty', msg: {} }); }
function calAcc(i) { sendRaw({ op: 'call_service', service: `/d${i}_calibrate_acc`, type: 'std_srvs/srv/Trigger', args: {} }); }
function armAll(val) { [1,2,3,4].forEach(i => armOne(i, val)); }
function landAll() { sendRaw({ op: 'publish', topic: '/swarm/land', type: 'std_msgs/msg/Empty', msg: {} }); }
function estop() {
  sendRaw({ op: 'publish', topic: '/swarm/emergency_stop', type: 'std_msgs/msg/Empty', msg: {} });
  armAll(false);
}
window.addEventListener('keydown', (e) => { if (e.altKey && e.shiftKey && e.key.toLowerCase() === 'x') estop(); });

function renderPreflight() {
  if (!preflight) return;
  const v = preflight.swarm_verdict || 'PENDING';
  const badge = document.getElementById('pfBadge');
  badge.textContent = `PREFLIGHT: ${v}`;
  badge.className = 'pill ' + (v === 'FLIGHT_READY' ? 'ok' : (v === 'NO_GO' ? 'err' : 'warn'));
  document.getElementById('latchBadge').style.display = preflight.latched ? 'inline-flex' : 'none';
  if (typeof preflight.bypass_localization === 'boolean' && preflight.bypass_localization !== bypassLoc) {
    bypassLoc = preflight.bypass_localization;
    document.getElementById('bypChk').checked = bypassLoc;
    document.getElementById('bypLbl').className = bypassLoc ? 'switch-lbl active' : 'switch-lbl';
  }
  const el = document.getElementById('checks');
  const rows = [];
  for (const [ns, d] of Object.entries(preflight.drones || {})) {
    for (const [k, c] of Object.entries(d.checks || {})) {
      if (c.status === 'N/A') continue;
      const cls = c.status === 'NOMINAL' ? 'ok' : (c.status === 'CRITICAL' ? 'err' : 'warn');
      rows.push(`<div class="chk"><span><strong class="mono">${ns}.${k}</strong> — ${c.reason}</span><span class="pill ${cls}">${c.status} (${c.value ?? ''})</span></div>`);
    }
  }
  el.innerHTML = rows.join('') || '<div style="padding:10px;">No active checks.</div>';
}

function horizonSvg(r, p, y) {
  const rc = Math.max(-40, Math.min(40, r||0)), pc = Math.max(-30, Math.min(30, p||0)) * 0.4;
  return `<svg width="42" height="42" viewBox="0 0 42 42" style="border-radius:50%;border:1px solid #94A3B8;flex-shrink:0;">
    <clipPath id="cp"><circle cx="21" cy="21" r="17"/></clipPath>
    <g clip-path="url(#cp)">
      <g transform="rotate(${-rc} 21 21) translate(0 ${pc})">
        <rect x="-10" y="-15" width="62" height="36" fill="#BAE6FD"/><rect x="-10" y="21" width="62" height="36" fill="#CBD5E1"/>
        <line x1="-10" y1="21" x2="52" y2="21" stroke="#0284C7" stroke-width="1.4"/>
      </g>
      <line x1="10" y1="21" x2="17" y2="21" stroke="#0F172A" stroke-width="1.8"/><line x1="25" y1="21" x2="32" y2="21" stroke="#0F172A" stroke-width="1.8"/>
      <circle cx="21" cy="21" r="1.8" fill="#E11D48"/>
    </g>
    <g transform="rotate(${y||0} 21 21)"><polygon points="21,1 18.8,5 23.2,5" fill="#0284C7"/></g>
  </svg>`;
}

function renderLoop() {
  const fleet = document.getElementById('fleet');
  fleet.innerHTML = Object.values(drones).map(d => {
    const critBat = d.armed && d.bat !== null && d.bat < 3.52;
    return `<div class="drone-card" style="border-top:3px solid ${d.color}">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:5px;">
        <strong class="mono" style="color:${d.color};font-size:12px;">${d.ns}</strong>
        <span class="pill ${d.armed ? 'ok' : 'warn'}">${d.armed === null ? 'IDLE' : (d.armed ? 'ARMED' : 'DISARMED')}</span>
      </div>
      ${critBat ? `<div class="pill err" style="width:100%;justify-content:center;margin-bottom:5px;">CRITICAL LOW BAT (${d.bat.toFixed(2)}V) — CLICK LAND!</div>` : ''}
      <div style="display:flex;gap:8px;align-items:center;margin-bottom:6px;">
        ${horizonSvg(d.roll, d.pitch, d.yaw)}
        <div class="mono" style="font-size:10px;color:#334155;line-height:1.45;">
          R:${d.roll.toFixed(1)}° P:${d.pitch.toFixed(1)}° ψ:${d.yaw.toFixed(0)}° · Bat: <strong>${d.bat ? d.bat.toFixed(2)+'V' : 'N/A'}</strong><br/>
          ω(dps): ${d.gx.toFixed(1)} / ${d.gy.toFixed(1)} / ${d.gz.toFixed(1)} ${d.i2c !== null ? `· I²C:${d.i2c}` : ''}<br/>
          Pos: ${d.odom ? `(${d.odom.x.toFixed(2)},${d.odom.y.toFixed(2)},${d.odom.z.toFixed(2)})` : 'N/A'} | Tgt: ${d.sp ? `(${d.sp.x.toFixed(2)},${d.sp.y.toFixed(2)},${d.sp.z.toFixed(2)})` : '—'}
        </div>
      </div>
      <div style="display:flex;flex-wrap:wrap;gap:5px;">
        <button class="btn btn-arm" onclick="armOne(${d.id}, true)">Arm</button>
        <button class="btn btn-land" onclick="landOne(${d.id})">Land</button>
        <button class="btn btn-disarm" onclick="armOne(${d.id}, false)">Disarm</button>
        ${!d.armed ? `<button class="btn" onclick="calAcc(${d.id})">Cal ACC</button>` : ''}
      </div>
    </div>`;
  }).join('');

  // Draw 2D Trajectory Arena
  const c = document.getElementById('arena'), ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  const cx = c.width / 2, cy = c.height / 2, scale = 105;
  ctx.strokeStyle = '#E2EDF8'; ctx.lineWidth = 1;
  for (let m = -3; m <= 3; m++) {
    ctx.beginPath(); ctx.moveTo(cx + m*scale, 0); ctx.lineTo(cx + m*scale, c.height); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, cy - m*scale); ctx.lineTo(c.width, cy - m*scale); ctx.stroke();
  }
  const toX = x => cx + x * scale, toY = y => cy - y * scale;
  Object.values(drones).forEach(d => {
    if (d.path.length >= 2) {
      ctx.save(); ctx.strokeStyle = d.color; ctx.setLineDash([5,4]); ctx.lineWidth = 1.6;
      ctx.beginPath(); d.path.forEach((p, idx) => idx ? ctx.lineTo(toX(p.x), toY(p.y)) : ctx.moveTo(toX(p.x), toY(p.y)));
      ctx.stroke(); ctx.restore();
    }
    if (d.trail.length >= 2) {
      ctx.save(); ctx.strokeStyle = d.color; ctx.lineWidth = 2; ctx.globalAlpha = 0.65;
      ctx.beginPath(); d.trail.forEach((p, idx) => idx ? ctx.lineTo(toX(p.x), toY(p.y)) : ctx.moveTo(toX(p.x), toY(p.y)));
      ctx.stroke(); ctx.restore();
    }
    if (d.sp) { ctx.strokeStyle = d.color; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(toX(d.sp.x), toY(d.sp.y), 9, 0, Math.PI*2); ctx.stroke(); }
    if (d.odom) {
      ctx.fillStyle = d.color; ctx.beginPath(); ctx.arc(toX(d.odom.x), toY(d.odom.y), 6, 0, Math.PI*2); ctx.fill();
      ctx.fillStyle = '#0F172A'; ctx.font = 'bold 11px monospace';
      ctx.fillText(`${d.ns} z=${d.odom.z.toFixed(2)}m`, toX(d.odom.x)+9, toY(d.odom.y)-6);
    }
  });

  // Draw Live 3-Axis Gyroscope Canvas
  const gc = document.getElementById('gyroCanvas'), gctx = gc.getContext('2d');
  gctx.clearRect(0, 0, gc.width, gc.height);
  const sel = drones[document.getElementById('gyroDroneSel').value] || drones.d1;
  const hist = sel.gyroHist;
  const maxAbs = Math.max(10, ...hist.flatMap(h => [Math.abs(h.gx), Math.abs(h.gy), Math.abs(h.gz)]));
  const gyMid = gc.height / 2;
  gctx.strokeStyle = '#E2EDF8'; gctx.beginPath(); gctx.moveTo(0, gyMid); gctx.lineTo(gc.width, gyMid); gctx.stroke();
  [['gx','#0284C7'],['gy','#059669'],['gz','#D97706']].forEach(([k, col]) => {
    if (hist.length < 2) return;
    gctx.strokeStyle = col; gctx.lineWidth = 1.8; gctx.beginPath();
    hist.forEach((pt, idx) => {
      const px = (idx / 179) * gc.width;
      const py = gyMid - (pt[k] / maxAbs) * (gyMid - 12);
      idx ? gctx.lineTo(px, py) : gctx.moveTo(px, py);
    });
    gctx.stroke();
  });
}
connect();
setInterval(renderLoop, 120);
</script>
</body>
</html>
"""


class FallbackPortalHandler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        data = FALLBACK_HTML.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Expires', '0')
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format: str, *args) -> None:
        return


class _NoCacheDistHandler(SimpleHTTPRequestHandler):
    """Serve built Vite bundle while preventing stale browser caching of index.html."""

    def end_headers(self) -> None:
        path_only = self.path.split('?', 1)[0]
        if path_only in ('', '/') or path_only.endswith('.html'):
            self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Expires', '0')
        super().end_headers()

    def log_message(self, format: str, *args) -> None:
        return


def _find_web_portal_dir(explicit_dist: Optional[str] = None) -> Optional[Path]:
    if explicit_dist:
        p = Path(explicit_dist).expanduser().resolve()
        if (p.parent / 'package.json').is_file():
            return p.parent
    here = Path(__file__).resolve()
    cwd = Path.cwd().resolve()
    candidates = []
    for base in (*here.parents, cwd, *cwd.parents):
        candidates.append(base / 'web_portal')
        candidates.append(base / 'src' / 'ground_control' / 'web_portal')
    for cand in candidates:
        if (cand / 'package.json').is_file():
            return cand
    return None


def _dist_needs_build(portal_dir: Path) -> bool:
    dist_index = portal_dir / 'dist' / 'index.html'
    if not dist_index.is_file():
        return True
    dist_mtime = dist_index.stat().st_mtime
    watch_files = (
        'package.json',
        'package-lock.json',
        'index.html',
        'vite.config.ts',
        'tsconfig.json',
        'tailwind.config.js',
        'postcss.config.js',
    )
    for rel in watch_files:
        p = portal_dir / rel
        if p.is_file() and p.stat().st_mtime > dist_mtime:
            return True
    src_dir = portal_dir / 'src'
    if src_dir.is_dir():
        for f in src_dir.rglob('*'):
            if f.is_file() and f.stat().st_mtime > dist_mtime:
                return True
    return False


def _ensure_dist_built(portal_dir: Path) -> bool:
    """Install dependencies if missing and build `dist/` when missing or stale."""
    if not _dist_needs_build(portal_dir):
        return True
    npm_bin = shutil.which('npm')
    if not npm_bin:
        print(
            '[ground_control.web_server] WARNING: `npm` not found on PATH; cannot auto-build '
            f'{portal_dir / "dist"}. Install Node.js >= 18 and run `npm install && npm run build`.',
            flush=True,
        )
        return (portal_dir / 'dist' / 'index.html').is_file()

    try:
        if not (portal_dir / 'node_modules').is_dir():
            cmd = [npm_bin, 'ci'] if (portal_dir / 'package-lock.json').is_file() else [npm_bin, 'install']
            print(f'[ground_control.web_server] Installing web_portal dependencies ({cmd[1]})...', flush=True)
            subprocess.run(cmd, cwd=str(portal_dir), check=True, timeout=180)
        print(f'[ground_control.web_server] Building React Web Portal bundle in {portal_dir}...', flush=True)
        subprocess.run([npm_bin, 'run', 'build'], cwd=str(portal_dir), check=True, timeout=120)
    except (OSError, subprocess.SubprocessError) as exc:
        print(
            f'[ground_control.web_server] WARNING: auto-build failed ({exc}); '
            'falling back if no previous dist exists.',
            flush=True,
        )
    return (portal_dir / 'dist' / 'index.html').is_file()


def _find_dist_dir(explicit: Optional[str], auto_build: bool = True) -> Optional[Path]:
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if (p / 'index.html').is_file():
            return p
    portal_dir = _find_web_portal_dir(explicit)
    if portal_dir is not None:
        if auto_build:
            _ensure_dist_built(portal_dir)
        dist = portal_dir / 'dist'
        if (dist / 'index.html').is_file():
            return dist
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / 'web_portal' / 'dist'
        if (cand / 'index.html').is_file():
            return cand
        cand2 = parent / 'src' / 'ground_control' / 'web_portal' / 'dist'
        if (cand2 / 'index.html').is_file():
            return cand2
    return None


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description='Static GCS Web Portal server')
    parser.add_argument('--port', type=int, default=5173)
    parser.add_argument('--host', type=str, default='0.0.0.0')
    parser.add_argument('--dist-dir', type=str, default='')
    parser.add_argument('--no-auto-build', action='store_true', default=False)
    args, _unknown = parser.parse_known_args(argv)

    dist = _find_dist_dir(args.dist_dir or None, auto_build=not args.no_auto_build)
    if dist is not None:
        handler = partial(_NoCacheDistHandler, directory=str(dist))
        print(f'[ground_control.web_server] Serving built React Web Portal ({dist}) at http://127.0.0.1:{args.port}/')
    else:
        handler = FallbackPortalHandler
        print(
            f'[ground_control.web_server] WARNING: web_portal/dist not built -> serving Fallback Cockpit '
            f'at http://127.0.0.1:{args.port}/ (run: cd src/ground_control/web_portal && npm install && npm run build)'
        )

    server = ThreadingHTTPServer((args.host, int(args.port)), handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
