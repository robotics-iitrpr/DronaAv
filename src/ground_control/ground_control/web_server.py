"""Zero-Node Static Web Portal Server for ground_control (optional).

Serves the production React/Three.js bundle from `web_portal/dist/` if built.
If `web_portal/dist/` is not yet built (e.g. on a machine without Node.js),
automatically serves an embedded lightweight zero-dependency live GCS console
that connects to `ws://127.0.0.1:8765` and `http://127.0.0.1:8080`.
"""

import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

FALLBACK_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>Pluto Swarm GCS — Zero-Node Live Console</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; margin: 0; background: #F0F7FF; color: #0F172A; }
  header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px;
           background: #fff; border-bottom: 1px solid #D6E6F7; padding: 10px 16px; }
  .pill { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; }
  .ok { background: #DCFCE7; color: #166534; } .warn { background: #FEF3C7; color: #92400E; } .err { background: #FFE4E6; color: #9F1239; }
  .btn { border: 1px solid #CBDCEB; background: #fff; color: #0F172A; padding: 6px 12px; border-radius: 8px; font-weight: 700; cursor: pointer; font-size: 12px; }
  .btn-arm { background: #ECFDF5; border-color: #6EE7B7; color: #047857; }
  .btn-land { background: #EFF6FF; border-color: #93C5FD; color: #0284C7; }
  .btn-disarm { background: #FFF1F2; border-color: #FDA4AF; color: #BE123C; }
  .btn-estop { background: #E11D48; border-color: #BE123C; color: #fff; padding: 8px 16px; font-size: 13px; }
  main { display: grid; grid-template-columns: 1.2fr 1fr; gap: 12px; padding: 12px 16px; max-width: 1500px; margin: 0 auto; }
  .card { background: #fff; border: 1px solid #D6E6F7; border-radius: 12px; padding: 12px; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .drone-card { border: 1px solid #E2EDF8; border-radius: 10px; padding: 10px; background: #F8FBFF; }
  canvas { width: 100%; height: 340px; border: 1px solid #E2EDF8; border-radius: 8px; background: #FAFDFE; }
  .checks { max-height: 290px; overflow-y: auto; font-size: 12px; }
  .chk { display: flex; justify-content: space-between; gap: 8px; padding: 4px 6px; border-bottom: 1px solid #F1F5F9; }
  .mono { font-family: ui-monospace, SFMono-Regular, monospace; }
  @media (max-width: 960px) { main { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<header>
  <div style="display:flex;align-items:center;gap:10px;">
    <strong>Pluto Swarm Mission Control (Zero-Node Fallback)</strong>
    <span id="wsBadge" class="pill err">WS DISCONNECTED</span>
    <span id="pfBadge" class="pill warn">PREFLIGHT: PENDING</span>
  </div>
  <div style="display:flex;flex-wrap:wrap;gap:8px;align-items:center;">
    <button class="btn btn-arm" onclick="armAll(true)">ARM ALL</button>
    <button class="btn btn-land" onclick="landAll()">SAFE LAND ALL</button>
    <button class="btn btn-disarm" onclick="armAll(false)">DISARM ALL</button>
    <button class="btn btn-estop" onclick="estop()">REMOTE E-STOP (KILL ALL)</button>
  </div>
</header>
<main>
  <section class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
      <strong>Live 2D Trajectory — Actual vs Target &amp; Planned Path</strong>
      <span class="mono" style="font-size:11px;color:#475569;">Solid=Actual | Dashed=Planned/Target | Ring=Target</span>
    </div>
    <canvas id="arena" width="680" height="360"></canvas>
    <h4 style="margin:12px 0 8px;">Per-Drone Fleet Controls (d1..d4)</h4>
    <div id="fleet" class="grid2"></div>
  </section>
  <section class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
      <strong>Pre-Flight Validation Matrix (Advisory / Non-Blocking)</strong>
      <span style="font-size:11px;color:#64748B;">Tip: build <code>web_portal/</code> with npm for full 3D cockpit</span>
    </div>
    <div id="checks" class="checks">Waiting for <code>/swarm/preflight_status</code> on <code>ws://127.0.0.1:8765</code>...</div>
    <h4 style="margin:12px 0 6px;">Overhead Camera Feed (MJPEG :8080)</h4>
    <img id="cam" style="width:100%;max-height:220px;object-fit:contain;border-radius:8px;border:1px solid #E2EDF8;background:#0F172A;"
         src="http://127.0.0.1:8080/stream?topic=/overhead_camera/aruco_debug&fps=15"
         onerror="this.alt='Camera stream idle (start aruco_localization + video_server)'" />
  </section>
</main>
<script>
const WS_URL = `ws://${location.hostname || '127.0.0.1'}:8765`;
const COLORS = ['#0284C7', '#059669', '#D97706', '#7C3AED'];
const drones = {};
for (let i = 1; i <= 4; i++) {
  drones[`d${i}`] = { id: i, ns: `d${i}`, color: COLORS[i-1], odom: null, sp: null, path: [], trail: [], armed: null, bat: null };
}
let ws = null, preflight = null;

function connect() {
  ws = new WebSocket(WS_URL);
  ws.onopen = () => {
    document.getElementById('wsBadge').textContent = 'WS LIVE (:8765)';
    document.getElementById('wsBadge').className = 'pill ok';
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
      const dm = t.match(/^\/(d[1-4])_(odom|trajectory_setpoint|trajectory_path|armed|sensor_data)$/);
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
        } else if (dm[2] === 'sensor_data' && typeof m.battery === 'number') {
          d.bat = m.battery;
        }
      }
    } catch (_) {}
  };
}
function sendRaw(obj) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(obj)); }
function armOne(i, val) {
  sendRaw({ op: 'call_service', service: `/d${i}_arm`, type: 'std_srvs/srv/SetBool', args: { data: val } });
}
function landOne(i) {
  sendRaw({ op: 'publish', topic: `/d${i}_land`, type: 'std_msgs/msg/Empty', msg: {} });
}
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
  const el = document.getElementById('checks');
  const rows = [];
  for (const [ns, d] of Object.entries(preflight.drones || {})) {
    for (const [k, c] of Object.entries(d.checks || {})) {
      if (c.status === 'N/A') continue;
      const cls = c.status === 'NOMINAL' ? 'ok' : (c.status === 'CRITICAL' ? 'err' : 'warn');
      rows.push(`<div class="chk"><span><strong class="mono">${ns}.${k}</strong> — ${c.reason}</span><span class="pill ${cls}">${c.status} (${c.value ?? ''})</span></div>`);
    }
  }
  el.innerHTML = rows.join('') || 'No active checks yet.';
}

function renderLoop() {
  const fleet = document.getElementById('fleet');
  fleet.innerHTML = Object.values(drones).map(d => `
    <div class="drone-card">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
        <strong class="mono" style="color:${d.color}">${d.ns}</strong>
        <span class="pill ${d.armed ? 'ok' : 'warn'}">${d.armed === null ? 'IDLE' : (d.armed ? 'ARMED' : 'DISARMED')}</span>
      </div>
      <div class="mono" style="font-size:11px;color:#334155;margin-bottom:6px;">
        Pos: ${d.odom ? `(${d.odom.x.toFixed(2)}, ${d.odom.y.toFixed(2)}, ${d.odom.z.toFixed(2)})` : 'N/A'}<br/>
        Tgt: ${d.sp ? `(${d.sp.x.toFixed(2)}, ${d.sp.y.toFixed(2)}, ${d.sp.z.toFixed(2)})` : 'N/A'} | Bat: ${d.bat ? d.bat.toFixed(2)+'V' : 'N/A'}
      </div>
      <div style="display:flex;gap:6px;">
        <button class="btn btn-arm" onclick="armOne(${d.id}, true)">Arm</button>
        <button class="btn btn-land" onclick="landOne(${d.id})">Land</button>
        <button class="btn btn-disarm" onclick="armOne(${d.id}, false)">Disarm</button>
      </div>
    </div>`).join('');

  const c = document.getElementById('arena');
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  const cx = c.width / 2, cy = c.height / 2, scale = 110;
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
      ctx.save(); ctx.strokeStyle = d.color; ctx.lineWidth = 2; ctx.globalAlpha = 0.6;
      ctx.beginPath(); d.trail.forEach((p, idx) => idx ? ctx.lineTo(toX(p.x), toY(p.y)) : ctx.moveTo(toX(p.x), toY(p.y)));
      ctx.stroke(); ctx.restore();
    }
    if (d.sp) {
      ctx.strokeStyle = d.color; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(toX(d.sp.x), toY(d.sp.y), 9, 0, Math.PI*2); ctx.stroke();
    }
    if (d.odom) {
      ctx.fillStyle = d.color;
      ctx.beginPath(); ctx.arc(toX(d.odom.x), toY(d.odom.y), 6, 0, Math.PI*2); ctx.fill();
      ctx.fillStyle = '#0F172A'; ctx.font = 'bold 11px monospace';
      ctx.fillText(`${d.ns} z=${d.odom.z.toFixed(2)}m`, toX(d.odom.x)+9, toY(d.odom.y)-6);
    }
  });
}
connect();
setInterval(renderLoop, 150);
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
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format: str, *args) -> None:
        return


def _find_dist_dir(explicit: Optional[str]) -> Optional[Path]:
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if (p / 'index.html').is_file():
            return p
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
    args, _unknown = parser.parse_known_args(argv)

    dist = _find_dist_dir(args.dist_dir or None)
    if dist is not None:
        handler = partial(SimpleHTTPRequestHandler, directory=str(dist))
        print(f'[ground_control.web_server] Serving built React Web Portal ({dist}) at http://127.0.0.1:{args.port}/')
    else:
        handler = FallbackPortalHandler
        print(
            f'[ground_control.web_server] web_portal/dist not built yet -> serving Zero-Node Live Console '
            f'at http://127.0.0.1:{args.port}/ (build web_portal/ with npm for full 3D cockpit)'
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
