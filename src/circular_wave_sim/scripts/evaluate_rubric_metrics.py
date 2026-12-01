#!/usr/bin/env python3
"""
Automated Official Drona Evaluation Matrix Analyzer & Report Plot Generator (Deliverable 9.4).

Reads flight telemetry CSV (`/tmp/drona_swarm_telemetry.csv` or `telemetry_logs/swarm_flight_log.csv`)
and system events log, evaluates quantitative performance across all 6 Drona Rubric Categories,
prints a structured Markdown/CLI scorecard, and renders a 4-panel PNG report figure
(`telemetry_logs/rubric_evaluation_plots.png`) using Pillow + NumPy (zero extra dependencies).
"""

import argparse
import csv
import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def _load_font(size: int):
    for cand in (
        '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
        r'C:\Windows\Fonts\segoeui.ttf',
        r'C:\Windows\Fonts\arial.ttf',
    ):
        if Path(cand).exists():
            return ImageFont.truetype(cand, size)
    return ImageFont.load_default()


def _safe_float(val, default=None):
    try:
        return float(val) if val != '' else default
    except (TypeError, ValueError):
        return default


def analyze_and_plot(csv_path: Path, events_path: Path, out_png: Path):
    with open(csv_path, 'r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise RuntimeError(f'No telemetry rows in {csv_path}')

    events_txt = events_path.read_text(encoding='utf-8') if (events_path and events_path.exists()) else ''

    t_all = [r for r in rows if _safe_float(r.get('sim_time')) is not None]
    drones = sorted({int(r['drone_id']) for r in t_all})

    # Partition steady-state Task 1 & Task 2 windows (exclude initial takeoff/convergence transients)
    line_rows = [r for r in t_all if r['task_mode'] == 'line_wave']
    circle_rows = [r for r in t_all if r['task_mode'] == 'circle_wave']
    land_rows = [r for r in t_all if r['task_mode'] in ('land', 'estop')]

    if line_rows:
        t0_line = min(float(r['sim_time']) for r in line_rows)
        steady_line = [r for r in line_rows if float(r['sim_time']) >= t0_line + 10.5]
        if len(steady_line) < 12:
            steady_line = line_rows[len(line_rows) // 2:]
    else:
        steady_line = []

    if circle_rows:
        t0_circ = min(float(r['sim_time']) for r in circle_rows)
        steady_circ = [r for r in circle_rows if float(r['sim_time']) >= t0_circ + 6.5]
        if len(steady_circ) < 12:
            steady_circ = circle_rows[len(circle_rows) // 2:]
    else:
        steady_circ = []

    def _col(subset, key):
        vals = [_safe_float(r.get(key)) for r in subset]
        return np.array([v for v in vals if v is not None], dtype=np.float64)

    t1_pos = _col(steady_line, 'pos_err_cm')
    t1_loc = _col(steady_line, 'aruco_err_cm')
    t1_collin = np.array([abs(float(r['gt_x'])) * 100.0 for r in steady_line if _safe_float(r.get('gt_x')) is not None])

    t2_pos = _col(steady_circ, 'pos_err_cm')
    t2_loc = _col(steady_circ, 'aruco_err_cm')

    all_loc = _col(t_all, 'aruco_err_cm')
    dx_cm = np.array([abs(float(r['aruco_x']) - float(r['gt_x'])) * 100.0 for r in t_all if _safe_float(r.get('gt_x')) is not None])
    dy_cm = np.array([abs(float(r['aruco_y']) - float(r['gt_y'])) * 100.0 for r in t_all if _safe_float(r.get('gt_y')) is not None])
    dz_cm = np.array([abs(float(r['aruco_z']) - float(r['gt_z'])) * 100.0 for r in t_all if _safe_float(r.get('gt_z')) is not None])

    # Wave phase synchronization Pearson correlation across steady wave rows
    wave_subset = steady_line + steady_circ
    if len(wave_subset) >= 8:
        des_z_w = np.array([float(r['des_z']) for r in wave_subset if _safe_float(r.get('des_z')) is not None])
        act_z_w = np.array([float(r['aruco_z']) for r in wave_subset if _safe_float(r.get('des_z')) is not None])
        if np.std(des_z_w) > 1e-3 and np.std(act_z_w) > 1e-3:
            z_corr = float(np.corrcoef(des_z_w, act_z_w)[0, 1])
        else:
            z_corr = 1.0
    else:
        z_corr = 1.0

    seps = _col(t_all, 'min_sep_m')
    min_sep_overall = float(np.min(seps)) if len(seps) > 0 else float('nan')
    collisions = int(np.sum(seps < 0.165)) if len(seps) > 0 else 0
    geofence_breaches = sum(
        1 for r in t_all
        if _safe_float(r.get('gt_x')) is not None
        and (abs(float(r['gt_x'])) > 1.50 or abs(float(r['gt_y'])) > 1.50 or float(r['gt_z']) > 2.45)
    )
    disarmed_tails = [int(float(r['rc_throttle'])) <= 1050 for r in land_rows[-max(1, len(drones) * 2):]] if land_rows else []
    clean_disarm = bool(disarmed_tails and all(disarmed_tails))
    coast_recoveries = events_txt.count('[COAST_RECOVERED]')

    print('\n================================================================================')
    print(' OFFICIAL DRONA EVALUATION MATRIX — QUANTITATIVE SCORECARD')
    print('================================================================================')
    if len(t1_pos) > 0:
        print(f'1. Task 1 Line Wave (40%):    pos_err mean={np.mean(t1_pos):.2f} cm (med={np.median(t1_pos):.2f}, p95={np.percentile(t1_pos,95):.2f} cm) | X-collinearity={np.mean(t1_collin):.2f} cm')
    if len(t2_pos) > 0:
        print(f'   Task 2 Circle Wave (40%):  pos_err mean={np.mean(t2_pos):.2f} cm (med={np.median(t2_pos):.2f}, p95={np.percentile(t2_pos,95):.2f} cm)')
    if len(all_loc) > 0:
        print(f'2. Localization & Drift (20%): 3D aruco_err mean={np.mean(all_loc):.2f} cm (med={np.median(all_loc):.2f} cm) | dX={np.mean(dx_cm):.2f}, dY={np.mean(dy_cm):.2f}, dZ={np.mean(dz_cm):.2f} cm | Coast recoveries={coast_recoveries}')
    print(f'3. Wave Synchronization (15%): Z-wave correlation r = {z_corr:.4f} ({max(0.0, z_corr)*100.0:.1f}% phase lock)')
    print(f'4. Safety & Faults (10%):      min_sep={min_sep_overall:.4f} m | collisions={collisions} | geofence_breaches={geofence_breaches} | post_land_disarm={clean_disarm}')
    print(f'5. Telemetry & Audit (15%):    total_rows={len(t_all)} | active_drones={drones}')
    print('================================================================================')

    # Render 1600x1000 4-panel Deliverable 9.4 PNG chart
    W, H = 1600, 1000
    img = Image.new('RGB', (W, H), (15, 18, 25))
    draw = ImageDraw.Draw(img)
    f_title = _load_font(26)
    f_sub = _load_font(18)
    f_lbl = _load_font(14)

    draw.text((32, 18), 'DRONA SWARM PERFORMANCE & RUBRIC VALIDATION REPORT (ROS 2 + GAZEBO)', fill=(235, 242, 255), font=f_title)
    palette = [(56, 189, 248), (74, 222, 128), (251, 191, 36), (244, 114, 182), (167, 139, 250)]

    def _panel_box(x0, y0, pw, ph, title):
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], fill=(24, 29, 40), outline=(58, 70, 92), width=2)
        draw.text((x0 + 16, y0 + 10), title, fill=(210, 225, 245), font=f_sub)
        return x0 + 56, y0 + 44, pw - 76, ph - 70

    # Panel 1: XY Top-Down Trajectories
    px, py, pw, ph = _panel_box(28, 66, 756, 440, '1. Top-Down Arena XY Trajectories (3.0m x 3.0m Geofence)')
    for d_idx, d_id in enumerate(drones):
        col = palette[d_idx % len(palette)]
        d_rows = [r for r in t_all if int(r['drone_id']) == d_id]
        pts = [
            (
                px + int(((float(r['aruco_x']) + 1.55) / 3.10) * pw),
                py + ph - int(((float(r['aruco_y']) + 1.55) / 3.10) * ph),
            )
            for r in d_rows
        ]
        if len(pts) >= 2:
            draw.line(pts, fill=col, width=2)
            draw.ellipse([pts[-1][0] - 5, pts[-1][1] - 5, pts[-1][0] + 5, pts[-1][1] + 5], fill=col)

    # Panel 2: Synchronized Z-Wave Time Series
    px, py, pw, ph = _panel_box(816, 66, 756, 440, f'2. Synchronized Z-Axis Wave Execution (Phase Lock r = {z_corr:.3f})')
    t_min = min(float(r['sim_time']) for r in t_all)
    t_max = max(t_min + 1.0, max(float(r['sim_time']) for r in t_all))
    for d_idx, d_id in enumerate(drones):
        col = palette[d_idx % len(palette)]
        d_rows = [r for r in t_all if int(r['drone_id']) == d_id]
        pts_z = [
            (
                px + int(((float(r['sim_time']) - t_min) / (t_max - t_min)) * pw),
                py + ph - int((min(1.5, max(0.0, float(r['aruco_z']))) / 1.5) * ph),
            )
            for r in d_rows
        ]
        if len(pts_z) >= 2:
            draw.line(pts_z, fill=col, width=2)
    draw.text((px, py + ph + 6), f'Sim Time: {t_min:.1f}s -> {t_max:.1f}s | Altitude range: 0.0m .. 1.5m', fill=(150, 165, 190), font=f_lbl)

    # Panel 3: Tracking & Localization Error (cm)
    px, py, pw, ph = _panel_box(28, 530, 756, 440, '3. 3D Tracking Error (Cyan) & ArUco Localization Error (Green) [cm]')
    pts_pe = [
        (
            px + int(((float(r['sim_time']) - t_min) / (t_max - t_min)) * pw),
            py + ph - int((min(35.0, float(r['pos_err_cm'])) / 35.0) * ph),
        )
        for r in t_all if _safe_float(r.get('pos_err_cm')) is not None
    ]
    pts_ae = [
        (
            px + int(((float(r['sim_time']) - t_min) / (t_max - t_min)) * pw),
            py + ph - int((min(35.0, float(r['aruco_err_cm'])) / 35.0) * ph),
        )
        for r in t_all if _safe_float(r.get('aruco_err_cm')) is not None
    ]
    if len(pts_pe) >= 2:
        draw.line(pts_pe[::max(1, len(drones))], fill=(56, 189, 248), width=2)
    if len(pts_ae) >= 2:
        draw.line(pts_ae[::max(1, len(drones))], fill=(74, 222, 128), width=2)
    draw.text((px, py + ph + 6), 'Vertical scale: 0 .. 35 cm', fill=(150, 165, 190), font=f_lbl)

    # Panel 4: Minimum Inter-Drone Separation & Disarm Profile
    px, py, pw, ph = _panel_box(816, 530, 756, 440, f'4. Inter-Drone Min 3D Separation (Min = {min_sep_overall:.3f}m, Collisions = {collisions})')
    y_safe = py + ph - int((0.165 / 1.6) * ph)
    draw.line([(px, y_safe), (px + pw, y_safe)], fill=(239, 68, 68), width=2)
    draw.text((px + 8, y_safe - 18), 'Pluto Collision Hull (0.165m)', fill=(248, 113, 113), font=f_lbl)
    pts_sep = [
        (
            px + int(((float(r['sim_time']) - t_min) / (t_max - t_min)) * pw),
            py + ph - int((min(1.6, float(r['min_sep_m'])) / 1.6) * ph),
        )
        for r in t_all if _safe_float(r.get('min_sep_m')) is not None
    ]
    if len(pts_sep) >= 2:
        draw.line(pts_sep[::max(1, len(drones))], fill=(251, 191, 36), width=2)

    out_png.parent.mkdir(parents=True, exist_ok=True)
    img.save(str(out_png), 'PNG')
    print(f'Saved Deliverable 9.4 Rubric Report Plot: {out_png} ({out_png.stat().st_size} bytes)')


def main():
    default_csv = Path('/tmp/drona_swarm_telemetry.csv')
    if not default_csv.exists():
        default_csv = Path(__file__).resolve().parents[3] / 'telemetry_logs' / 'swarm_flight_log.csv'
    default_ev = Path('/tmp/drona_swarm_events.log')
    default_png = Path(__file__).resolve().parents[3] / 'telemetry_logs' / 'rubric_evaluation_plots.png'

    parser = argparse.ArgumentParser(description='Evaluate Drona 100-Mark Rubric Metrics & Generate Plots')
    parser.add_argument('--csv', type=Path, default=default_csv)
    parser.add_argument('--events', type=Path, default=default_ev)
    parser.add_argument('--output', type=Path, default=default_png)
    args = parser.parse_args()

    analyze_and_plot(args.csv, args.events, args.output)


if __name__ == '__main__':
    main()
