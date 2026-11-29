#!/usr/bin/env python3
"""Summarise and plot a CSV written by hover_logger.py.

    python3 analyze_hover.py hover1.csv                 # whole armed period
    python3 analyze_hover.py hover1.csv --start 8 --end 40   # only t = 8..40 s (log time)

Needs numpy; matplotlib is optional (without it you only get the text summary).
"""
import argparse
import csv
import math

import numpy as np


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    cols = {}
    for k in rows[0].keys():
        cols[k] = np.array([float(r[k]) if r[k] not in ('', None) else np.nan for r in rows])
    return cols


def circ_conc(angles, w):
    """Resultant length 0..1 of directions (1 = always the same direction)."""
    if len(angles) == 0 or np.sum(w) <= 0:
        return float('nan'), float('nan')
    c, s = np.sum(w * np.cos(angles)), np.sum(w * np.sin(angles))
    return math.hypot(c, s) / np.sum(w), math.degrees(math.atan2(s, c))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--start', type=float, default=None, help='log time to start (s)')
    ap.add_argument('--end', type=float, default=None, help='log time to stop (s)')
    ap.add_argument('--skip-after-arm', type=float, default=6.0,
                    help='ignore this many seconds after arming (takeoff), default 6')
    ap.add_argument('--no-plot', action='store_true')
    a = ap.parse_args()

    d = load(a.csv)
    t = d['t']
    sel = (d['armed'] == 1) & np.isfinite(d['x']) & np.isfinite(d['sp_x']) & (d['odom_age'] < 0.2)
    if a.start is None and a.end is None and sel.any():
        sel &= t >= t[sel][0] + a.skip_after_arm
    if a.start is not None:
        sel &= t >= a.start
    if a.end is not None:
        sel &= t <= a.end
    n = int(sel.sum())
    print(f'\nFile: {a.csv}   rows: {len(t)}   used: {n}  ({n / 20.0:.1f} s at 20 Hz)')
    if n < 40:
        print('Too few usable rows (need armed, fresh odom and a setpoint). Try --start/--end or a longer log.')
        return

    ts = t[sel]
    ex, ey, ez = (d['x'][sel] - d['sp_x'][sel]), (d['y'][sel] - d['sp_y'][sel]), (d['z'][sel] - d['sp_z'][sel])
    print('\n--- Position error (actual - target), cm ---')
    for name, e in (('x', ex), ('y', ey), ('z', ez)):
        print(f'  {name}: mean {100 * e.mean():+6.1f}   rms {100 * math.sqrt(np.mean(e ** 2)):5.1f}   max {100 * np.abs(e).max():5.1f}')
    hor = np.hypot(ex, ey)
    print(f'  horizontal: mean {100 * hor.mean():.1f}   max {100 * hor.max():.1f}')

    print('\n--- Localization health (whole log) ---')
    age = d['odom_age']
    ok = np.isfinite(age)
    print(f'  odom older than 0.10 s: {100 * np.mean(age[ok] > 0.10):.1f}% of rows   older than 0.30 s: {100 * np.mean(age[ok] > 0.30):.1f}%')
    still = np.hypot(np.diff(d['x'][sel]), np.diff(d['y'][sel]))
    print(f'  velocity noise (std of vx, vy): {100 * np.nanstd(d["vx"][sel]):.1f} / {100 * np.nanstd(d["vy"][sel]):.1f} cm/s')
    print(f'  largest single-step position jump: {100 * still.max():.1f} cm')

    print('\n--- Commands sent ---')
    rr, rp, rt = d['rc_roll'][sel], d['rc_pitch'][sel], d['rc_throttle'][sel]
    print(f'  rc_roll  mean {np.nanmean(rr):6.0f} (offset {np.nanmean(rr) - 1500:+.0f})  std {np.nanstd(rr):4.0f}')
    print(f'  rc_pitch mean {np.nanmean(rp):6.0f} (offset {np.nanmean(rp) - 1500:+.0f})  std {np.nanstd(rp):4.0f}')
    print(f'  rc_throttle mean {np.nanmean(rt):6.0f}  std {np.nanstd(rt):4.0f}')
    sat = np.mean((np.abs(rr - 1500) >= 95) | (np.abs(rp - 1500) >= 95)) * 100
    print(f'  time at/near the 20 deg tilt limit: {sat:.0f}%')

    print('\n--- Oscillation (dominant period of the horizontal error) ---')
    dt = np.median(np.diff(ts))
    osc = []
    for name, e in (('x', ex), ('y', ey)):
        e0 = e - e.mean()
        spec = np.abs(np.fft.rfft(e0 * np.hanning(len(e0))))
        freq = np.fft.rfftfreq(len(e0), dt)
        m = (freq > 0.05) & (freq < 5)
        k = np.argmax(spec[m])
        amp = 100 * 2 * spec[m][k] / np.sum(np.hanning(len(e0)))
        print(f'  {name}: strongest period {1 / freq[m][k]:.1f} s, amplitude about {amp:.1f} cm')
        osc.append((1 / freq[m][k], amp))

    print('\n--- Heading ---')
    yaw = d['yaw'][sel]
    yaw_u = np.degrees(np.unwrap(np.radians(yaw)))
    print(f'  yaw range during window: {yaw.min():.0f}..{yaw.max():.0f} deg   total change {yaw_u[-1] - yaw_u[0]:+.0f} deg   std {np.std(yaw_u):.1f}')
    mag = np.sqrt(d['mag_x'][sel] ** 2 + d['mag_y'][sel] ** 2 + d['mag_z'][sel] ** 2)
    print(f'  magnetometer magnitude: mean {np.nanmean(mag):.0f}, spread {100 * np.nanstd(mag) / max(np.nanmean(mag), 1e-9):.1f}% (big spread = disturbed compass)')

    print('\n--- Is the drift fixed to the world or to the drone body? ---')
    w = hor
    big = w > 0.02
    ang_w = np.arctan2(ey, ex)
    psi = np.radians(yaw)
    fwd = ex * np.cos(psi) + ey * np.sin(psi)       # controller's convention (yaw CCW-positive)
    left = -ex * np.sin(psi) + ey * np.cos(psi)
    ang_b = np.arctan2(left, fwd)
    Rw, dirw = circ_conc(ang_w[big], w[big])
    Rb, dirb = circ_conc(ang_b[big], w[big])
    print(f'  world frame: consistency {Rw:.2f}, mean direction {dirw:+.0f} deg from +X')
    print(f'  body  frame: consistency {Rb:.2f}, mean direction {dirb:+.0f} deg from the nose (+ = left)')
    print('  (consistency 1.0 = always the same direction, near 0 = all over the place)')

    print('\n--- Reading ---')
    notes = []
    if np.mean(age[ok] > 0.10) > 0.05:
        notes.append('Localization drops out often: check lighting, tag size/visibility, camera FPS.')
    if np.nanstd(d['vx'][sel]) > 0.08 or np.nanstd(d['vy'][sel]) > 0.08:
        notes.append('Velocity is noisy: the velocity loop (kp_vel/kd_vel) amplifies it. Try kd_vel = 0 first.')
    if sat > 15:
        notes.append('Often at the tilt limit: the drone cannot correct fast enough, or the target is too far/too aggressive.')
    if abs(np.nanmean(rr) - 1500) > 25 or abs(np.nanmean(rp) - 1500) > 25:
        notes.append('Roll/pitch sit away from 1500 on average: a steady lean (trim/CoG/accelerometer) that the controller is fighting.')
    big_osc = [(p, am) for p, am in osc if am > 3.0 and 1.0 < p < 12.0]
    if big_osc:
        p, am = max(big_osc, key=lambda q: q[1])
        notes.append(f'Slow oscillation: about {am:.0f} cm with a period of {p:.1f} s. Typical of too much gain for the lag '
                     f'(camera delay): try lower kp_pos/kp_vel or kd_vel = 0, one change at a time.')
    if Rb > Rw + 0.2 and Rb > 0.5:
        notes.append('Drift is more consistent in the BODY frame: points to a body-fixed lean (trim, centre of gravity, a prop or motor), not wind.')
    elif Rw > Rb + 0.2 and Rw > 0.5:
        notes.append('Drift is more consistent in the WORLD frame: points to air movement, or the camera frame vs yaw misalignment.')
    if abs(yaw_u[-1] - yaw_u[0]) > 20 or np.std(yaw_u) > 10:
        notes.append('Heading is wandering: drift direction will wander with it. Check compass and yaw hold.')
    print('  - ' + '\n  - '.join(notes) if notes else '  Nothing stands out; send me the CSV and the plot.')

    if a.no_plot:
        return
    try:
        import matplotlib
        import matplotlib.pyplot as plt
    except ImportError:
        print('\n(matplotlib not installed: pip install matplotlib for plots)')
        return
    out = a.csv.rsplit('.', 1)[0] + '_report.png'
    fig, ax = plt.subplots(2, 2, figsize=(13, 9))
    sc = ax[0, 0].scatter(100 * d['x'][sel], 100 * d['y'][sel], c=ts, s=6, cmap='viridis')
    ax[0, 0].plot(100 * d['sp_x'][sel], 100 * d['sp_y'][sel], 'r--', lw=1, label='target')
    ax[0, 0].set_aspect('equal', 'datalim')
    ax[0, 0].set_title('Top view (cm), colour = time'); ax[0, 0].legend(); fig.colorbar(sc, ax=ax[0, 0])
    ax[0, 1].plot(ts, 100 * ex, label='x err'); ax[0, 1].plot(ts, 100 * ey, label='y err'); ax[0, 1].plot(ts, 100 * ez, label='z err')
    ax[0, 1].set_title('Position error (cm)'); ax[0, 1].legend(); ax[0, 1].grid(True)
    ax[1, 0].plot(ts, rr, label='rc_roll'); ax[1, 0].plot(ts, rp, label='rc_pitch'); ax[1, 0].plot(ts, rt, label='rc_throttle')
    ax[1, 0].set_title('Commands sent'); ax[1, 0].legend(); ax[1, 0].grid(True)
    ax[1, 1].plot(ts, yaw_u, label='yaw (deg, unwrapped)'); ax[1, 1].set_title('Drone yaw'); ax[1, 1].grid(True)
    for axx in ax.flat[1:]:
        axx.set_xlabel('log time (s)')
    fig.tight_layout(); fig.savefig(out, dpi=110)
    print(f'\nPlot saved: {out}')


if __name__ == '__main__':
    main()
