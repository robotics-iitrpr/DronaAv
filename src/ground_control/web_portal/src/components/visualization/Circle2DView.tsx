import React, { useEffect, useRef } from 'react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { computeVisibleFootprintAtHeight } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';

export const Circle2DView: React.FC = () => {
  const radarCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const waveCanvasRef = useRef<HTMLCanvasElement | null>(null);

  const params = useSwarmStore((s) => s.formationParams);
  const overlays = useSwarmStore((s) => s.overlays);
  const circleMetrics = useSwarmStore((s) => s.kpis.circleMetrics);

  useEffect(() => {
    let rafId = 0;

    const renderBoth = () => {
      renderOrbitRadar();
      renderAltitudeWaveform();
      rafId = window.requestAnimationFrame(renderBoth);
    };

    const renderOrbitRadar = () => {
      const canvas = radarCanvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      const width = Math.max(260, Math.floor(rect.width));
      const height = Math.max(240, Math.floor(rect.height));
      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);
      ctx.fillStyle = '#F6FBFF';
      ctx.fillRect(0, 0, width, height);

      const cx = width * 0.5;
      const cy = height * 0.5;
      const maxSpanM = Math.max(
        2.1,
        params.circleRadius * 1.45,
        params.geofenceHalfX * 1.08
      );
      const pxPerM = (Math.min(width, height) * 0.44) / maxSpanM;

      const toX = (x: number) => cx + x * pxPerM;
      const toY = (y: number) => cy - y * pxPerM;

      // Polar & Cartesian studio grid
      ctx.strokeStyle = '#DCE9F6';
      ctx.lineWidth = 1;
      for (let g = -2; g <= 2; g += 0.5) {
        ctx.beginPath();
        ctx.moveTo(toX(g), 14);
        ctx.lineTo(toX(g), height - 14);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(14, toY(g));
        ctx.lineTo(width - 14, toY(g));
        ctx.stroke();
      }

      // Geofence square
      if (overlays.geofenceBox) {
        ctx.save();
        ctx.strokeStyle = '#64748B';
        ctx.setLineDash([5, 4]);
        ctx.strokeRect(
          toX(-params.geofenceHalfX),
          toY(params.geofenceHalfY),
          params.geofenceHalfX * 2 * pxPerM,
          params.geofenceHalfY * 2 * pxPerM
        );
        ctx.restore();
      }

      // Crest Camera FOV Footprint
      if (overlays.cameraFovCone) {
        const crestFp = computeVisibleFootprintAtHeight(
          params.ceilingHeight,
          params.zBase + params.amplitude,
          params.cameraHfovDeg
        );
        ctx.save();
        ctx.strokeStyle = '#0284C7';
        ctx.fillStyle = 'rgba(56, 189, 248, 0.06)';
        ctx.setLineDash([4, 3]);
        const rx = toX(-crestFp.halfWidthX);
        const ry = toY(crestFp.halfWidthY);
        const rw = crestFp.halfWidthX * 2 * pxPerM;
        const rh = crestFp.halfWidthY * 2 * pxPerM;
        ctx.fillRect(rx, ry, rw, rh);
        ctx.strokeRect(rx, ry, rw, rh);
        ctx.restore();
      }

      // Target Orbit Circle of Radius R
      if (overlays.expectedPath) {
        ctx.save();
        ctx.strokeStyle = '#0284C7';
        ctx.lineWidth = 2;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        ctx.arc(cx, cy, params.circleRadius * pxPerM, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }

      const nowMs = performance.now();
      const drones = telemetryBuffer.orderedIds
        .map((id) => telemetryBuffer.drones.get(id))
        .filter((d): d is NonNullable<typeof d> => Boolean(d));

      // Pairwise chord clearance highlights
      for (let i = 0; i < drones.length; i += 1) {
        for (let j = i + 1; j < drones.length; j += 1) {
          const a = drones[i];
          const b = drones[j];
          const dist = Math.hypot(
            a.position.x - b.position.x,
            a.position.y - b.position.y,
            a.position.z - b.position.z
          );
          if (dist < params.dSafe) {
            ctx.save();
            ctx.strokeStyle = '#E11D48';
            ctx.lineWidth = 2.8;
            ctx.beginPath();
            ctx.moveTo(toX(a.position.x), toY(a.position.y));
            ctx.lineTo(toX(b.position.x), toY(b.position.y));
            ctx.stroke();
            ctx.restore();
          }
        }
      }

      for (const d of drones) {
        const ax = toX(d.position.x);
        const ay = toY(d.position.y);
        const tx = toX(d.targetPosition.x);
        const ty = toY(d.targetPosition.y);
        const isLost =
          d.lastOdomMs === 0 ||
          nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

        // Orbit Trail
        if (overlays.actualTrails && d.trailCount >= 2) {
          const pts = telemetryBuffer.readOrderedTrail(d.id);
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.35;
          ctx.lineWidth = 2;
          ctx.beginPath();
          pts.forEach((p, idx) => {
            if (idx === 0) ctx.moveTo(toX(p.x), toY(p.y));
            else ctx.lineTo(toX(p.x), toY(p.y));
          });
          ctx.stroke();
          ctx.restore();
        }

        // Drift Tether
        if (overlays.driftTethers) {
          ctx.save();
          ctx.strokeStyle = '#D97706';
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.moveTo(ax, ay);
          ctx.lineTo(tx, ty);
          ctx.stroke();
          ctx.restore();
        }

        // Target slot ring
        if (overlays.expectedPath) {
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.setLineDash([3, 2]);
          ctx.beginPath();
          ctx.arc(tx, ty, 8, 0, Math.PI * 2);
          ctx.stroke();
          ctx.restore();
        }

        // Drone Marker + Yaw Heading Arrow
        ctx.save();
        ctx.globalAlpha = isLost ? 0.3 : 1.0;
        const yawRad = (d.yawDeg * Math.PI) / 180;
        const tipX = ax + Math.cos(yawRad) * 15;
        const tipY = ay - Math.sin(yawRad) * 15;
        ctx.strokeStyle = d.color;
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(tipX, tipY);
        ctx.stroke();

        ctx.fillStyle = d.color;
        ctx.beginPath();
        ctx.arc(ax, ay, 6.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#FFFFFF';
        ctx.lineWidth = 1.8;
        ctx.stroke();
        ctx.restore();

        ctx.font = 'bold 10px ui-monospace, monospace';
        ctx.fillStyle = isLost ? '#E11D48' : '#0F172A';
        ctx.textAlign = 'center';
        ctx.fillText(d.namespace, ax, ay - 11);
      }

      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText(
        `Top-Down Orbit Radar (X–Y, R = ${params.circleRadius.toFixed(2)}m)`,
        12,
        18
      );
      ctx.restore();
    };

    const renderAltitudeWaveform = () => {
      const canvas = waveCanvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      const width = Math.max(260, Math.floor(rect.width));
      const height = Math.max(240, Math.floor(rect.height));
      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);
      ctx.fillStyle = '#F6FBFF';
      ctx.fillRect(0, 0, width, height);

      const padL = 44;
      const padR = 16;
      const padT = 28;
      const padB = 28;
      const plotW = width - padL - padR;
      const plotH = height - padT - padB;

      const zMin = Math.max(0, params.zBase - params.amplitude - 0.35);
      const zMax = params.zBase + params.amplitude + 0.35;
      const toY = (z: number) =>
        padT + plotH - ((z - zMin) / Math.max(0.2, zMax - zMin)) * plotH;

      // Altitude horizontal gridlines
      ctx.strokeStyle = '#DCE9F6';
      ctx.font = '10px ui-monospace, monospace';
      ctx.fillStyle = '#475569';
      const steps = 4;
      for (let s = 0; s <= steps; s += 1) {
        const zVal = zMin + (s / steps) * (zMax - zMin);
        const py = toY(zVal);
        ctx.beginPath();
        ctx.moveTo(padL, py);
        ctx.lineTo(padL + plotW, py);
        ctx.stroke();
        ctx.textAlign = 'right';
        ctx.fillText(`${zVal.toFixed(2)}m`, padL - 5, py + 3);
      }

      const drones = telemetryBuffer.orderedIds
        .map((id) => telemetryBuffer.drones.get(id))
        .filter((d): d is NonNullable<typeof d> => Boolean(d));

      let latestT = 16;
      for (const d of drones) {
        if (d.zHistory.length > 0) {
          latestT = Math.max(latestT, d.zHistory[d.zHistory.length - 1].tSec);
        }
      }
      const windowSec = 16;
      const tStart = Math.max(0, latestT - windowSec);
      const toX = (t: number) => padL + ((t - tStart) / windowSec) * plotW;

      for (const d of drones) {
        if (d.zHistory.length < 2) continue;

        // Dashed target sine wave
        if (overlays.expectedPath) {
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.4;
          ctx.lineWidth = 1.3;
          ctx.setLineDash([4, 3]);
          ctx.beginPath();
          let started = false;
          for (const pt of d.zHistory) {
            if (pt.tSec < tStart) continue;
            const px = toX(pt.tSec);
            const py = toY(pt.zTarget);
            if (!started) {
              ctx.moveTo(px, py);
              started = true;
            } else {
              ctx.lineTo(px, py);
            }
          }
          ctx.stroke();
          ctx.restore();
        }

        // Solid actual Z_i(t) wave
        ctx.save();
        ctx.strokeStyle = d.color;
        ctx.lineWidth = 2.1;
        ctx.beginPath();
        let started = false;
        for (const pt of d.zHistory) {
          if (pt.tSec < tStart) continue;
          const px = toX(pt.tSec);
          const py = toY(pt.zActual);
          if (!started) {
            ctx.moveTo(px, py);
            started = true;
          } else {
            ctx.lineTo(px, py);
          }
        }
        ctx.stroke();
        ctx.restore();
      }

      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText(
        `Scrolling Phase-Shifted Altitude Z(t) (Δφ = ${(360 / Math.max(1, drones.length)).toFixed(0)}°)`,
        12,
        18
      );
      ctx.fillStyle = '#475569';
      ctx.font = '10px ui-monospace, monospace';
      ctx.textAlign = 'center';
      ctx.fillText('Rolling 16s Window (dashed = target, solid = actual)', padL + plotW * 0.5, height - 8);

      ctx.restore();
    };

    rafId = window.requestAnimationFrame(renderBoth);
    return () => window.cancelAnimationFrame(rafId);
  }, [overlays, params]);

  return (
    <div className="flex flex-col">
      <div className="grid h-[390px] grid-cols-1 divide-y divide-[#D6E6F7] lg:grid-cols-2 lg:divide-x lg:divide-y-0">
        <div className="h-full w-full">
          <canvas ref={radarCanvasRef} className="block h-full w-full" />
        </div>
        <div className="h-full w-full">
          <canvas ref={waveCanvasRef} className="block h-full w-full" />
        </div>
      </div>

      {/* Circular Wave Accuracy Strip */}
      <div className="grid grid-cols-2 gap-2.5 border-t border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2.5 sm:grid-cols-4 rounded-b-xl">
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Mean Radial Error |ΔR|
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {(circleMetrics.meanRadialErrorM * 100).toFixed(1)} cm
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Max Radial Error |ΔR|
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {(circleMetrics.maxRadialErrorM * 100).toFixed(1)} cm
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Angular Spacing Error
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {circleMetrics.angularSpacingErrorDeg.toFixed(1)}°
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Wave Phase Sync
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-emerald-600">
            {circleMetrics.phaseSyncPct}%
          </div>
        </div>
      </div>
    </div>
  );
};
