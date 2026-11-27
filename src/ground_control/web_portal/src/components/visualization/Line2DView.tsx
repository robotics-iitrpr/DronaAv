import React, { useEffect, useRef } from 'react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { computeVisibleFootprintAtHeight } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';

export const Line2DView: React.FC = () => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const linePlane = useSwarmStore((s) => s.linePlane);
  const params = useSwarmStore((s) => s.formationParams);
  const overlays = useSwarmStore((s) => s.overlays);
  const lineMetrics = useSwarmStore((s) => s.kpis.lineMetrics);
  const getWavePhaseRad = useSwarmStore((s) => s.getWavePhaseRad);

  useEffect(() => {
    let rafId = 0;

    const render = () => {
      const canvas = canvasRef.current;
      if (!canvas) {
        rafId = window.requestAnimationFrame(render);
        return;
      }
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      const width = Math.max(320, Math.floor(rect.width));
      const height = Math.max(240, Math.floor(rect.height));
      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);

      // Studio light background
      ctx.fillStyle = '#F6FBFF';
      ctx.fillRect(0, 0, width, height);

      const padL = 52;
      const padR = 26;
      const padT = 24;
      const padB = 38;
      const plotW = width - padL - padR;
      const plotH = height - padT - padB;

      const maxH = Math.max(2.2, params.geofenceHalfX * 1.15, params.geofenceHalfY * 1.15);
      const maxZ = Math.max(3.25, params.ceilingHeight + 0.15);

      const toPxX = (hCoord: number) =>
        padL + ((hCoord + maxH) / (2 * maxH)) * plotW;
      const toPxY = (zCoord: number) =>
        padT + plotH - (zCoord / maxZ) * plotH;

      // Gridlines
      ctx.strokeStyle = '#DCE9F6';
      ctx.lineWidth = 1;
      ctx.font = '11px ui-monospace, monospace';
      ctx.fillStyle = '#475569';

      for (let h = -Math.floor(maxH); h <= Math.floor(maxH); h += 0.5) {
        const px = toPxX(h);
        ctx.beginPath();
        ctx.moveTo(px, padT);
        ctx.lineTo(px, padT + plotH);
        ctx.strokeStyle = Math.abs(h) < 1e-6 ? '#94B8D7' : '#DCE9F6';
        ctx.stroke();
        if (Math.abs(h % 1) < 1e-6) {
          ctx.textAlign = 'center';
          ctx.fillText(`${h.toFixed(0)}m`, px, padT + plotH + 16);
        }
      }

      for (let z = 0; z <= maxZ; z += 0.5) {
        const py = toPxY(z);
        ctx.beginPath();
        ctx.moveTo(padL, py);
        ctx.lineTo(padL + plotW, py);
        ctx.strokeStyle = z === 0 ? '#64748B' : '#DCE9F6';
        ctx.stroke();
        ctx.textAlign = 'right';
        ctx.fillText(`${z.toFixed(1)}m`, padL - 8, py + 3);
      }

      // Camera FOV cone rays from (0, ceilingHeight)
      if (overlays.cameraFovCone) {
        const floorFp = computeVisibleFootprintAtHeight(
          params.ceilingHeight,
          0,
          params.cameraHfovDeg
        );
        const halfSpan = linePlane === 'XZ' ? floorFp.halfWidthX : floorFp.halfWidthY;
        const apexX = toPxX(0);
        const apexY = toPxY(params.ceilingHeight);
        const leftX = toPxX(-halfSpan);
        const rightX = toPxX(halfSpan);
        const floorY = toPxY(0);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(apexX, apexY);
        ctx.lineTo(leftX, floorY);
        ctx.lineTo(rightX, floorY);
        ctx.closePath();
        ctx.fillStyle = 'rgba(56, 189, 248, 0.08)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(2, 132, 199, 0.45)';
        ctx.setLineDash([5, 4]);
        ctx.stroke();
        ctx.restore();

        ctx.fillStyle = '#0369A1';
        ctx.textAlign = 'center';
        ctx.fillText(
          `10ft Overhead Cam (${params.ceilingHeight.toFixed(2)}m)`,
          apexX,
          Math.max(14, apexY - 6)
        );
      }

      // Geofence & ground-effect floor lines
      if (overlays.geofenceBox) {
        const halfGeo =
          linePlane === 'XZ' ? params.geofenceHalfX : params.geofenceHalfY;
        ctx.save();
        ctx.strokeStyle = '#64748B';
        ctx.setLineDash([6, 4]);
        ctx.strokeRect(
          toPxX(-halfGeo),
          toPxY(params.geofenceMaxZ),
          toPxX(halfGeo) - toPxX(-halfGeo),
          toPxY(0) - toPxY(params.geofenceMaxZ)
        );
        // Ground-effect floor 0.30m
        ctx.strokeStyle = '#D97706';
        ctx.beginPath();
        ctx.moveTo(toPxX(-halfGeo), toPxY(params.minFloorZ));
        ctx.lineTo(toPxX(halfGeo), toPxY(params.minFloorZ));
        ctx.stroke();
        ctx.restore();
      }

      // Expected Traveling Sine Wave Curve
      if (overlays.expectedPath) {
        const n = Math.max(2, params.numDrones);
        const halfLine = ((n - 1) * params.lineSpacing) * 0.5;
        const phase = getWavePhaseRad();
        ctx.save();
        ctx.strokeStyle = '#0284C7';
        ctx.lineWidth = 2;
        ctx.setLineDash([7, 5]);
        ctx.beginPath();
        const samples = 80;
        for (let i = 0; i <= samples; i += 1) {
          const frac = i / samples;
          const sCoord = -halfLine + frac * (2 * halfLine);
          const hCoord =
            (linePlane === 'YZ' && params.lineAxis === 'Y') ||
            (linePlane === 'XZ' && params.lineAxis === 'X')
              ? sCoord
              : 0;
          const z =
            params.zBase +
            params.amplitude * Math.sin(phase - (2 * Math.PI * frac * (n - 1)) / n);
          const px = toPxX(hCoord);
          const py = toPxY(z);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        }
        ctx.stroke();
        ctx.restore();
      }

      const nowMs = performance.now();
      const orderedDrones = telemetryBuffer.orderedIds
        .map((id) => telemetryBuffer.drones.get(id))
        .filter((d): d is NonNullable<typeof d> => Boolean(d));

      // Pairwise proximity beams
      for (let i = 0; i < orderedDrones.length; i += 1) {
        for (let j = i + 1; j < orderedDrones.length; j += 1) {
          const a = orderedDrones[i];
          const b = orderedDrones[j];
          const dist = Math.hypot(
            a.position.x - b.position.x,
            a.position.y - b.position.y,
            a.position.z - b.position.z
          );
          if (dist < params.dSafe) {
            const ax = toPxX(linePlane === 'XZ' ? a.position.x : a.position.y);
            const ay = toPxY(a.position.z);
            const bx = toPxX(linePlane === 'XZ' ? b.position.x : b.position.y);
            const by = toPxY(b.position.z);
            ctx.save();
            ctx.strokeStyle = '#E11D48';
            ctx.lineWidth = 3;
            ctx.beginPath();
            ctx.moveTo(ax, ay);
            ctx.lineTo(bx, by);
            ctx.stroke();
            ctx.fillStyle = '#E11D48';
            ctx.textAlign = 'center';
            ctx.fillText(
              `⚠ ${dist.toFixed(2)}m`,
              (ax + bx) * 0.5,
              (ay + by) * 0.5 - 8
            );
            ctx.restore();
          }
        }
      }

      // Draw each drone target, trail, tether, and solid marker
      for (const d of orderedDrones) {
        const actualH = linePlane === 'XZ' ? d.position.x : d.position.y;
        const targetH =
          linePlane === 'XZ' ? d.targetPosition.x : d.targetPosition.y;
        const ax = toPxX(actualH);
        const ay = toPxY(d.position.z);
        const tx = toPxX(targetH);
        const ty = toPxY(d.targetPosition.z);
        const isLost =
          d.lastOdomMs === 0 ||
          nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

        // Trail
        if (overlays.actualTrails && d.trailCount >= 2) {
          const trailPts = telemetryBuffer.readOrderedTrail(d.id);
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.38;
          ctx.lineWidth = 2;
          ctx.beginPath();
          trailPts.forEach((pt, idx) => {
            const px = toPxX(linePlane === 'XZ' ? pt.x : pt.y);
            const py = toPxY(pt.z);
            if (idx === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
          });
          ctx.stroke();
          ctx.restore();
        }

        // Drift tether
        if (overlays.driftTethers) {
          const err = Math.hypot(
            d.position.x - d.targetPosition.x,
            d.position.y - d.targetPosition.y,
            d.position.z - d.targetPosition.z
          );
          ctx.save();
          ctx.strokeStyle =
            err < SAFETY_THRESHOLDS.driftGoodMaxM
              ? '#059669'
              : err <= SAFETY_THRESHOLDS.driftWarnMaxM
                ? '#D97706'
                : '#E11D48';
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.moveTo(ax, ay);
          ctx.lineTo(tx, ty);
          ctx.stroke();
          ctx.restore();
        }

        // Target wireframe circle
        if (overlays.expectedPath) {
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.lineWidth = 1.6;
          ctx.setLineDash([3, 2]);
          ctx.beginPath();
          ctx.arc(tx, ty, 9, 0, Math.PI * 2);
          ctx.stroke();
          ctx.restore();
        }

        // Solid actual drone marker
        ctx.save();
        ctx.globalAlpha = isLost ? 0.3 : 1.0;
        ctx.fillStyle = d.color;
        ctx.beginPath();
        ctx.arc(ax, ay, 7.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#FFFFFF';
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.restore();

        // Label
        ctx.save();
        ctx.font = 'bold 11px ui-monospace, monospace';
        ctx.textAlign = 'center';
        ctx.fillStyle = isLost ? '#E11D48' : '#0F172A';
        ctx.fillText(
          isLost ? `${d.namespace} [LOST]` : `${d.namespace} (${d.position.z.toFixed(2)}m)`,
          ax,
          ay - 13
        );
        ctx.restore();
      }

      // Axis caption
      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(
        `Side-Elevation Projection (${linePlane[0]} Axis in meters vs Altitude Z)`,
        padL + plotW * 0.5,
        height - 8
      );

      ctx.restore();
      rafId = window.requestAnimationFrame(render);
    };

    rafId = window.requestAnimationFrame(render);
    return () => window.cancelAnimationFrame(rafId);
  }, [linePlane, overlays, params, getWavePhaseRad]);

  return (
    <div className="flex flex-col">
      <div className="h-[390px] w-full">
        <canvas ref={canvasRef} className="h-full w-full block" />
      </div>

      {/* Line Wave Accuracy Strip */}
      <div className="grid grid-cols-1 gap-2.5 border-t border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2.5 md:grid-cols-12 rounded-b-xl">
        <div className="md:col-span-3 rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Collinearity Error (Max Lateral)
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {(lineMetrics.collinearityErrorM * 100).toFixed(1)} cm
          </div>
        </div>

        <div className="md:col-span-3 rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Inter-Drone Spacing Error
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {(lineMetrics.spacingErrorM * 100).toFixed(1)} cm{' '}
            <span className="text-[11px] font-normal text-[#475569]">
              (target {lineMetrics.targetSpacingM.toFixed(2)}m)
            </span>
          </div>
        </div>

        <div className="md:col-span-6 rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="mb-1 text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Per-Drone Vertical Wave ΔZ Error
          </div>
          <div className="flex flex-wrap items-center gap-2">
            {lineMetrics.perDroneDeltaZ.map((item) => {
              const absCm = Math.abs(item.dzM * 100);
              const pct = Math.min(100, (absCm / 20) * 100);
              return (
                <div
                  key={item.droneId}
                  className="flex items-center gap-1.5 rounded bg-[#F1F6FC] px-2 py-0.5 text-[11px]"
                >
                  <span
                    className="h-2 w-2 rounded-full"
                    style={{ backgroundColor: item.color }}
                  />
                  <span className="font-semibold text-[#0F172A]">
                    {item.label}
                  </span>
                  <div className="h-1.5 w-10 overflow-hidden rounded-full bg-slate-200">
                    <div
                      className="h-full rounded-full"
                      style={{
                        width: `${pct}%`,
                        backgroundColor:
                          absCm > 12 ? '#E11D48' : absCm > 5 ? '#D97706' : '#059669',
                      }}
                    />
                  </div>
                  <span className="font-mono tabular-nums text-[10px] text-[#475569]">
                    {item.dzM >= 0 ? '+' : ''}
                    {(item.dzM * 100).toFixed(1)}cm
                  </span>
                </div>
              );
            })}
          </div>
        </div>
      </div>
    </div>
  );
};
