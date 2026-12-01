import React, { useEffect, useRef } from 'react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { computeVisibleFootprintAtHeight } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';

function drawCrosshairTargetReticle(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  color: string
): void {
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.7;
  ctx.setLineDash([3.5, 3]);
  ctx.beginPath();
  ctx.arc(x, y, 11, 0, Math.PI * 2);
  ctx.stroke();

  ctx.setLineDash([]);
  ctx.lineWidth = 2.0;
  ctx.beginPath();
  ctx.moveTo(x - 4.5, y);
  ctx.lineTo(x + 4.5, y);
  ctx.moveTo(x, y - 4.5);
  ctx.lineTo(x, y + 4.5);
  ctx.stroke();
  ctx.restore();
}

function sampleCollinear2DWave(
  sortedTargets: { h: number; z: number }[],
  toPxX: (h: number) => number,
  toPxY: (z: number) => number,
  samples = 64
): { x: number; y: number }[] {
  const n = sortedTargets.length;
  if (n < 2) return [];
  if (n === 2) {
    return sortedTargets.map((p) => ({ x: toPxX(p.h), y: toPxY(p.z) }));
  }

  const hFirst = sortedTargets[0].h;
  const hLast = sortedTargets[n - 1].h;
  const meanZ = sortedTargets.reduce((s, p) => s + p.z, 0) / n;

  let sinProj = 0;
  let cosProj = 0;
  for (let i = 0; i < n; i += 1) {
    const theta = (-2 * Math.PI * i) / n;
    const dz = sortedTargets[i].z - meanZ;
    sinProj += dz * Math.cos(theta);
    cosProj += dz * Math.sin(theta);
  }
  const estPhase = Math.atan2(sinProj, cosProj);
  const estAmp = (2 / n) * Math.hypot(sinProj, cosProj);

  const residuals = sortedTargets.map((p, i) => {
    const harmonicZ =
      meanZ + estAmp * Math.sin(estPhase - (2 * Math.PI * i) / n);
    return p.z - harmonicZ;
  });

  const pts: { x: number; y: number }[] = [];
  for (let s = 0; s <= samples; s += 1) {
    const u = s / samples;
    const cIdx = u * (n - 1);
    const segIdx = Math.min(n - 2, Math.floor(cIdx));
    const frac = cIdx - segIdx;
    const h = hFirst + (hLast - hFirst) * u;
    const harmonicZ =
      meanZ + estAmp * Math.sin(estPhase - (2 * Math.PI * cIdx) / n);
    const z =
      harmonicZ + residuals[segIdx] * (1 - frac) + residuals[segIdx + 1] * frac;
    pts.push({ x: toPxX(h), y: toPxY(z) });
  }
  return pts;
}

export const Line2DView: React.FC = () => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const linePlane = useSwarmStore((s) => s.linePlane);
  const params = useSwarmStore((s) => s.formationParams);
  const overlays = useSwarmStore((s) => s.overlays);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const modeAvailable = useSwarmStore((s) => s.kpis.modeAvailable);
  const modeUnavailableTitle = useSwarmStore(
    (s) => s.kpis.modeUnavailableTitle
  );
  const modeUnavailableDetail = useSwarmStore(
    (s) => s.kpis.modeUnavailableDetail
  );
  const lineMetrics = useSwarmStore((s) => s.kpis.lineMetrics);

  useEffect(() => {
    let rafId = 0;
    let disposed = false;

    const render = () => {
      if (disposed) return;
      const canvas = canvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) {
        rafId = window.requestAnimationFrame(render);
        return;
      }
      const width = Math.max(320, Math.floor(rect.width));
      const height = Math.max(240, Math.floor(rect.height));
      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);

      ctx.fillStyle = '#F6FBFF';
      ctx.fillRect(0, 0, width, height);

      const padL = 52;
      const padR = 26;
      const padT = 24;
      const padB = 38;
      const plotW = width - padL - padR;
      const plotH = height - padT - padB;

      const maxH = Math.max(
        2.2,
        params.geofenceHalfX * 1.15,
        params.geofenceHalfY * 1.15
      );
      const maxZ = Math.max(3.25, params.ceilingHeight + 0.15);

      const toPxX = (hCoord: number) =>
        padL + ((hCoord + maxH) / (2 * maxH)) * plotW;
      const toPxY = (zCoord: number) =>
        padT + plotH - (zCoord / maxZ) * plotH;

      // Studio Gridlines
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

      // Camera FOV cone rays
      if (overlays.cameraFovCone) {
        const floorFp = computeVisibleFootprintAtHeight(
          params.ceilingHeight,
          0,
          params.cameraHfovDeg
        );
        const halfSpan =
          linePlane === 'XZ' ? floorFp.halfWidthX : floorFp.halfWidthY;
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

      // Geofence & ground-effect floor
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
        ctx.strokeStyle = '#D97706';
        ctx.beginPath();
        ctx.moveTo(toPxX(-halfGeo), toPxY(params.minFloorZ));
        ctx.lineTo(toPxX(halfGeo), toPxY(params.minFloorZ));
        ctx.stroke();
        ctx.restore();
      }

      const showLiveOrMock = sourceMode === 'mock' || modeAvailable;

      if (!showLiveOrMock) {
        // Honest Not-Available State — zero mangled curves or mismatched markers
        const boxW = Math.min(460, plotW - 24);
        const boxH = 68;
        const bx = padL + (plotW - boxW) * 0.5;
        const by = padT + (plotH - boxH) * 0.5;
        ctx.save();
        ctx.fillStyle = 'rgba(255, 255, 255, 0.96)';
        ctx.strokeStyle = '#FECDD3';
        ctx.lineWidth = 1.5;
        ctx.fillRect(bx, by, boxW, boxH);
        ctx.strokeRect(bx, by, boxW, boxH);
        ctx.fillStyle = '#E11D48';
        ctx.font = 'bold 12px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(
          modeUnavailableTitle ?? 'Task 1: Line Wave — Not Available (N/A)',
          padL + plotW * 0.5,
          by + 26
        );
        ctx.fillStyle = '#475569';
        ctx.font = '500 11px sans-serif';
        ctx.fillText(
          modeUnavailableDetail ??
            'Line Wave is not active on the connected ROS 2 stream.',
          padL + plotW * 0.5,
          by + 48
        );
        ctx.restore();
      } else {
        const nowMs = performance.now();
        const orderedDrones = telemetryBuffer.orderedIds
          .map((id) => telemetryBuffer.drones.get(id))
          .filter((d): d is NonNullable<typeof d> => Boolean(d));

        // Plot ROS-received collinear wave & mean baseline
        if (overlays.expectedPath) {
          const sortedTargetCoords = orderedDrones
            .filter((d) => d.hasTarget)
            .map((d) => ({
              h: linePlane === 'XZ' ? d.targetPosition.x : d.targetPosition.y,
              z: d.targetPosition.z,
            }))
            .sort((a, b) => a.h - b.h);

          if (sortedTargetCoords.length >= 2) {
            const meanZ =
              sortedTargetCoords.reduce((s, p) => s + p.z, 0) /
              sortedTargetCoords.length;
            const hMin = sortedTargetCoords[0].h;
            const hMax = sortedTargetCoords[sortedTargetCoords.length - 1].h;

            // Mean formation horizontal reference line
            ctx.save();
            ctx.strokeStyle = '#94B8D7';
            ctx.lineWidth = 1.3;
            ctx.setLineDash([5, 4]);
            ctx.beginPath();
            ctx.moveTo(toPxX(hMin), toPxY(meanZ));
            ctx.lineTo(toPxX(hMax), toPxY(meanZ));
            ctx.stroke();

            // Vertical wave displacement stems
            ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
            ctx.lineWidth = 1.1;
            ctx.setLineDash([3, 3]);
            for (const pt of sortedTargetCoords) {
              ctx.beginPath();
              ctx.moveTo(toPxX(pt.h), toPxY(meanZ));
              ctx.lineTo(toPxX(pt.h), toPxY(pt.z));
              ctx.stroke();
            }
            ctx.restore();

            const denseWavePts = sampleCollinear2DWave(
              sortedTargetCoords,
              toPxX,
              toPxY,
              64
            );
            if (denseWavePts.length >= 2) {
              ctx.save();
              ctx.strokeStyle = '#0284C7';
              ctx.lineWidth = 2;
              ctx.setLineDash([7, 5]);
              ctx.beginPath();
              denseWavePts.forEach((pt, idx) => {
                if (idx === 0) ctx.moveTo(pt.x, pt.y);
                else ctx.lineTo(pt.x, pt.y);
              });
              ctx.stroke();
              ctx.restore();
            }
          }
        }

        const odomDrones = orderedDrones.filter((d) => d.hasOdom);
        for (let i = 0; i < odomDrones.length; i += 1) {
          for (let j = i + 1; j < odomDrones.length; j += 1) {
            const a = odomDrones[i];
            const b = odomDrones[j];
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

        for (const d of orderedDrones) {
          const actualH = linePlane === 'XZ' ? d.position.x : d.position.y;
          const targetH =
            linePlane === 'XZ' ? d.targetPosition.x : d.targetPosition.y;
          const ax = toPxX(actualH);
          const ay = toPxY(d.position.z);
          const tx = toPxX(targetH);
          const ty = toPxY(d.targetPosition.z);
          const isLost =
            d.hasOdom &&
            (d.lastOdomMs === 0 ||
              nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs);

          if (overlays.expectedPath && d.hasTarget && d.targetTrailCount >= 2) {
            const tPts = telemetryBuffer.readOrderedTargetTrail(d.id);
            ctx.save();
            ctx.strokeStyle = d.color;
            ctx.globalAlpha = 0.3;
            ctx.lineWidth = 1.5;
            ctx.setLineDash([4, 3]);
            ctx.beginPath();
            tPts.forEach((pt, idx) => {
              const px = toPxX(linePlane === 'XZ' ? pt.x : pt.y);
              const py = toPxY(pt.z);
              if (idx === 0) ctx.moveTo(px, py);
              else ctx.lineTo(px, py);
            });
            ctx.stroke();
            ctx.restore();
          }

          if (overlays.actualTrails && d.hasOdom && d.trailCount >= 2) {
            const trailPts = telemetryBuffer.readOrderedTrail(d.id);
            ctx.save();
            ctx.strokeStyle = d.color;
            ctx.globalAlpha = 0.4;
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

          if (overlays.driftTethers && d.hasOdom && d.hasTarget) {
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
            ctx.lineWidth = 2.2;
            ctx.beginPath();
            ctx.moveTo(ax, ay);
            ctx.lineTo(tx, ty);
            ctx.stroke();
            ctx.restore();
          }

          if (overlays.expectedPath && d.hasTarget) {
            drawCrosshairTargetReticle(ctx, tx, ty, d.color);
          }

          if (d.hasOdom) {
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

            ctx.save();
            ctx.font = 'bold 11px ui-monospace, monospace';
            ctx.textAlign = 'center';
            ctx.fillStyle = isLost ? '#E11D48' : '#0F172A';
            ctx.fillText(
              isLost
                ? `${d.namespace} [LOST]`
                : `${d.namespace} (${d.position.z.toFixed(2)}m)`,
              ax,
              ay - 13
            );
            ctx.restore();
          }
        }
      }

      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(
        `Side-Elevation Projection (${linePlane[0]} Axis in meters vs Altitude Z)`,
        padL + plotW * 0.5,
        height - 8
      );

      ctx.restore();
      if (!disposed) {
        rafId = window.requestAnimationFrame(render);
      }
    };

    rafId = window.requestAnimationFrame(render);
    return () => {
      disposed = true;
      window.cancelAnimationFrame(rafId);
    };
  }, [
    linePlane,
    modeAvailable,
    modeUnavailableDetail,
    modeUnavailableTitle,
    overlays,
    params,
    sourceMode,
  ]);

  return (
    <div className="flex flex-col">
      <div className="h-[360px] w-full">
        <canvas ref={canvasRef} className="block h-full w-full" />
      </div>

      {/* Line Wave Accuracy Strip (strictly N/A when live data absent or mode unavailable) */}
      <div className="grid grid-cols-1 gap-2.5 rounded-b-xl border-t border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2.5 md:grid-cols-12">
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-3">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Collinearity Error (Max Lateral)
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {lineMetrics.collinearityErrorM !== null
              ? `${(lineMetrics.collinearityErrorM * 100).toFixed(1)} cm`
              : 'N/A'}
          </div>
        </div>

        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-3">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Inter-Drone Spacing Error
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {lineMetrics.spacingErrorM !== null ? (
              <>
                {(lineMetrics.spacingErrorM * 100).toFixed(1)} cm{' '}
                <span className="text-[11px] font-normal text-[#475569]">
                  (target {lineMetrics.targetSpacingM.toFixed(2)}m)
                </span>
              </>
            ) : (
              'N/A'
            )}
          </div>
        </div>

        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-6">
          <div className="mb-1 text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Per-Drone Vertical Wave ΔZ Error
          </div>
          <div className="flex flex-wrap items-center gap-2">
            {lineMetrics.perDroneDeltaZ.map((item) => {
              const hasVal = item.dzM !== null;
              const absCm = hasVal ? Math.abs(item.dzM! * 100) : 0;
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
                    {hasVal && (
                      <div
                        className="h-full rounded-full transition-all"
                        style={{
                          width: `${pct}%`,
                          backgroundColor:
                            absCm < 5
                              ? '#059669'
                              : absCm <= 15
                                ? '#D97706'
                                : '#E11D48',
                        }}
                      />
                    )}
                  </div>
                  <span className="font-mono tabular-nums font-semibold text-[#0F172A]">
                    {hasVal
                      ? `${item.dzM! >= 0 ? '+' : ''}${(item.dzM! * 100).toFixed(1)}cm`
                      : 'N/A'}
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
