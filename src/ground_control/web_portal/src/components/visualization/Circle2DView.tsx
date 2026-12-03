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
  ctx.arc(x, y, 10.5, 0, Math.PI * 2);
  ctx.stroke();

  ctx.setLineDash([]);
  ctx.lineWidth = 2.0;
  ctx.beginPath();
  ctx.moveTo(x - 4.2, y);
  ctx.lineTo(x + 4.2, y);
  ctx.moveTo(x, y - 4.2);
  ctx.lineTo(x, y + 4.2);
  ctx.stroke();
  ctx.restore();
}

export const Circle2DView: React.FC = () => {
  const radarCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const waveCanvasRef = useRef<HTMLCanvasElement | null>(null);

  const params = useSwarmStore((s) => s.formationParams);
  const overlays = useSwarmStore((s) => s.overlays);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const modeAvailable = useSwarmStore((s) => s.kpis.modeAvailable);
  const modeUnavailableTitle = useSwarmStore(
    (s) => s.kpis.modeUnavailableTitle
  );
  const circleMetrics = useSwarmStore((s) => s.kpis.circleMetrics);

  useEffect(() => {
    let rafId = 0;
    let disposed = false;

    const renderBoth = () => {
      if (disposed) return;
      renderOrbitRadar();
      renderAltitudeWaveform();
      if (!disposed) {
        rafId = window.requestAnimationFrame(renderBoth);
      }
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

      if (overlays.cameraFovCone) {
        const meanZ =
          sourceMode === 'mock' || modeAvailable
            ? telemetryBuffer.computeMeanFormationZ(
                params.zBase,
                params.ceilingHeight
              )
            : params.zBase;
        const wideAxis = params.cameraWideAxis ?? 'Y';
        const dualCamOffsetX =
          wideAxis === 'Y' && params.numDrones !== 4
            ? (params.cameraOffsetX ?? 0.30)
            : 0;
        const meanFp = computeVisibleFootprintAtHeight(
          params.ceilingHeight,
          meanZ,
          params.cameraHfovDeg,
          params.cameraAspectRatio ?? 4 / 3,
          wideAxis,
          dualCamOffsetX
        );
        ctx.save();
        ctx.strokeStyle = '#0284C7';
        ctx.fillStyle = 'rgba(56, 189, 248, 0.06)';
        ctx.setLineDash([4, 3]);
        const rx = toX(-meanFp.halfWidthX);
        const ry = toY(meanFp.halfWidthY);
        const rw = meanFp.halfWidthX * 2 * pxPerM;
        const rh = meanFp.halfWidthY * 2 * pxPerM;
        ctx.fillRect(rx, ry, rw, rh);
        ctx.strokeRect(rx, ry, rw, rh);
        ctx.restore();
      }

      if (sourceMode === 'live' && !modeAvailable) {
        ctx.fillStyle = '#E11D48';
        ctx.font = 'bold 11px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(
          modeUnavailableTitle ?? 'Task 2: Circular Wave — Not Available (NA)',
          cx,
          cy
        );
        ctx.fillStyle = '#0F172A';
        ctx.font = 'bold 11px sans-serif';
        ctx.textAlign = 'left';
        ctx.fillText('Top-Down Orbit Radar (X–Y)', 12, 18);
        ctx.restore();
        return;
      }

      const nowMs = performance.now();
      const drones = telemetryBuffer.orderedIds
        .map((id) => telemetryBuffer.drones.get(id))
        .filter((d): d is NonNullable<typeof d> => Boolean(d));

      // Plot self-healing target orbit ring & equidistant angular spokes from /swarm/state.formation
      const shSnap = telemetryBuffer.swarmState;
      if (overlays.expectedPath) {
        const activeTargets = drones.filter(
          (d) =>
            d.selfHealingStatus !== 'EVICTED' &&
            d.selfHealingStatus !== 'LANDED' &&
            d.selfHealingStatus !== 'OBSTACLE_HOLD' &&
            d.hasTarget
        );
        const centerRx =
          shSnap?.formation?.center_xy?.[0] ??
          (activeTargets.length > 0
            ? activeTargets.reduce((s, d) => s + d.targetPosition.x, 0) /
              activeTargets.length
            : 0);
        const centerRy =
          shSnap?.formation?.center_xy?.[1] ??
          (activeTargets.length > 0
            ? activeTargets.reduce((s, d) => s + d.targetPosition.y, 0) /
              activeTargets.length
            : 0);
        const curRadius =
          shSnap?.formation?.current_radius ??
          (activeTargets.length > 0
            ? activeTargets.reduce(
                (s, d) =>
                  s +
                  Math.hypot(
                    d.targetPosition.x - centerRx,
                    d.targetPosition.y - centerRy
                  ),
                0
              ) / activeTargets.length
            : 0);
        const tgtRadius = shSnap?.formation?.target_radius ?? curRadius;

        if (
          shSnap &&
          tgtRadius > 0.05 &&
          Math.abs(curRadius - tgtRadius) > 0.012
        ) {
          ctx.save();
          ctx.strokeStyle = 'rgba(5, 150, 105, 0.55)';
          ctx.lineWidth = 1.5;
          ctx.setLineDash([4, 4]);
          ctx.beginPath();
          ctx.arc(
            toX(centerRx),
            toY(centerRy),
            tgtRadius * pxPerM,
            0,
            Math.PI * 2
          );
          ctx.stroke();
          ctx.restore();
        }

        if (curRadius > 0.05) {
          ctx.save();
          ctx.strokeStyle = '#0284C7';
          ctx.lineWidth = 1.9;
          ctx.setLineDash([6, 4]);
          ctx.beginPath();
          ctx.arc(
            toX(centerRx),
            toY(centerRy),
            curRadius * pxPerM,
            0,
            Math.PI * 2
          );
          ctx.stroke();

          // Equidistant radial spokes (90° -> 120° -> 180°)
          ctx.strokeStyle = 'rgba(2, 132, 199, 0.30)';
          ctx.lineWidth = 1.2;
          ctx.setLineDash([3, 3]);
          for (const d of activeTargets) {
            ctx.beginPath();
            ctx.moveTo(toX(centerRx), toY(centerRy));
            ctx.lineTo(toX(d.targetPosition.x), toY(d.targetPosition.y));
            ctx.stroke();
          }
          ctx.restore();

          if (shSnap?.formation) {
            ctx.fillStyle = '#0369A1';
            ctx.font = 'bold 10px ui-monospace, monospace';
            ctx.textAlign = 'right';
            ctx.fillText(
              `R=${curRadius.toFixed(2)}m (tgt ${tgtRadius.toFixed(2)}m) · Δθ=${shSnap.formation.angular_spacing_deg.toFixed(0)}°`,
              width - 12,
              18
            );
          }
        }
      }

      const confirmedGrounded =
        shSnap && Array.isArray(shSnap.confirmed_grounded_drones)
          ? new Set<string>(shSnap.confirmed_grounded_drones)
          : null;
      const odomDrones = drones.filter((d) => {
        if (!d.hasOdom) return false;
        if (confirmedGrounded !== null) {
          return !confirmedGrounded.has(d.namespace);
        }
        return (
          d.selfHealingStatus !== 'EVICTED' && d.selfHealingStatus !== 'LANDED'
        );
      });
      for (let i = 0; i < odomDrones.length; i += 1) {
        for (let j = i + 1; j < odomDrones.length; j += 1) {
          const a = odomDrones[i];
          const b = odomDrones[j];
          // Circular Wave enforces 2D planar XY separation (ignores ΔZ)
          const dist = Math.hypot(
            a.position.x - b.position.x,
            a.position.y - b.position.y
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
        const isEvicted = d.selfHealingStatus === 'EVICTED';
        const isLanded = d.selfHealingStatus === 'LANDED';
        const isObstacleHold = d.selfHealingStatus === 'OBSTACLE_HOLD';
        const isSuspect = d.selfHealingStatus === 'SUSPECT';
        const ax = toX(d.position.x);
        const ay = toY(d.position.y);
        const tx = toX(d.targetPosition.x);
        const ty = toY(d.targetPosition.y);
        const isLost =
          !isEvicted &&
          !isLanded &&
          !isObstacleHold &&
          d.hasOdom &&
          (d.lastOdomMs === 0 ||
            nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs);

        if (isEvicted || isLanded || isObstacleHold) {
          if (d.hasOdom) {
            ctx.save();
            if (isObstacleHold) {
              ctx.strokeStyle = '#E11D48';
              ctx.lineWidth = 2.4;
              ctx.setLineDash([4, 3]);
              ctx.beginPath();
              ctx.arc(ax, ay, 14, 0, Math.PI * 2);
              ctx.stroke();
              ctx.setLineDash([]);
              ctx.fillStyle = '#FFE4E6';
              ctx.beginPath();
              ctx.arc(ax, ay, 7.5, 0, Math.PI * 2);
              ctx.fill();
              ctx.stroke();
              ctx.font = 'bold 9.5px ui-monospace, monospace';
              ctx.fillStyle = '#BE123C';
              ctx.textAlign = 'center';
              ctx.fillText(`${d.namespace} [OBSTACLE HOLD]`, ax, ay - 17);
            } else {
              ctx.fillStyle = isLanded ? '#D1FAE5' : '#CBD5E1';
              ctx.strokeStyle = isLanded ? '#059669' : '#64748B';
              ctx.lineWidth = 1.6;
              ctx.beginPath();
              ctx.arc(ax, ay, 6.5, 0, Math.PI * 2);
              ctx.fill();
              ctx.stroke();
              if (isEvicted) {
                ctx.strokeStyle = '#475569';
                ctx.lineWidth = 2.0;
                ctx.beginPath();
                ctx.moveTo(ax - 5.5, ay - 5.5);
                ctx.lineTo(ax + 5.5, ay + 5.5);
                ctx.moveTo(ax + 5.5, ay - 5.5);
                ctx.lineTo(ax - 5.5, ay + 5.5);
                ctx.stroke();
              }
              ctx.font = 'bold 9.5px ui-monospace, monospace';
              ctx.fillStyle = isLanded ? '#047857' : '#64748B';
              ctx.textAlign = 'center';
              ctx.fillText(
                isLanded ? `${d.namespace} [LANDED]` : `${d.namespace} [EVICTED]`,
                ax,
                ay - 11
              );
            }
            ctx.restore();
          }
          continue;
        }

        // Received ROS target trail
        if (overlays.expectedPath && d.hasTarget && d.targetTrailCount >= 2) {
          const tPts = telemetryBuffer.readOrderedTargetTrail(d.id);
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.28;
          ctx.lineWidth = 1.4;
          ctx.setLineDash([4, 3]);
          ctx.beginPath();
          tPts.forEach((p, idx) => {
            if (idx === 0) ctx.moveTo(toX(p.x), toY(p.y));
            else ctx.lineTo(toX(p.x), toY(p.y));
          });
          ctx.stroke();
          ctx.restore();
        }

        // Actual Orbit Trail
        if (overlays.actualTrails && d.hasOdom && d.trailCount >= 2) {
          const pts = telemetryBuffer.readOrderedTrail(d.id);
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.38;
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
          ctx.lineWidth = 2.0;
          ctx.beginPath();
          ctx.moveTo(ax, ay);
          ctx.lineTo(tx, ty);
          ctx.stroke();
          ctx.restore();
        }

        // Dashed circle + '+' crosshair target reticle
        if (overlays.expectedPath && d.hasTarget) {
          drawCrosshairTargetReticle(ctx, tx, ty, d.color);
        }

        // Actual Drone Marker + Yaw Heading Arrow
        if (d.hasOdom) {
          ctx.save();
          if (isSuspect) {
            ctx.strokeStyle = '#F59E0B';
            ctx.lineWidth = 2.2;
            ctx.beginPath();
            ctx.arc(ax, ay, 11, 0, Math.PI * 2);
            ctx.stroke();
          }
          ctx.globalAlpha = isLost ? 0.3 : 1.0;
          const yawRad = ((d.yawDeg ?? 0) * Math.PI) / 180;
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
      }

      if (drones.every((d) => !d.hasOdom && !d.hasTarget)) {
        ctx.fillStyle = '#475569';
        ctx.font = '600 11px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('Awaiting ROS poses (NA)', cx, cy);
      }

      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText('Top-Down Orbit Radar (X–Y)', 12, 18);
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

      if (sourceMode === 'live' && !modeAvailable) {
        ctx.fillStyle = '#E11D48';
        ctx.font = 'bold 11px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(
          modeUnavailableTitle ?? 'Task 2: Circular Wave — Not Available (NA)',
          padL + plotW * 0.5,
          padT + plotH * 0.5
        );
        ctx.fillStyle = '#0F172A';
        ctx.font = 'bold 11px sans-serif';
        ctx.textAlign = 'left';
        ctx.fillText('Scrolling Altitude Z(t) (ROS Actual & Target)', 12, 18);
        ctx.restore();
        return;
      }

      const drones = telemetryBuffer.orderedIds
        .map((id) => telemetryBuffer.drones.get(id))
        .filter((d): d is NonNullable<typeof d> => Boolean(d));

      // Highlight flat z_base reference line for LEVEL_Z / RECONFIG_XY clarity
      const zBaseRef =
        telemetryBuffer.swarmState?.formation?.z_base ?? params.zBase;
      const pyBase = toY(zBaseRef);
      ctx.save();
      ctx.strokeStyle = '#94B8D7';
      ctx.lineWidth = 1.3;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, pyBase);
      ctx.lineTo(padL + plotW, pyBase);
      ctx.stroke();
      ctx.restore();

      const shFsmTag = telemetryBuffer.swarmState?.fsm_state;
      if (shFsmTag) {
        ctx.fillStyle = '#0369A1';
        ctx.font = 'bold 10px ui-monospace, monospace';
        ctx.textAlign = 'right';
        ctx.fillText(shFsmTag, width - 12, 18);
      }

      let latestT = 16;
      for (const d of drones) {
        if (d.zHistory.length > 0) {
          latestT = Math.max(latestT, d.zHistory[d.zHistory.length - 1].tSec);
        }
      }
      const windowSec = 16;
      const tStart = Math.max(0, latestT - windowSec);
      const toX = (t: number) => padL + ((t - tStart) / windowSec) * plotW;

      let plottedAny = false;
      for (const d of drones) {
        if (d.zHistory.length < 2) continue;
        const isEvicted = d.selfHealingStatus === 'EVICTED';

        // Dashed ROS-received target Z*(t)
        if (overlays.expectedPath && !isEvicted) {
          ctx.save();
          ctx.strokeStyle = d.color;
          ctx.globalAlpha = 0.5;
          ctx.lineWidth = 1.4;
          ctx.setLineDash([4, 3]);
          ctx.beginPath();
          let started = false;
          for (const pt of d.zHistory) {
            if (pt.tSec < tStart || pt.zTarget === null) continue;
            plottedAny = true;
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

        // Solid ROS-received actual Z(t)
        ctx.save();
        ctx.strokeStyle = isEvicted ? '#94A3B8' : d.color;
        ctx.globalAlpha = isEvicted ? 0.35 : 1.0;
        ctx.lineWidth = isEvicted ? 1.4 : 2.1;
        ctx.beginPath();
        let started = false;
        for (const pt of d.zHistory) {
          if (pt.tSec < tStart || pt.zActual === null) continue;
          plottedAny = true;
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

      if (!plottedAny) {
        ctx.fillStyle = '#475569';
        ctx.font = '600 11px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(
          'Awaiting ROS Z(t) telemetry (NA)',
          padL + plotW * 0.5,
          padT + plotH * 0.5
        );
      }

      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 11px sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText('Scrolling Altitude Z(t) (ROS Actual & Target)', 12, 18);
      ctx.fillStyle = '#475569';
      ctx.font = '10px ui-monospace, monospace';
      ctx.textAlign = 'center';
      ctx.fillText(
        'Rolling 16s Window (dashed = ROS target, solid = ROS actual)',
        padL + plotW * 0.5,
        height - 8
      );

      ctx.restore();
    };

    rafId = window.requestAnimationFrame(renderBoth);
    return () => {
      disposed = true;
      window.cancelAnimationFrame(rafId);
    };
  }, [modeAvailable, modeUnavailableTitle, overlays, params, sourceMode]);

  return (
    <div className="flex flex-col">
      <div className="grid min-h-[520px] grid-cols-1 divide-y divide-[#D6E6F7] md:h-[360px] md:min-h-0 md:grid-cols-2 md:divide-x md:divide-y-0">
        <div className="relative h-[260px] min-h-0 min-w-0 overflow-hidden md:h-full">
          <canvas ref={radarCanvasRef} className="block h-full w-full" />
        </div>
        <div className="relative h-[260px] min-h-0 min-w-0 overflow-hidden md:h-full">
          <canvas ref={waveCanvasRef} className="block h-full w-full" />
        </div>
      </div>

      {/* Circular Wave Accuracy Strip (strictly NA when live data absent) */}
      <div className="grid grid-cols-2 gap-2.5 rounded-b-xl border-t border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2.5 sm:grid-cols-4">
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Mean Radial Error |ΔR|
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {circleMetrics.meanRadialErrorM !== null
              ? `${(circleMetrics.meanRadialErrorM * 100).toFixed(1)} cm`
              : 'NA'}
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Max Radial Error |ΔR|
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {circleMetrics.maxRadialErrorM !== null
              ? `${(circleMetrics.maxRadialErrorM * 100).toFixed(1)} cm`
              : 'NA'}
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Angular Spacing Error
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {circleMetrics.angularSpacingErrorDeg !== null
              ? `${circleMetrics.angularSpacingErrorDeg.toFixed(1)}°`
              : 'NA'}
          </div>
        </div>
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Wave Phase Sync
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-emerald-600">
            {circleMetrics.phaseSyncPct !== null
              ? `${circleMetrics.phaseSyncPct}%`
              : 'NA'}
          </div>
        </div>
      </div>
    </div>
  );
};
