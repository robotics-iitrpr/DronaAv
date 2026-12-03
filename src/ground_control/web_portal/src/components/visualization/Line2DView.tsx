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
  const estAmp =
    n === 2
      ? Math.abs(sortedTargets[0].z - meanZ)
      : (2 / n) * Math.hypot(sinProj, cosProj);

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
  const elevCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const waveCanvasRef = useRef<HTMLCanvasElement | null>(null);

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

    const renderBoth = () => {
      if (disposed) return;
      renderSideElevation();
      renderAltitudeWaveform();
      if (!disposed) {
        rafId = window.requestAnimationFrame(renderBoth);
      }
    };

    const renderSideElevation = () => {
      const canvas = elevCanvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      if (rect.width < 10 || rect.height < 10) return;
      const width = Math.max(280, Math.floor(rect.width));
      const height = Math.max(240, Math.floor(rect.height));
      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      ctx.save();
      ctx.scale(dpr, dpr);

      ctx.fillStyle = '#F6FBFF';
      ctx.fillRect(0, 0, width, height);

      const padL = 48;
      const padR = 20;
      const padT = 26;
      const padB = 36;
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
      ctx.font = '10px ui-monospace, monospace';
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
          ctx.fillText(`${h.toFixed(0)}m`, px, padT + plotH + 15);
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
        ctx.fillText(`${z.toFixed(1)}m`, padL - 6, py + 3);
      }

      // Camera FOV cone rays
      if (overlays.cameraFovCone) {
        const wideAxis = params.cameraWideAxis ?? 'Y';
        const dualCamOffsetX =
          wideAxis === 'Y' && params.numDrones !== 4
            ? (params.cameraOffsetX ?? 0.30)
            : 0;
        const floorFp = computeVisibleFootprintAtHeight(
          params.ceilingHeight,
          0,
          params.cameraHfovDeg,
          params.cameraAspectRatio ?? 4 / 3,
          wideAxis,
          dualCamOffsetX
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
        ctx.textAlign = 'left';
        ctx.font = 'bold 10px ui-monospace, monospace';
        ctx.fillText(
          `10ft Cam (${params.ceilingHeight.toFixed(2)}m)`,
          padL + 4,
          16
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
        const boxW = Math.min(420, plotW - 16);
        const boxH = 66;
        const bx = padL + (plotW - boxW) * 0.5;
        const by = padT + (plotH - boxH) * 0.5;
        ctx.save();
        ctx.fillStyle = 'rgba(255, 255, 255, 0.96)';
        ctx.strokeStyle = '#FECDD3';
        ctx.lineWidth = 1.5;
        ctx.fillRect(bx, by, boxW, boxH);
        ctx.strokeRect(bx, by, boxW, boxH);
        ctx.fillStyle = '#E11D48';
        ctx.font = 'bold 11.5px sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText(
          modeUnavailableTitle ?? 'Task 1: Line Wave — Not Available (NA)',
          padL + plotW * 0.5,
          by + 25
        );
        ctx.fillStyle = '#475569';
        ctx.font = '500 10.5px sans-serif';
        ctx.fillText(
          modeUnavailableDetail ??
            'Line Wave is not active on the connected ROS 2 stream.',
          padL + plotW * 0.5,
          by + 46
        );
        ctx.restore();
      } else {
        const nowMs = performance.now();
        const shSnap = telemetryBuffer.swarmState;
        const orderedDrones = telemetryBuffer.orderedIds
          .map((id) => telemetryBuffer.drones.get(id))
          .filter((d): d is NonNullable<typeof d> => Boolean(d));

        // Plot ROS-received collinear wave & dynamically contracted line span (3d -> 2d -> 1d)
        if (overlays.expectedPath) {
          const activeTargetDrones = orderedDrones.filter(
            (d) => d.selfHealingStatus !== 'EVICTED' && d.hasTarget
          );
          const sortedTargetCoords = activeTargetDrones
            .map((d) => ({
              h: linePlane === 'XZ' ? d.targetPosition.x : d.targetPosition.y,
              z: d.targetPosition.z,
            }))
            .sort((a, b) => a.h - b.h);

          const form = shSnap?.formation;
          const centerH =
            linePlane === 'XZ'
              ? (form?.center_xy?.[0] ?? 0)
              : (form?.center_xy?.[1] ?? 0);
          const zBaseRef =
            form?.z_base ??
            (sortedTargetCoords.length > 0
              ? sortedTargetCoords.reduce((s, p) => s + p.z, 0) /
                sortedTargetCoords.length
              : params.zBase);

          const curSpanM =
            typeof form?.current_line_length_m === 'number'
              ? form.current_line_length_m
              : sortedTargetCoords.length >= 2
                ? sortedTargetCoords[sortedTargetCoords.length - 1].h -
                  sortedTargetCoords[0].h
                : 0;
          const tgtSpanM =
            typeof form?.target_line_length_m === 'number'
              ? form.target_line_length_m
              : curSpanM;
          const spacingM =
            typeof form?.line_spacing_m === 'number'
              ? form.line_spacing_m
              : params.lineSpacing;

          // Target contracted span preview during RECONFIG_XY
          if (
            shSnap &&
            tgtSpanM > 0.02 &&
            Math.abs(curSpanM - tgtSpanM) > 0.012
          ) {
            const tx0 = toPxX(centerH - tgtSpanM * 0.5);
            const tx1 = toPxX(centerH + tgtSpanM * 0.5);
            const tyBase = toPxY(zBaseRef);
            ctx.save();
            ctx.strokeStyle = 'rgba(5, 150, 105, 0.70)';
            ctx.lineWidth = 2.0;
            ctx.setLineDash([4, 3]);
            ctx.beginPath();
            ctx.moveTo(tx0, tyBase);
            ctx.lineTo(tx1, tyBase);
            ctx.stroke();
            ctx.setLineDash([]);
            ctx.beginPath();
            ctx.moveTo(tx0, tyBase - 6);
            ctx.lineTo(tx0, tyBase + 6);
            ctx.moveTo(tx1, tyBase - 6);
            ctx.lineTo(tx1, tyBase + 6);
            ctx.stroke();
            ctx.restore();
          }

          if (sortedTargetCoords.length >= 2 || curSpanM > 0.02) {
            const hMin =
              curSpanM > 0.02
                ? centerH - curSpanM * 0.5
                : sortedTargetCoords[0].h;
            const hMax =
              curSpanM > 0.02
                ? centerH + curSpanM * 0.5
                : sortedTargetCoords[sortedTargetCoords.length - 1].h;
            const pyBase = toPxY(zBaseRef);

            // Contracted baseline & slot tick marks
            ctx.save();
            ctx.strokeStyle = '#648DB4';
            ctx.lineWidth = 1.6;
            ctx.setLineDash([5, 4]);
            ctx.beginPath();
            ctx.moveTo(toPxX(hMin), pyBase);
            ctx.lineTo(toPxX(hMax), pyBase);
            ctx.stroke();

            ctx.setLineDash([]);
            ctx.strokeStyle = '#0284C7';
            ctx.lineWidth = 1.8;
            const nActiveSlots = activeTargetDrones.length;
            if (nActiveSlots >= 2 && spacingM > 0.05) {
              for (let k = 0; k < nActiveSlots; k += 1) {
                const slotH = centerH + (k - (nActiveSlots - 1) * 0.5) * spacingM;
                const sx = toPxX(slotH);
                ctx.beginPath();
                ctx.moveTo(sx, pyBase - 5);
                ctx.lineTo(sx, pyBase + 5);
                ctx.stroke();
              }
            }

            // Vertical wave displacement stems
            ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
            ctx.lineWidth = 1.1;
            ctx.setLineDash([3, 3]);
            for (const pt of sortedTargetCoords) {
              ctx.beginPath();
              ctx.moveTo(toPxX(pt.h), pyBase);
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

          if (form) {
            ctx.fillStyle = '#0369A1';
            ctx.font = 'bold 10px ui-monospace, monospace';
            ctx.textAlign = 'right';
            ctx.fillText(
              `L=${curSpanM.toFixed(2)}m (tgt ${tgtSpanM.toFixed(2)}m, d=${spacingM.toFixed(2)}m) · Δφ=${form.angular_spacing_deg.toFixed(0)}°`,
              width - 12,
              16
            );
          }
        }

        // Pairwise 3D Euclidean proximity breach beams across non-confirmed-grounded drones (Line Wave keeps 3D)
        const shSnapLine = telemetryBuffer.swarmState;
        const confirmedGroundedLine =
          shSnapLine && Array.isArray(shSnapLine.confirmed_grounded_drones)
            ? new Set<string>(shSnapLine.confirmed_grounded_drones)
            : null;
        const odomDrones = orderedDrones.filter((d) => {
          if (!d.hasOdom) return false;
          if (confirmedGroundedLine !== null) {
            return !confirmedGroundedLine.has(d.namespace);
          }
          return (
            d.selfHealingStatus !== 'EVICTED' &&
            d.selfHealingStatus !== 'LANDED'
          );
        });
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
          const isEvicted = d.selfHealingStatus === 'EVICTED';
          const isLanded = d.selfHealingStatus === 'LANDED';
          const isObstacleHold = d.selfHealingStatus === 'OBSTACLE_HOLD';
          const isSuspect = d.selfHealingStatus === 'SUSPECT';
          const actualH = linePlane === 'XZ' ? d.position.x : d.position.y;
          const targetH =
            linePlane === 'XZ' ? d.targetPosition.x : d.targetPosition.y;
          const ax = toPxX(actualH);
          const ay = toPxY(d.position.z);
          const tx = toPxX(targetH);
          const ty = toPxY(d.targetPosition.z);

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
            if (isSuspect) {
              ctx.strokeStyle = '#F59E0B';
              ctx.lineWidth = 2.2;
              ctx.beginPath();
              ctx.arc(ax, ay, 11.5, 0, Math.PI * 2);
              ctx.stroke();
            }
            ctx.globalAlpha = isLost ? 0.3 : 1.0;
            ctx.fillStyle = d.color;
            ctx.beginPath();
            ctx.arc(ax, ay, 7.2, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = '#FFFFFF';
            ctx.lineWidth = 2;
            ctx.stroke();
            ctx.restore();

            ctx.save();
            ctx.font = 'bold 10.5px ui-monospace, monospace';
            ctx.textAlign = 'center';
            ctx.fillStyle = isLost ? '#E11D48' : '#0F172A';
            ctx.fillText(
              isLost
                ? `${d.namespace} [LOST]`
                : `${d.namespace} (${d.position.z.toFixed(2)}m)`,
              ax,
              ay - 12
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
        height - 7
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
      if (rect.width < 10 || rect.height < 10) return;
      const width = Math.max(240, Math.floor(rect.width));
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
      const padR = 14;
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
          modeUnavailableTitle ?? 'Task 1: Line Wave — Not Available (NA)',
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
      <div className="grid min-h-[520px] grid-cols-1 divide-y divide-[#D6E6F7] md:h-[360px] md:min-h-0 md:grid-cols-12 md:divide-x md:divide-y-0">
        <div className="relative h-[260px] min-h-0 min-w-0 overflow-hidden md:col-span-7 md:h-full">
          <canvas ref={elevCanvasRef} className="block h-full w-full" />
        </div>
        <div className="relative h-[260px] min-h-0 min-w-0 overflow-hidden md:col-span-5 md:h-full">
          <canvas ref={waveCanvasRef} className="block h-full w-full" />
        </div>
      </div>

      {/* Line Wave Accuracy & Contraction Strip */}
      <div className="grid grid-cols-1 gap-2.5 rounded-b-xl border-t border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2.5 md:grid-cols-12">
        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-3">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Active Line Span L = (N − 1)d
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {lineMetrics.currentLineLengthM !== null ? (
              <>
                {lineMetrics.currentLineLengthM.toFixed(2)} m{' '}
                {lineMetrics.targetLineLengthM !== null &&
                  Math.abs(
                    lineMetrics.currentLineLengthM -
                      lineMetrics.targetLineLengthM
                  ) > 0.01 && (
                    <span className="text-[11px] font-semibold text-emerald-700">
                      (→ {lineMetrics.targetLineLengthM.toFixed(2)}m)
                    </span>
                  )}
              </>
            ) : (
              'NA'
            )}
          </div>
        </div>

        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-2">
          <div className="text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Collinearity Error
          </div>
          <div className="font-mono tabular-nums text-sm font-bold text-[#0F172A]">
            {lineMetrics.collinearityErrorM !== null
              ? `${(lineMetrics.collinearityErrorM * 100).toFixed(1)} cm`
              : 'NA'}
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
                  (d={lineMetrics.targetSpacingM.toFixed(2)}m)
                </span>
              </>
            ) : (
              'NA'
            )}
          </div>
        </div>

        <div className="rounded-lg border border-[#D6E6F7] bg-white px-3 py-1.5 md:col-span-4">
          <div className="mb-1 text-[10px] font-semibold uppercase tracking-wider text-[#475569]">
            Per-Drone Vertical Wave ΔZ Error
          </div>
          <div className="flex flex-wrap items-center gap-1.5">
            {lineMetrics.perDroneDeltaZ.map((item) => {
              const hasVal = item.dzM !== null;
              const absCm = hasVal ? Math.abs(item.dzM! * 100) : 0;
              const pct = Math.min(100, (absCm / 20) * 100);
              return (
                <div
                  key={item.droneId}
                  className="flex items-center gap-1 rounded bg-[#F1F6FC] px-1.5 py-0.5 text-[10.5px]"
                >
                  <span
                    className="h-2 w-2 rounded-full"
                    style={{ backgroundColor: item.color }}
                  />
                  <span className="font-semibold text-[#0F172A]">
                    {item.label}
                  </span>
                  <div className="h-1.5 w-8 overflow-hidden rounded-full bg-slate-200">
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
                      : 'NA'}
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
