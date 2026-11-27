import { SAFETY_THRESHOLDS } from '../config/constants';
import type { MutableDroneTelemetry } from './telemetryBuffer';
import type {
  CircleAccuracyMetrics,
  DataSourceMode,
  DroneLiveSnapshot,
  FormationParams,
  LineAccuracyMetrics,
  PreFlightReport,
  ProximityPairAlert,
  SwarmKpiSummary,
  SwarmTaskMode,
  ValidationAssertion,
  ValidationSeverity,
  Vec3,
} from '../types/swarm';

export function computeRecommendedMinRadius(
  numDrones: number,
  dSafe: number
): number {
  const n = Math.max(1, numDrones);
  if (n === 1) return 0.5;
  const perimeterBound = (n * Math.max(0.45, dSafe * 1.12)) / (2 * Math.PI);
  const chordBound = (dSafe * 1.15) / (2 * Math.sin(Math.PI / n));
  return Math.round(Math.max(0.8, perimeterBound, chordBound) * 100) / 100;
}

export function computeVisibleCrestWidth(
  ceilingHeight: number,
  zBase: number,
  amplitude: number,
  hfovDeg: number
): number {
  const hClearance = Math.max(0.05, ceilingHeight - (zBase + amplitude));
  const halfFovRad = (hfovDeg * 0.5 * Math.PI) / 180;
  return 2 * hClearance * Math.tan(halfFovRad);
}

export function computeVisibleFootprintAtHeight(
  ceilingHeight: number,
  zHeight: number,
  hfovDeg: number
): { halfWidthX: number; halfWidthY: number } {
  const clearance = Math.max(0.05, ceilingHeight - zHeight);
  const halfRad = (hfovDeg * 0.5 * Math.PI) / 180;
  const halfHorizontal = clearance * Math.tan(halfRad);
  // Standard 16:9 / 4:3 wide-angle overhead USB lens footprint
  return {
    halfWidthX: halfHorizontal,
    halfWidthY: halfHorizontal * 0.82,
  };
}

export function buildExpectedFormationCurve(
  mode: SwarmTaskMode,
  params: FormationParams,
  wavePhaseRad = 0
): Vec3[] {
  const pts: Vec3[] = [];
  const n = Math.max(2, params.numDrones);

  if (mode === 'line_wave') {
    const span = (n - 1) * params.lineSpacing;
    const halfSpan = Math.max(0.6, span * 0.5);
    const samples = 64;
    for (let i = 0; i <= samples; i += 1) {
      const frac = i / samples;
      const coord = -halfSpan + frac * (2 * halfSpan);
      const slotFloat = frac * (n - 1);
      const z =
        params.zBase +
        params.amplitude *
          Math.sin(wavePhaseRad - (2 * Math.PI * slotFloat) / n);
      if (params.lineAxis === 'Y') {
        pts.push({ x: 0, y: coord, z });
      } else {
        pts.push({ x: coord, y: 0, z });
      }
    }
    return pts;
  }

  // Circular wave orbit curve at nominal radius R
  const samples = 96;
  for (let i = 0; i <= samples; i += 1) {
    const theta = (i / samples) * 2 * Math.PI;
    const x = params.circleRadius * Math.cos(theta);
    const y = params.circleRadius * Math.sin(theta);
    pts.push({ x, y, z: params.zBase });
  }
  return pts;
}

export function evaluateSwarmTelemetry(
  orderedIds: string[],
  droneMap: Map<string, MutableDroneTelemetry>,
  originTagLocked: boolean,
  mode: SwarmTaskMode,
  params: FormationParams,
  nowMs: number
): {
  drones: DroneLiveSnapshot[];
  kpis: SwarmKpiSummary;
} {
  const snapshots: DroneLiveSnapshot[] = [];
  let sumSqErrM2 = 0;
  let peakErrM = 0;
  let trackedCount = 0;
  let sumValidTicks = 0;
  let sumTotalTicks = 0;
  let geofenceBreached = false;
  let fovBreached = false;
  let breachReason: string | null = null;

  for (const id of orderedIds) {
    const raw = droneMap.get(id);
    if (!raw) continue;

    const ageMs = raw.lastOdomMs > 0 ? nowMs - raw.lastOdomMs : Infinity;
    const locLost = ageMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

    raw.totalHealthSamples += 1;
    if (!locLost) {
      raw.validHealthSamples += 1;
      trackedCount += 1;
    }
    sumValidTicks += raw.validHealthSamples;
    sumTotalTicks += raw.totalHealthSamples;

    const cutoff = nowMs - 1500;
    while (raw.rxTimestampsMs.length > 0 && raw.rxTimestampsMs[0] < cutoff) {
      raw.rxTimestampsMs.shift();
    }
    let locHz = 0;
    if (!locLost && raw.rxTimestampsMs.length >= 2) {
      const spanSec =
        (raw.rxTimestampsMs[raw.rxTimestampsMs.length - 1] -
          raw.rxTimestampsMs[0]) *
        0.001;
      locHz = spanSec > 0.04 ? (raw.rxTimestampsMs.length - 1) / spanSec : 0;
    }

    const dx = raw.position.x - raw.targetPosition.x;
    const dy = raw.position.y - raw.targetPosition.y;
    const dz = raw.position.z - raw.targetPosition.z;
    const drift3dM = Math.hypot(dx, dy, dz);

    sumSqErrM2 += drift3dM * drift3dM;
    if (drift3dM > peakErrM) {
      peakErrM = drift3dM;
    }

    // Geofence & FOV checks when airborne (z > 0.12m)
    if (!locLost && raw.position.z > 0.12) {
      if (
        Math.abs(raw.position.x) > params.geofenceHalfX ||
        Math.abs(raw.position.y) > params.geofenceHalfY ||
        raw.position.z > params.geofenceMaxZ
      ) {
        geofenceBreached = true;
        if (!breachReason) {
          breachReason = `${raw.label} outside geofence`;
        }
      }
      const fovFootprint = computeVisibleFootprintAtHeight(
        params.ceilingHeight,
        raw.position.z,
        params.cameraHfovDeg
      );
      if (
        Math.abs(raw.position.x) > fovFootprint.halfWidthX ||
        Math.abs(raw.position.y) > fovFootprint.halfWidthY ||
        raw.position.z >= params.ceilingHeight - 0.15
      ) {
        fovBreached = true;
        if (!breachReason) {
          breachReason = `${raw.label} near/outside camera FOV`;
        }
      }
    }

    const vSpan =
      SAFETY_THRESHOLDS.batteryFullV - SAFETY_THRESHOLDS.batteryMinV;
    const batteryPct = Math.max(
      0,
      Math.min(
        100,
        Math.round(((raw.batteryV - SAFETY_THRESHOLDS.batteryMinV) / vSpan) * 100)
      )
    );
    const armedElapsedSec =
      raw.armed && raw.armedSinceMs !== null
        ? Math.max(0, (nowMs - raw.armedSinceMs) * 0.001)
        : 0;
    const flightRemainingSec = Math.max(
      0,
      Math.round(
        Math.min(
          SAFETY_THRESHOLDS.flightWindowTotalSec - armedElapsedSec,
          (batteryPct / 100) * SAFETY_THRESHOLDS.flightWindowTotalSec
        )
      )
    );

    snapshots.push({
      id: raw.id,
      namespace: raw.namespace,
      label: raw.label,
      arucoId: raw.arucoId,
      color: raw.color,
      armed: raw.armed,
      position: { ...raw.position },
      velocity: { ...raw.velocity },
      yawDeg: raw.yawDeg,
      targetPosition: { ...raw.targetPosition },
      targetYawDeg: raw.targetYawDeg,
      driftDelta: { x: dx, y: dy, z: dz },
      drift3dM,
      cmdVel: { ...raw.cmdVel },
      cmdYawRate: raw.cmdYawRate,
      rcPwm: raw.rcPwm ? { ...raw.rcPwm } : null,
      hasCmdFeedback: raw.hasCmdFeedback,
      batteryV: raw.batteryV,
      batteryPct,
      flightRemainingSec,
      locHz: Math.round(locHz * 10) / 10,
      lastOdomMs: raw.lastOdomMs,
      locLost,
    });
  }

  // Pairwise 3D separation across fleet
  let minSeparationM = snapshots.length >= 2 ? Infinity : 0;
  let closestPairLabel = snapshots.length >= 2 ? '—' : 'Single Drone';
  const proximityPairs: ProximityPairAlert[] = [];

  for (let i = 0; i < snapshots.length; i += 1) {
    for (let j = i + 1; j < snapshots.length; j += 1) {
      const a = snapshots[i];
      const b = snapshots[j];
      const dist = Math.hypot(
        a.position.x - b.position.x,
        a.position.y - b.position.y,
        a.position.z - b.position.z
      );
      if (dist < minSeparationM) {
        minSeparationM = dist;
        closestPairLabel = `${a.namespace} ↔ ${b.namespace}`;
      }
      if (dist < Math.max(params.dSafe * 1.25, SAFETY_THRESHOLDS.warnSeparationMarginM)) {
        proximityPairs.push({
          droneA: a.id,
          droneB: b.id,
          labelA: a.namespace,
          labelB: b.namespace,
          posA: a.position,
          posB: b.position,
          distanceM: dist,
          breached: dist < params.dSafe,
        });
      }
    }
  }
  if (!Number.isFinite(minSeparationM)) {
    minSeparationM = 0;
  }

  const lineMetrics = computeLineAccuracy(snapshots, params);
  const circleMetrics = computeCircleAccuracy(snapshots, params);

  const rmsDriftCm =
    snapshots.length > 0
      ? Math.sqrt(sumSqErrM2 / snapshots.length) * 100
      : 0;
  const peakDriftCm = peakErrM * 100;
  const localizationUptimePct =
    sumTotalTicks > 0 ? (sumValidTicks / sumTotalTicks) * 100 : 100;

  // Suppress unused mode warning while keeping mode-specific context clean
  void mode;

  return {
    drones: snapshots,
    kpis: {
      rmsDriftCm,
      peakDriftCm,
      minSeparationM,
      closestPairLabel,
      geofenceBreached,
      fovBreached,
      breachReason,
      trackedCount,
      totalDrones: snapshots.length,
      originTagLocked,
      localizationUptimePct,
      proximityPairs,
      lineMetrics,
      circleMetrics,
    },
  };
}

function computeLineAccuracy(
  drones: DroneLiveSnapshot[],
  params: FormationParams
): LineAccuracyMetrics {
  if (drones.length === 0) {
    return {
      collinearityErrorM: 0,
      spacingErrorM: 0,
      targetSpacingM: params.lineSpacing,
      perDroneDeltaZ: [],
    };
  }

  // Lateral deviation perpendicular to active line axis
  let maxLateralErr = 0;
  for (const d of drones) {
    const lateral =
      params.lineAxis === 'Y'
        ? Math.abs(d.position.x - d.targetPosition.x)
        : Math.abs(d.position.y - d.targetPosition.y);
    if (lateral > maxLateralErr) {
      maxLateralErr = lateral;
    }
  }

  // Sort along line axis to evaluate inter-drone spacing error
  const sorted = [...drones].sort((a, b) =>
    params.lineAxis === 'Y'
      ? a.position.y - b.position.y
      : a.position.x - b.position.x
  );
  let maxSpacingErr = 0;
  for (let i = 1; i < sorted.length; i += 1) {
    const actualGap =
      params.lineAxis === 'Y'
        ? sorted[i].position.y - sorted[i - 1].position.y
        : sorted[i].position.x - sorted[i - 1].position.x;
    const err = Math.abs(actualGap - params.lineSpacing);
    if (err > maxSpacingErr) {
      maxSpacingErr = err;
    }
  }

  const perDroneDeltaZ = drones.map((d) => ({
    droneId: d.id,
    label: d.namespace,
    color: d.color,
    dzM: d.driftDelta.z,
  }));

  return {
    collinearityErrorM: maxLateralErr,
    spacingErrorM: maxSpacingErr,
    targetSpacingM: params.lineSpacing,
    perDroneDeltaZ,
  };
}

function computeCircleAccuracy(
  drones: DroneLiveSnapshot[],
  params: FormationParams
): CircleAccuracyMetrics {
  const n = drones.length;
  if (n === 0) {
    return {
      meanRadialErrorM: 0,
      maxRadialErrorM: 0,
      angularSpacingErrorDeg: 0,
      phaseSyncPct: 100,
    };
  }

  let sumRadialErr = 0;
  let maxRadialErr = 0;
  let sumZErr = 0;
  const anglesRad: number[] = [];

  for (const d of drones) {
    const rActual = Math.hypot(d.position.x, d.position.y);
    const rErr = Math.abs(rActual - params.circleRadius);
    sumRadialErr += rErr;
    if (rErr > maxRadialErr) {
      maxRadialErr = rErr;
    }
    sumZErr += Math.abs(d.driftDelta.z);
    let ang = Math.atan2(d.position.y, d.position.x);
    if (ang < 0) ang += 2 * Math.PI;
    anglesRad.push(ang);
  }

  anglesRad.sort((a, b) => a - b);
  const idealStepDeg = 360 / n;
  let maxAngErrDeg = 0;
  if (n >= 2) {
    for (let i = 0; i < n; i += 1) {
      const next = i + 1 < n ? anglesRad[i + 1] : anglesRad[0] + 2 * Math.PI;
      const gapDeg = ((next - anglesRad[i]) * 180) / Math.PI;
      const errDeg = Math.abs(gapDeg - idealStepDeg);
      if (errDeg > maxAngErrDeg) {
        maxAngErrDeg = errDeg;
      }
    }
  }

  const meanZErr = sumZErr / n;
  const denom = Math.max(0.06, params.amplitude);
  const phaseSyncPct = Math.max(
    0,
    Math.min(100, Math.round((1 - meanZErr / denom) * 100))
  );

  return {
    meanRadialErrorM: sumRadialErr / n,
    maxRadialErrorM: maxRadialErr,
    angularSpacingErrorDeg: maxAngErrDeg,
    phaseSyncPct,
  };
}

export interface ReadinessCheckContext {
  sourceMode: DataSourceMode;
  wsConnected: boolean;
  videoHealthy: boolean;
  drones: DroneLiveSnapshot[];
  estopPublishable: boolean;
}

export function runPreFlightValidation(
  mode: SwarmTaskMode,
  params: FormationParams,
  readiness: ReadinessCheckContext
): PreFlightReport {
  const n = Math.max(1, Math.min(10, Math.round(params.numDrones)));
  const recommendedMinRadiusM = computeRecommendedMinRadius(n, params.dSafe);
  const crestVisibleWidthM = computeVisibleCrestWidth(
    params.ceilingHeight,
    params.zBase,
    params.amplitude,
    params.cameraHfovDeg
  );

  const assertions: ValidationAssertion[] = [];

  // 1. Pairwise 3D separation across a full cycle (120 discrete phase samples)
  let minCycleDist = n >= 2 ? Infinity : params.dSafe * 2;
  const omegaWave = params.tWave > 0.1 ? (2 * Math.PI) / params.tWave : 0;
  const omegaRot = params.tRot > 0.1 ? (2 * Math.PI) / params.tRot : 0;
  const cyclePeriod = Math.max(params.tWave, mode === 'circle_wave' ? params.tRot : params.tWave, 1);

  if (n >= 2) {
    const steps = 120;
    for (let s = 0; s < steps; s += 1) {
      const t = (s / steps) * cyclePeriod;
      const pts: Vec3[] = [];
      for (let i = 0; i < n; i += 1) {
        if (mode === 'line_wave') {
          const offset = (i - (n - 1) * 0.5) * params.lineSpacing;
          const z =
            params.zBase +
            params.amplitude * Math.sin(omegaWave * t - (2 * Math.PI * i) / n);
          pts.push(
            params.lineAxis === 'Y'
              ? { x: 0, y: offset, z }
              : { x: offset, y: 0, z }
          );
        } else {
          const theta = (2 * Math.PI * i) / n + omegaRot * t;
          const x = params.circleRadius * Math.cos(theta);
          const y = params.circleRadius * Math.sin(theta);
          const z =
            params.zBase +
            params.amplitude * Math.sin(omegaWave * t + (2 * Math.PI * i) / n);
          pts.push({ x, y, z });
        }
      }
      for (let i = 0; i < n; i += 1) {
        for (let j = i + 1; j < n; j += 1) {
          const d = Math.hypot(
            pts[i].x - pts[j].x,
            pts[i].y - pts[j].y,
            pts[i].z - pts[j].z
          );
          if (d < minCycleDist) minCycleDist = d;
        }
      }
    }
  }

  let sepStatus: ValidationSeverity = 'PASS';
  if (n >= 2 && minCycleDist < params.dSafe) {
    sepStatus = 'FAIL';
  } else if (n >= 2 && minCycleDist < params.dSafe * 1.15) {
    sepStatus = 'WARN';
  }
  assertions.push({
    key: 'pairwise_separation',
    title: '1. Pairwise 3D Separation',
    status: sepStatus,
    measuredValue: n >= 2 ? `${minCycleDist.toFixed(2)} m` : 'Single drone',
    limitText: `>= ${params.dSafe.toFixed(2)} m`,
    detail:
      sepStatus === 'FAIL'
        ? `Trajectory brings drones within ${minCycleDist.toFixed(2)} m (< ${params.dSafe.toFixed(2)} m safe clearance). Increase ${mode === 'line_wave' ? 'line spacing' : 'orbit radius'}.`
        : sepStatus === 'WARN'
          ? `Minimum clearance ${minCycleDist.toFixed(2)} m is within 15% margin of d_safe.`
          : `All ${n} drones maintain >= ${minCycleDist.toFixed(2)} m 3D clearance across full wave cycle.`,
  });

  // 2. 10 ft Overhead Camera FOV Coverage at Crest
  const crestZ = params.zBase + params.amplitude;
  const formationSpanM =
    mode === 'line_wave'
      ? Math.max(0, (n - 1) * params.lineSpacing)
      : 2 * params.circleRadius;
  const effectiveFovSpanM =
    mode === 'circle_wave' ? crestVisibleWidthM * 0.82 : crestVisibleWidthM;

  let fovStatus: ValidationSeverity = 'PASS';
  if (crestZ >= params.ceilingHeight - 0.20 || formationSpanM > effectiveFovSpanM) {
    fovStatus = 'FAIL';
  } else if (formationSpanM > effectiveFovSpanM * 0.88) {
    fovStatus = 'WARN';
  }
  assertions.push({
    key: 'camera_fov_crest',
    title: '2. Overhead Camera FOV at Crest',
    status: fovStatus,
    measuredValue: `Span ${formationSpanM.toFixed(2)} m`,
    limitText: `<= ${effectiveFovSpanM.toFixed(2)} m @ z=${crestZ.toFixed(2)} m`,
    detail:
      fovStatus === 'FAIL'
        ? `Outer drones clip lens frustum (${effectiveFovSpanM.toFixed(2)} m visible at crest z=${crestZ.toFixed(2)} m below ${params.ceilingHeight.toFixed(2)} m camera).`
        : fovStatus === 'WARN'
          ? `Formation span uses >88% of camera frustum at wave crest; edge distortion risk.`
          : `Full formation fits comfortably inside ${params.cameraHfovDeg.toFixed(0)} deg overhead camera frustum.`,
  });

  // 3. Geofence & Ground-Effect Floor Clearance
  const troughZ = params.zBase - params.amplitude;
  const reqHalfX =
    mode === 'line_wave'
      ? params.lineAxis === 'X'
        ? ((n - 1) * params.lineSpacing) / 2
        : 0.15
      : params.circleRadius;
  const reqHalfY =
    mode === 'line_wave'
      ? params.lineAxis === 'Y'
        ? ((n - 1) * params.lineSpacing) / 2
        : 0.15
      : params.circleRadius;

  let geoStatus: ValidationSeverity = 'PASS';
  if (
    troughZ < params.minFloorZ ||
    crestZ > params.geofenceMaxZ ||
    reqHalfX > params.geofenceHalfX ||
    reqHalfY > params.geofenceHalfY
  ) {
    geoStatus = 'FAIL';
  } else if (
    troughZ < params.minFloorZ + 0.08 ||
    crestZ > params.geofenceMaxZ - 0.15
  ) {
    geoStatus = 'WARN';
  }
  assertions.push({
    key: 'geofence_floor',
    title: '3. Geofence & Ground-Effect Floor',
    status: geoStatus,
    measuredValue: `z: [${troughZ.toFixed(2)}, ${crestZ.toFixed(2)}] m`,
    limitText: `z in [${params.minFloorZ.toFixed(2)}, ${params.geofenceMaxZ.toFixed(2)}] m`,
    detail:
      geoStatus === 'FAIL'
        ? `Wave trough/crest or lateral span exceeds arena geofence (±${params.geofenceHalfX.toFixed(1)}x${params.geofenceHalfY.toFixed(1)} m) or ground-effect floor.`
        : `Waypoints stay clear of ground effect (>= ${params.minFloorZ.toFixed(2)} m) and inside arena bounds.`,
  });

  // 4. Pluto 1.2 Dynamic Velocity & Acceleration Feasibility
  const peakVxy = mode === 'circle_wave' ? omegaRot * params.circleRadius : 0;
  const peakVz = omegaWave * params.amplitude;
  const peakAxy =
    mode === 'circle_wave' ? omegaRot * omegaRot * params.circleRadius : 0;
  const peakAz = omegaWave * omegaWave * params.amplitude;
  const peakAccel = Math.hypot(peakAxy, peakAz);

  let dynStatus: ValidationSeverity = 'PASS';
  if (
    peakVxy > SAFETY_THRESHOLDS.plutoMaxHorizVelMps ||
    peakVz > SAFETY_THRESHOLDS.plutoMaxVertVelMps ||
    peakAccel > SAFETY_THRESHOLDS.plutoMaxAccelMps2
  ) {
    dynStatus = 'FAIL';
  } else if (
    peakVxy > SAFETY_THRESHOLDS.plutoMaxHorizVelMps * 0.8 ||
    peakVz > SAFETY_THRESHOLDS.plutoMaxVertVelMps * 0.8 ||
    peakAccel > SAFETY_THRESHOLDS.plutoMaxAccelMps2 * 0.8
  ) {
    dynStatus = 'WARN';
  }
  assertions.push({
    key: 'dynamic_feasibility',
    title: '4. Nano-Drone Dynamic Feasibility',
    status: dynStatus,
    measuredValue: `v_xy ${peakVxy.toFixed(2)}, v_z ${peakVz.toFixed(2)} m/s`,
    limitText: `<= 1.50 / 1.00 m/s, ${peakAccel.toFixed(2)} <= 3.0 m/s²`,
    detail:
      dynStatus === 'FAIL'
        ? `Peak speed or acceleration (${peakAccel.toFixed(2)} m/s²) exceeds MagisV2 ANGLE-mode thrust authority.`
        : `Peak speeds and ${peakAccel.toFixed(2)} m/s² acceleration are well within Pluto 1.2 flight envelope.`,
  });

  // 5. Live System & Hardware Readiness Gate
  const activeSlice = readiness.drones.slice(0, n);
  const freshOdomCount = activeSlice.filter((d) => !d.locLost).length;
  const lowBatDrones = activeSlice.filter((d) => d.batteryPct < SAFETY_THRESHOLDS.batteryCritPct);

  let sysStatus: ValidationSeverity = 'PASS';
  let sysDetail = '';
  let sysMeasured = '';

  if (readiness.sourceMode === 'mock') {
    if (freshOdomCount < activeSlice.length || lowBatDrones.length > 0) {
      sysStatus = 'WARN';
      sysMeasured = `${freshOdomCount}/${activeSlice.length} Loc OK (Mock)`;
      sysDetail = `Mock Mode active with simulated fault state (${freshOdomCount}/${activeSlice.length} odometry fresh).`;
    } else {
      sysStatus = 'PASS';
      sysMeasured = `Mock Sim Ready (${n} drones)`;
      sysDetail = `30 Hz synthetic telemetry active; switch to LIVE ROS WS before physical flight.`;
    }
  } else if (!readiness.wsConnected) {
    sysStatus = 'FAIL';
    sysMeasured = 'WS Disconnected';
    sysDetail = 'ROS 2 WebSocket server (127.0.0.1:8765) is unreachable.';
  } else if (freshOdomCount < n || lowBatDrones.length > 0 || !readiness.estopPublishable) {
    sysStatus = 'FAIL';
    sysMeasured = `Odom ${freshOdomCount}/${n} | E-Stop ${readiness.estopPublishable ? 'OK' : 'LOCKED'}`;
    sysDetail = !readiness.estopPublishable
      ? 'Remote E-Stop topic is not in websocket_server publish_allowlist!'
      : `Only ${freshOdomCount}/${n} drones have fresh odometry (<250 ms) or battery critical.`;
  } else if (!readiness.videoHealthy) {
    sysStatus = 'WARN';
    sysMeasured = `Odom ${freshOdomCount}/${n} | Video Offline`;
    sysDetail = 'Telemetry & E-Stop ready, but local MJPEG video_server (8080) is not responding.';
  } else {
    sysStatus = 'PASS';
    sysMeasured = `${freshOdomCount}/${n} Ready + Video OK`;
    sysDetail = 'WebSocket, MJPEG server, E-Stop allowlist, odometry, and batteries verified.';
  }

  assertions.push({
    key: 'system_readiness',
    title: '5. Live System & Safety Readiness',
    status: sysStatus,
    measuredValue: sysMeasured,
    limitText: 'WS + Odom <250ms + E-Stop',
    detail: sysDetail,
  });

  let overall: ValidationSeverity = 'PASS';
  if (assertions.some((a) => a.status === 'FAIL')) {
    overall = 'FAIL';
  } else if (assertions.some((a) => a.status === 'WARN')) {
    overall = 'WARN';
  }

  return {
    overall,
    assertions,
    recommendedMinRadiusM,
    crestVisibleWidthM,
  };
}

export function buildRosLaunchCommandString(
  mode: SwarmTaskMode,
  params: FormationParams
): string {
  const waveFreq = params.tWave > 0 ? (1 / params.tWave).toFixed(3) : '0.167';
  if (mode === 'line_wave') {
    return [
      'ros2 run drone_sim virtual_structure_generator.py --ros-args',
      `-p task_mode:=line_wave`,
      `-p num_drones:=${params.numDrones}`,
      `-p spacing:=${params.lineSpacing.toFixed(2)}`,
      `-p z_hover:=${params.zBase.toFixed(2)}`,
      `-p wave_amplitude:=${params.amplitude.toFixed(2)}`,
      `-p wave_freq:=${waveFreq}`,
    ].join(' ');
  }
  return [
    'ros2 run drone_sim circular_structure_generator.py --ros-args',
    `-p num_drones:=${params.numDrones}`,
    `-p radius:=${params.circleRadius.toFixed(2)}`,
    `-p z_base:=${params.zBase.toFixed(2)}`,
    `-p amplitude:=${params.amplitude.toFixed(2)}`,
    `-p t_rot:=${params.tRot.toFixed(1)}`,
    `-p t_wave:=${params.tWave.toFixed(1)}`,
    `-p d_safe:=${params.dSafe.toFixed(2)}`,
  ].join(' ');
}
