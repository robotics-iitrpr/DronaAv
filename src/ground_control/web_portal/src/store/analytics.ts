import { SAFETY_THRESHOLDS } from '../config/constants';
import type { MutableDroneTelemetry } from './telemetryBuffer';
import type {
  CircleAccuracyMetrics,
  DataSourceMode,
  DroneLiveSnapshot,
  DroneSelfHealingStatus,
  FormationParams,
  LineAccuracyMetrics,
  PreFlightReport,
  ProximityPairAlert,
  SwarmKpiSummary,
  SwarmSelfHealingSnapshot,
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
  const chordBound = (dSafe * 1.15) / (2 * Math.sin(Math.PI / n));
  if (n === 2) return Math.round(Math.max(0.5, chordBound) * 100) / 100;
  if (n === 3) return Math.round(Math.max(0.65, chordBound) * 100) / 100;
  if (n === 4) return Math.round(Math.max(0.8, chordBound) * 100) / 100;
  const perimeterBound = (n * (dSafe + 0.05)) / (2 * Math.PI);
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
  hfovDeg: number,
  aspectRatio = 4 / 3,
  cameraWideAxis: 'X' | 'Y' = 'Y',
  dualCameraOffsetX = 0
): { halfWidthX: number; halfWidthY: number; vfovDeg: number } {
  const clearance = Math.max(0.05, ceilingHeight - zHeight);
  const halfRad = (hfovDeg * 0.5 * Math.PI) / 180;
  const tanH = Math.tan(halfRad);
  const effAspect = Math.max(0.5, aspectRatio);
  const tanV = tanH / effAspect;
  const dualX = Math.abs(dualCameraOffsetX);
  const halfHorizontal = clearance * tanH;
  const halfVertical = clearance * tanV;
  const vfovDeg = (2 * Math.atan(tanV) * 180) / Math.PI;
  return {
    halfWidthX:
      (cameraWideAxis === 'X' ? halfHorizontal : halfVertical) + dualX,
    halfWidthY: cameraWideAxis === 'X' ? halfVertical : halfHorizontal,
    vfovDeg,
  };
}

export function detectReportedModeFromFsm(
  rawFsmState: string | null,
  swarmState: SwarmSelfHealingSnapshot | null = null
): SwarmTaskMode | null {
  if (swarmState?.task_mode) {
    return swarmState.task_mode;
  }
  if (swarmState?.formation?.formation_type === 'LINE_WAVE') {
    return 'line_wave';
  }
  if (swarmState?.formation?.formation_type === 'CIRCULAR_WAVE') {
    return 'circle_wave';
  }
  if (!rawFsmState) return null;
  const upper = rawFsmState.trim().toUpperCase();
  if (!upper) return null;
  if (upper.includes('LINE')) return 'line_wave';
  if (upper.includes('CIRC') || upper.includes('ORBIT')) {
    return 'circle_wave';
  }
  return null;
}

/**
 * Rotation-invariant 2D PCA spread of horizontal (x, y) points:
 * - perpRmsM = minor singular value (RMS perpendicular distance to best-fit straight line)
 * - majorRmsM = major singular value (RMS spread along primary axis)
 */
export function computeHorizontalPcaSpread(points: Vec3[]): {
  perpRmsM: number;
  majorRmsM: number;
} {
  const k = points.length;
  if (k < 2) return { perpRmsM: 0, majorRmsM: 0 };
  const mx = points.reduce((s, p) => s + p.x, 0) / k;
  const my = points.reduce((s, p) => s + p.y, 0) / k;
  let cxx = 0;
  let cyy = 0;
  let cxy = 0;
  for (const p of points) {
    const dx = p.x - mx;
    const dy = p.y - my;
    cxx += dx * dx;
    cyy += dy * dy;
    cxy += dx * dy;
  }
  cxx /= k;
  cyy /= k;
  cxy /= k;
  const halfTrace = 0.5 * (cxx + cyy);
  const halfDiff = 0.5 * (cxx - cyy);
  const disc = Math.sqrt(Math.max(0, halfDiff * halfDiff + cxy * cxy));
  const lambdaMax = Math.max(0, halfTrace + disc);
  const lambdaMin = Math.max(0, halfTrace - disc);
  return {
    perpRmsM: Math.sqrt(lambdaMin),
    majorRmsM: Math.sqrt(lambdaMax),
  };
}

export interface LiveEvalContext {
  sourceMode: DataSourceMode;
  wsConnected: boolean;
  rawFsmState: string | null;
  swarmState?: SwarmSelfHealingSnapshot | null;
}

export function evaluateSwarmTelemetry(
  orderedIds: string[],
  droneMap: Map<string, MutableDroneTelemetry>,
  originTagLocked: boolean | null,
  mode: SwarmTaskMode,
  params: FormationParams,
  nowMs: number,
  liveContext: LiveEvalContext = {
    sourceMode: 'mock',
    wsConnected: true,
    rawFsmState: null,
    swarmState: null,
  }
): {
  drones: DroneLiveSnapshot[];
  kpis: SwarmKpiSummary;
} {
  const snapshots: DroneLiveSnapshot[] = [];
  let sumSqErrM2 = 0;
  let errDroneCount = 0;
  let peakErrM = 0;
  let trackedCount = 0;
  let receivedAnyOdomCount = 0;
  let evictedCount = 0;
  let sumValidTicks = 0;
  let sumTotalTicks = 0;
  let geofenceBreached = false;
  let fovBreached = false;
  let breachReason: string | null = null;

  const swarmSnap = liveContext.swarmState ?? null;
  const evictedReasons = new Map<string, string>();
  if (swarmSnap && Array.isArray(swarmSnap.evicted_drones)) {
    for (const item of swarmSnap.evicted_drones) {
      if (item && typeof item.drone_id === 'string') {
        evictedReasons.set(item.drone_id, item.reason ?? 'evicted');
      }
    }
  }
  const obstacleHoldSet = new Set<string>(
    swarmSnap && Array.isArray(swarmSnap.obstacle_hold_drones)
      ? swarmSnap.obstacle_hold_drones
      : []
  );
  const landedSet = new Set<string>(
    swarmSnap && Array.isArray(swarmSnap.landed_drones)
      ? swarmSnap.landed_drones
      : []
  );
  const confirmedGroundedSet =
    swarmSnap && Array.isArray(swarmSnap.confirmed_grounded_drones)
      ? new Set<string>(swarmSnap.confirmed_grounded_drones)
      : null;
  const landingNs = swarmSnap?.landing_drone ?? null;

  for (const id of orderedIds) {
    const raw = droneMap.get(id);
    if (!raw) continue;

    const droneReport = swarmSnap?.drones?.[raw.namespace];
    let selfHealingStatus: DroneSelfHealingStatus = raw.selfHealingStatus ?? 'ACTIVE';
    if (evictedReasons.has(raw.namespace) || droneReport?.status === 'EVICTED') {
      selfHealingStatus = 'EVICTED';
    } else if (
      obstacleHoldSet.has(raw.namespace) ||
      droneReport?.status === 'OBSTACLE_HOLD'
    ) {
      selfHealingStatus = 'OBSTACLE_HOLD';
    } else if (
      landedSet.has(raw.namespace) ||
      droneReport?.status === 'LANDED'
    ) {
      selfHealingStatus = 'LANDED';
    } else if (
      (landingNs !== null && raw.namespace === landingNs) ||
      droneReport?.status === 'LANDING'
    ) {
      selfHealingStatus = 'LANDING';
    } else if (
      droneReport?.status === 'SUSPECT' ||
      swarmSnap?.fault?.suspect_drone === raw.namespace
    ) {
      selfHealingStatus = 'SUSPECT';
    } else if (swarmSnap) {
      selfHealingStatus = 'ACTIVE';
    }

    const isEvicted = selfHealingStatus === 'EVICTED';
    const isLanded = selfHealingStatus === 'LANDED';
    const isObstacleHold = selfHealingStatus === 'OBSTACLE_HOLD';
    const isInactiveFormation = isEvicted || isLanded || isObstacleHold;
    if (isEvicted) {
      evictedCount += 1;
    }

    const hasOdom = raw.hasOdom;
    const hasTarget = !isInactiveFormation && raw.hasTarget;
    const odomAgeMs =
      hasOdom && raw.lastOdomMs > 0
        ? Math.max(0, Math.round(nowMs - raw.lastOdomMs))
        : null;
    const ageMs = odomAgeMs ?? Infinity;
    // Evicted, landed, and obstacle-hold drones are excluded from active LOC LOST alarms & uptime penalties
    const locLost =
      !isInactiveFormation &&
      hasOdom &&
      ageMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

    if (hasOdom && !isInactiveFormation) {
      receivedAnyOdomCount += 1;
      raw.totalHealthSamples += 1;
      if (!locLost) {
        raw.validHealthSamples += 1;
        trackedCount += 1;
      }
      sumValidTicks += raw.validHealthSamples;
      sumTotalTicks += raw.totalHealthSamples;
    }

    const cutoff = nowMs - 1500;
    while (raw.rxTimestampsMs.length > 0 && raw.rxTimestampsMs[0] < cutoff) {
      raw.rxTimestampsMs.shift();
    }
    let locHz: number | null = null;
    if (hasOdom) {
      if (!isEvicted && !isLanded && !locLost && raw.rxTimestampsMs.length >= 2) {
        const spanSec =
          (raw.rxTimestampsMs[raw.rxTimestampsMs.length - 1] -
            raw.rxTimestampsMs[0]) *
          0.001;
        locHz =
          spanSec > 0.04
            ? Math.round(((raw.rxTimestampsMs.length - 1) / spanSec) * 10) / 10
            : 0;
      } else {
        locHz = 0;
      }
    }

    let driftDelta: Vec3 | null = null;
    let drift3dM: number | null = null;
    if (!isInactiveFormation && hasOdom && hasTarget) {
      const dx = raw.position.x - raw.targetPosition.x;
      const dy = raw.position.y - raw.targetPosition.y;
      const dz = raw.position.z - raw.targetPosition.z;
      driftDelta = { x: dx, y: dy, z: dz };
      drift3dM = Math.hypot(dx, dy, dz);
      sumSqErrM2 += drift3dM * drift3dM;
      errDroneCount += 1;
      if (drift3dM > peakErrM) {
        peakErrM = drift3dM;
      }
    }

    if (!isInactiveFormation && hasOdom && !locLost && raw.position.z > 0.12) {
      if (
        Math.abs(raw.position.x) > params.geofenceHalfX ||
        Math.abs(raw.position.y) > params.geofenceHalfY ||
        raw.position.z > params.geofenceMaxZ
      ) {
        geofenceBreached = true;
        if (!breachReason) {
          breachReason = `${raw.namespace} outside geofence`;
        }
      }
      const wideAxis = params.cameraWideAxis ?? 'Y';
      const dualCamOffsetX =
        wideAxis === 'Y' && params.numDrones !== 4
          ? (params.cameraOffsetX ?? 0.30)
          : 0;
      const fovFootprint = computeVisibleFootprintAtHeight(
        params.ceilingHeight,
        raw.position.z,
        params.cameraHfovDeg,
        params.cameraAspectRatio ?? 4 / 3,
        wideAxis,
        dualCamOffsetX
      );
      const tagEdgeMarginM = 0.05;
      const safeHalfX = Math.max(0.1, fovFootprint.halfWidthX - tagEdgeMarginM);
      const safeHalfY = Math.max(0.1, fovFootprint.halfWidthY - tagEdgeMarginM);
      if (
        Math.abs(raw.position.x) > safeHalfX ||
        Math.abs(raw.position.y) > safeHalfY ||
        raw.position.z >= params.ceilingHeight - 0.15
      ) {
        fovBreached = true;
        if (!breachReason) {
          breachReason = `${raw.namespace} OUT OF FOV`;
        }
      }
    }

    let batteryV: number | null = null;
    let batteryPct: number | null = null;
    let flightRemainingSec: number | null = null;

    if (raw.hasBattery && raw.batteryV !== null) {
      batteryV = raw.batteryV;
      const vSpan =
        SAFETY_THRESHOLDS.batteryFullV - SAFETY_THRESHOLDS.batteryMinV;
      batteryPct = Math.max(
        0,
        Math.min(
          100,
          Math.round(((batteryV - SAFETY_THRESHOLDS.batteryMinV) / vSpan) * 100)
        )
      );
      const armedElapsedSec =
        raw.armed === true && raw.armedSinceMs !== null
          ? Math.max(0, (nowMs - raw.armedSinceMs) * 0.001)
          : 0;
      flightRemainingSec = Math.max(
        0,
        Math.round(
          Math.min(
            SAFETY_THRESHOLDS.flightWindowTotalSec - armedElapsedSec,
            (batteryPct / 100) * SAFETY_THRESHOLDS.flightWindowTotalSec
          )
        )
      );
    }

    snapshots.push({
      id: raw.id,
      namespace: raw.namespace,
      label: raw.label,
      arucoId: raw.arucoId,
      color: raw.color,
      hasOdom,
      hasTarget,
      hasBattery: raw.hasBattery,
      hasArmed: raw.hasArmed,
      hasAttitude: raw.hasAttitude,
      hasRc: raw.hasRc,
      hasCmdVel: raw.hasCmdVel,
      armed: raw.hasArmed ? raw.armed : null,
      position: hasOdom ? { ...raw.position } : null,
      velocity: hasOdom ? { ...raw.velocity } : null,
      rollDeg: raw.hasAttitude ? raw.rollDeg : null,
      pitchDeg: raw.hasAttitude ? raw.pitchDeg : null,
      yawDeg: raw.hasAttitude ? raw.yawDeg : null,
      targetPosition: hasTarget ? { ...raw.targetPosition } : null,
      targetYawDeg: hasTarget ? raw.targetYawDeg : null,
      driftDelta,
      drift3dM,
      cmdVel: raw.hasCmdVel && raw.cmdVel ? { ...raw.cmdVel } : null,
      cmdYawRate: raw.hasCmdVel ? raw.cmdYawRate : null,
      rcPwm: raw.hasRc && raw.rcPwm ? { ...raw.rcPwm } : null,
      hasCmdFeedback: raw.hasCmdFeedback,
      batteryV,
      batteryPct,
      flightRemainingSec,
      locHz,
      odomAgeMs,
      lastOdomMs: raw.lastOdomMs,
      locLost,
      selfHealingStatus,
      evictedReason: isEvicted
        ? (evictedReasons.get(raw.namespace) ?? raw.evictedReason ?? 'evicted')
        : null,
      slotAngleDeg: droneReport?.slot_angle_deg ?? null,
      slotLineOffsetM: droneReport?.slot_line_offset_m ?? null,
      wavePhaseDeg: droneReport?.wave_phase_deg ?? null,
    });
  }

  // Pairwise separation strictly across drones with received odometry that are NOT confirmed grounded
  // (keeps ACTIVE, SUSPECT, LANDING/SINGLE_LAND_HOLD, and OBSTACLE_HOLD drones inside safety check)
  const proximityMode: '2d_xy' | '3d_euclidean' =
    mode === 'circle_wave' ? '2d_xy' : '3d_euclidean';
  const airborneOdomDrones = snapshots.filter(
    (s): s is DroneLiveSnapshot & { position: Vec3 } => {
      if (!s.hasOdom || s.position === null) return false;
      if (confirmedGroundedSet !== null) {
        return !confirmedGroundedSet.has(s.namespace);
      }
      return s.selfHealingStatus !== 'EVICTED' && s.selfHealingStatus !== 'LANDED';
    }
  );
  const activeOdomDrones = snapshots.filter(
    (s): s is DroneLiveSnapshot & { position: Vec3 } =>
      s.selfHealingStatus !== 'EVICTED' &&
      s.selfHealingStatus !== 'LANDED' &&
      s.selfHealingStatus !== 'OBSTACLE_HOLD' &&
      s.hasOdom &&
      s.position !== null
  );

  let minSeparationM: number | null = null;
  let closestPairLabel = 'NA (Awaiting >=2 odom feeds)';
  const proximityPairs: ProximityPairAlert[] = [];

  if (airborneOdomDrones.length >= 2) {
    let bestSep = Infinity;
    for (let i = 0; i < airborneOdomDrones.length; i += 1) {
      for (let j = i + 1; j < airborneOdomDrones.length; j += 1) {
        const a = airborneOdomDrones[i];
        const b = airborneOdomDrones[j];
        const dist =
          proximityMode === '2d_xy'
            ? Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y)
            : Math.hypot(
                a.position.x - b.position.x,
                a.position.y - b.position.y,
                a.position.z - b.position.z
              );
        if (dist < bestSep) {
          bestSep = dist;
          closestPairLabel = `${a.namespace} ↔ ${b.namespace}`;
        }
        const eitherAirborne = Math.max(a.position.z, b.position.z) > 0.14;
        if (
          eitherAirborne &&
          dist <
            Math.max(params.dSafe * 1.25, SAFETY_THRESHOLDS.warnSeparationMarginM)
        ) {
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
    minSeparationM = Number.isFinite(bestSep) ? bestSep : null;
  } else if (airborneOdomDrones.length === 1) {
    closestPairLabel = 'Single active drone';
  }

  const targetPoints = snapshots
    .filter(
      (s): s is DroneLiveSnapshot & { targetPosition: Vec3 } =>
        s.hasTarget && s.targetPosition !== null
    )
    .map((s) => s.targetPosition);

  const odomPoints = activeOdomDrones.map((s) => s.position);
  const geomSample = targetPoints.length >= 2 ? targetPoints : odomPoints;
  const pca = computeHorizontalPcaSpread(geomSample);
  const rosReportedMode = detectReportedModeFromFsm(
    liveContext.rawFsmState,
    swarmSnap
  );
  const modeTitle =
    mode === 'line_wave' ? 'Task 1: Line Wave' : 'Task 2: Circular Wave';

  let modeAvailable = true;
  let modeUnavailableTitle: string | null = null;
  let modeUnavailableDetail: string | null = null;

  if (liveContext.sourceMode === 'live') {
    if (!liveContext.wsConnected) {
      modeAvailable = false;
      modeUnavailableTitle = `${modeTitle} — Not Available`;
      modeUnavailableDetail =
        'Live ROS 2 WebSocket bridge is disconnected. Telemetry and formation plots are NA.';
    } else if (receivedAnyOdomCount === 0 && targetPoints.length === 0) {
      modeAvailable = false;
      modeUnavailableTitle = `${modeTitle} — Not Available`;
      modeUnavailableDetail =
        'No active ROS 2 odometry or target-pose node is publishing on the mapped topics (NA).';
    } else if (
      mode === 'line_wave' &&
      (rosReportedMode === 'circle_wave' ||
        (rosReportedMode !== 'line_wave' &&
          geomSample.length >= 3 &&
          pca.perpRmsM > 0.11))
    ) {
      modeAvailable = false;
      modeUnavailableTitle = 'Task 1: Line Wave — Not Available';
      modeUnavailableDetail =
        rosReportedMode === 'circle_wave'
          ? `Active ROS 2 backend is publishing Task 2: Circular Wave (${liveContext.rawFsmState}). Line Wave is NA.`
          : 'Active ROS 2 target poses form a 2D circular orbit rather than a collinear line. Line Wave is NA.';
    } else if (
      mode === 'circle_wave' &&
      (rosReportedMode === 'line_wave' ||
        (rosReportedMode !== 'circle_wave' &&
          geomSample.length >= 3 &&
          pca.majorRmsM > 0.18 &&
          pca.perpRmsM < 0.04))
    ) {
      modeAvailable = false;
      modeUnavailableTitle = 'Task 2: Circular Wave — Not Available';
      modeUnavailableDetail =
        rosReportedMode === 'line_wave'
          ? `Active ROS 2 backend is publishing Task 1: Line Wave (${liveContext.rawFsmState}). Circular Wave is NA.`
          : 'Active ROS 2 target poses form a 1D collinear line rather than a circular orbit. Circular Wave is NA.';
    }
  }

  let meanFormationZ: number | null = null;
  if (modeAvailable) {
    if (targetPoints.length > 0) {
      meanFormationZ =
        targetPoints.reduce((acc, p) => acc + p.z, 0) / targetPoints.length;
    } else if (odomPoints.length > 0) {
      meanFormationZ =
        odomPoints.reduce((acc, p) => acc + p.z, 0) / odomPoints.length;
    }
  }

  const lineMetrics: LineAccuracyMetrics = modeAvailable
    ? computeLineAccuracy(snapshots, params, swarmSnap)
    : {
        collinearityErrorM: null,
        spacingErrorM: null,
        targetSpacingM: params.lineSpacing,
        currentLineLengthM: null,
        targetLineLengthM: null,
        perDroneDeltaZ: snapshots.map((d) => ({
          droneId: d.id,
          label: d.namespace,
          color: d.color,
          dzM: null,
        })),
      };

  const circleMetrics: CircleAccuracyMetrics = modeAvailable
    ? computeCircleAccuracy(snapshots, params, swarmSnap)
    : {
        meanRadialErrorM: null,
        maxRadialErrorM: null,
        angularSpacingErrorDeg: null,
        phaseSyncPct: null,
      };

  const rmsDriftCm =
    modeAvailable && errDroneCount > 0
      ? Math.sqrt(sumSqErrM2 / errDroneCount) * 100
      : null;
  const peakDriftCm =
    modeAvailable && errDroneCount > 0 ? peakErrM * 100 : null;
  const localizationUptimePct =
    sumTotalTicks > 0 ? (sumValidTicks / sumTotalTicks) * 100 : null;

  const groundedOrLandedCount = snapshots.filter(
    (s) =>
      s.selfHealingStatus === 'EVICTED' ||
      s.selfHealingStatus === 'LANDED' ||
      s.selfHealingStatus === 'OBSTACLE_HOLD'
  ).length;
  const activeDroneCount = Math.max(0, snapshots.length - groundedOrLandedCount);

  return {
    drones: snapshots,
    kpis: {
      rmsDriftCm,
      peakDriftCm,
      minSeparationM,
      closestPairLabel,
      hasBoundaryData: trackedCount > 0,
      geofenceBreached,
      fovBreached,
      breachReason,
      trackedCount,
      receivedAnyOdomCount,
      totalDrones: snapshots.length,
      activeDroneCount,
      evictedCount,
      originTagLocked,
      localizationUptimePct,
      proximityMode,
      proximityPairs,
      lineMetrics,
      circleMetrics,
      modeAvailable,
      modeUnavailableTitle,
      modeUnavailableDetail,
      meanFormationZ,
    },
  };
}

function computeLineAccuracy(
  drones: DroneLiveSnapshot[],
  params: FormationParams,
  swarmSnap: SwarmSelfHealingSnapshot | null = null
): LineAccuracyMetrics {
  const perDroneDeltaZ = drones.map((d) => ({
    droneId: d.id,
    label: d.namespace,
    color: d.color,
    dzM:
      d.selfHealingStatus === 'EVICTED' ||
      d.selfHealingStatus === 'LANDED' ||
      d.selfHealingStatus === 'OBSTACLE_HOLD'
        ? null
        : d.driftDelta
          ? d.driftDelta.z
          : null,
  }));

  const withBoth = drones.filter(
    (
      d
    ): d is DroneLiveSnapshot & { position: Vec3; targetPosition: Vec3 } =>
      d.selfHealingStatus !== 'EVICTED' &&
      d.selfHealingStatus !== 'LANDED' &&
      d.selfHealingStatus !== 'OBSTACLE_HOLD' &&
      d.hasOdom &&
      d.hasTarget &&
      d.position !== null &&
      d.targetPosition !== null
  );
  const withOdom = drones.filter(
    (d): d is DroneLiveSnapshot & { position: Vec3 } =>
      d.selfHealingStatus !== 'EVICTED' &&
      d.selfHealingStatus !== 'LANDED' &&
      d.selfHealingStatus !== 'OBSTACLE_HOLD' &&
      d.hasOdom &&
      d.position !== null
  );

  // Auto-detect active line axis from /swarm/state.formation or received ROS target poses
  let effectiveAxis: 'X' | 'Y' = params.lineAxis;
  if (typeof swarmSnap?.formation?.line_axis_deg === 'number') {
    const rad = (swarmSnap.formation.line_axis_deg * Math.PI) / 180;
    effectiveAxis = Math.abs(Math.sin(rad)) > Math.abs(Math.cos(rad)) ? 'Y' : 'X';
  }

  let effectiveSpacing =
    typeof swarmSnap?.formation?.line_spacing_m === 'number' &&
    swarmSnap.formation.line_spacing_m > 0.1
      ? swarmSnap.formation.line_spacing_m
      : params.lineSpacing;

  let fallbackLineLengthM: number | null = null;
  if (withBoth.length >= 2) {
    const xs = withBoth.map((d) => d.targetPosition.x);
    const ys = withBoth.map((d) => d.targetPosition.y);
    const spanX = Math.max(...xs) - Math.min(...xs);
    const spanY = Math.max(...ys) - Math.min(...ys);
    if (spanX > 0.15 || spanY > 0.15) {
      effectiveAxis = spanX > spanY ? 'X' : 'Y';
      const sortedTargets = [...withBoth]
        .map((d) =>
          effectiveAxis === 'Y' ? d.targetPosition.y : d.targetPosition.x
        )
        .sort((a, b) => a - b);
      fallbackLineLengthM =
        sortedTargets[sortedTargets.length - 1] - sortedTargets[0];
      const avgTargetGap =
        fallbackLineLengthM / Math.max(1, sortedTargets.length - 1);
      if (
        typeof swarmSnap?.formation?.line_spacing_m !== 'number' &&
        avgTargetGap > 0.15
      ) {
        effectiveSpacing = avgTargetGap;
      }
    }
  } else if (withBoth.length === 1) {
    fallbackLineLengthM = 0;
  }

  const currentLineLengthM =
    typeof swarmSnap?.formation?.current_line_length_m === 'number'
      ? swarmSnap.formation.current_line_length_m
      : fallbackLineLengthM;
  const targetLineLengthM =
    typeof swarmSnap?.formation?.target_line_length_m === 'number'
      ? swarmSnap.formation.target_line_length_m
      : currentLineLengthM;

  let collinearityErrorM: number | null = null;
  if (withBoth.length > 0) {
    let maxLat = 0;
    for (const d of withBoth) {
      const lateral =
        effectiveAxis === 'Y'
          ? Math.abs(d.position.x - d.targetPosition.x)
          : Math.abs(d.position.y - d.targetPosition.y);
      if (lateral > maxLat) maxLat = lateral;
    }
    collinearityErrorM = maxLat;
  }

  let spacingErrorM: number | null = null;
  if (withOdom.length >= 2) {
    const sorted = [...withOdom].sort((a, b) =>
      effectiveAxis === 'Y'
        ? a.position.y - b.position.y
        : a.position.x - b.position.x
    );
    let maxSpacingErr = 0;
    for (let i = 1; i < sorted.length; i += 1) {
      const actualGap =
        effectiveAxis === 'Y'
          ? sorted[i].position.y - sorted[i - 1].position.y
          : sorted[i].position.x - sorted[i - 1].position.x;
      const err = Math.abs(actualGap - effectiveSpacing);
      if (err > maxSpacingErr) maxSpacingErr = err;
    }
    spacingErrorM = maxSpacingErr;
  }

  return {
    collinearityErrorM,
    spacingErrorM,
    targetSpacingM: effectiveSpacing,
    currentLineLengthM,
    targetLineLengthM,
    perDroneDeltaZ,
  };
}

function computeCircleAccuracy(
  drones: DroneLiveSnapshot[],
  params: FormationParams,
  swarmSnap: SwarmSelfHealingSnapshot | null = null
): CircleAccuracyMetrics {
  const withOdom = drones.filter(
    (d): d is DroneLiveSnapshot & { position: Vec3 } =>
      d.selfHealingStatus !== 'EVICTED' &&
      d.selfHealingStatus !== 'LANDED' &&
      d.selfHealingStatus !== 'OBSTACLE_HOLD' &&
      d.hasOdom &&
      d.position !== null
  );
  if (withOdom.length === 0) {
    return {
      meanRadialErrorM: null,
      maxRadialErrorM: null,
      angularSpacingErrorDeg: null,
      phaseSyncPct: null,
    };
  }

  let sumRadialErr = 0;
  let maxRadialErr = 0;
  let sumZErr = 0;
  let zErrCount = 0;
  const anglesRad: number[] = [];

  const cx = swarmSnap?.formation?.center_xy?.[0] ?? 0;
  const cy = swarmSnap?.formation?.center_xy?.[1] ?? 0;
  const fallbackRadius =
    swarmSnap?.formation?.current_radius ?? params.circleRadius;

  for (const d of withOdom) {
    const refRadius =
      d.hasTarget && d.targetPosition !== null
        ? Math.hypot(d.targetPosition.x - cx, d.targetPosition.y - cy)
        : fallbackRadius;
    const rActual = Math.hypot(d.position.x - cx, d.position.y - cy);
    const rErr = Math.abs(rActual - refRadius);
    sumRadialErr += rErr;
    if (rErr > maxRadialErr) maxRadialErr = rErr;

    if (d.driftDelta !== null) {
      sumZErr += Math.abs(d.driftDelta.z);
      zErrCount += 1;
    }

    let ang = Math.atan2(d.position.y - cy, d.position.x - cx);
    if (ang < 0) ang += 2 * Math.PI;
    anglesRad.push(ang);
  }

  let angularSpacingErrorDeg: number | null = null;
  if (withOdom.length >= 2) {
    anglesRad.sort((a, b) => a - b);
    const idealStepDeg = 360 / withOdom.length;
    let maxAngErrDeg = 0;
    for (let i = 0; i < anglesRad.length; i += 1) {
      const next =
        i + 1 < anglesRad.length ? anglesRad[i + 1] : anglesRad[0] + 2 * Math.PI;
      const gapDeg = ((next - anglesRad[i]) * 180) / Math.PI;
      const errDeg = Math.abs(gapDeg - idealStepDeg);
      if (errDeg > maxAngErrDeg) maxAngErrDeg = errDeg;
    }
    angularSpacingErrorDeg = maxAngErrDeg;
  }

  let phaseSyncPct: number | null = null;
  if (zErrCount > 0) {
    const meanZErr = sumZErr / zErrCount;
    const denom = Math.max(0.06, params.amplitude);
    phaseSyncPct = Math.max(
      0,
      Math.min(100, Math.round((1 - meanZErr / denom) * 100))
    );
  }

  return {
    meanRadialErrorM: sumRadialErr / withOdom.length,
    maxRadialErrorM: maxRadialErr,
    angularSpacingErrorDeg,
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
  const cyclePeriod = Math.max(
    params.tWave,
    mode === 'circle_wave' ? params.tRot : params.tWave,
    1
  );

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
          const d =
            mode === 'circle_wave'
              ? Math.hypot(pts[i].x - pts[j].x, pts[i].y - pts[j].y)
              : Math.hypot(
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
    title:
      mode === 'circle_wave'
        ? '1. Pairwise 2D XY Separation'
        : '1. Pairwise 3D Separation',
    status: sepStatus,
    measuredValue: n >= 2 ? `${minCycleDist.toFixed(2)} m` : 'Single drone',
    limitText: `>= ${params.dSafe.toFixed(2)} m`,
    detail:
      sepStatus === 'FAIL'
        ? `Trajectory brings drones within ${minCycleDist.toFixed(2)} m (< ${params.dSafe.toFixed(2)} m safe ${mode === 'circle_wave' ? '2D XY' : '3D'} clearance). Increase ${mode === 'line_wave' ? 'line spacing' : 'orbit radius'}.`
        : sepStatus === 'WARN'
          ? `Minimum clearance ${minCycleDist.toFixed(2)} m is within 15% margin of d_safe.`
          : `All ${n} drones maintain >= ${minCycleDist.toFixed(2)} m ${mode === 'circle_wave' ? '2D XY' : '3D'} clearance across full wave cycle.`,
  });

  // 2. 10 ft Overhead Camera 2D Rectangular FOV Coverage at Crest (HFOV + VFOV)
  const crestZ = params.zBase + params.amplitude;
  const aspectRatio = params.cameraAspectRatio ?? 4 / 3;
  const wideAxis = params.cameraWideAxis ?? 'Y';
  const dualBonusX =
    wideAxis === 'Y' && n >= 5 ? (params.cameraOffsetX ?? 0.30) : 0;
  const crestFootprint = computeVisibleFootprintAtHeight(
    params.ceilingHeight,
    crestZ,
    params.cameraHfovDeg,
    aspectRatio,
    wideAxis,
    dualBonusX
  );
  const usableHalfX = Math.max(0, crestFootprint.halfWidthX - 0.08);
  const usableHalfY = Math.max(0, crestFootprint.halfWidthY - 0.08);
  const reqFovHalfX =
    mode === 'line_wave'
      ? params.lineAxis === 'X'
        ? Math.max(0, ((n - 1) * params.lineSpacing) / 2)
        : 0.05
      : params.circleRadius;
  const reqFovHalfY =
    mode === 'line_wave'
      ? params.lineAxis === 'Y'
        ? Math.max(0, ((n - 1) * params.lineSpacing) / 2)
        : 0.05
      : params.circleRadius;
  const marginX = usableHalfX - reqFovHalfX;
  const marginY = usableHalfY - reqFovHalfY;
  const worstMargin = Math.min(marginX, marginY);

  let fovStatus: ValidationSeverity = 'PASS';
  if (crestZ >= params.ceilingHeight - 0.2 || worstMargin < 0) {
    fovStatus = 'FAIL';
  } else if (worstMargin < 0.10) {
    fovStatus = 'WARN';
  }
  assertions.push({
    key: 'camera_fov_crest',
    title: '2. 2D Rectangular Camera FOV at Crest',
    status: fovStatus,
    measuredValue: `X:${reqFovHalfX.toFixed(2)}m, Y:${reqFovHalfY.toFixed(2)}m`,
    limitText: `X<=${usableHalfX.toFixed(2)}m, Y<=${usableHalfY.toFixed(2)}m (VFOV ${crestFootprint.vfovDeg.toFixed(1)}°)`,
    detail:
      fovStatus === 'FAIL'
        ? `Crest footprint clips ${
            wideAxis === 'Y'
              ? marginY < marginX
                ? 'horizontal HFOV'
                : 'vertical VFOV'
              : marginY < marginX
                ? 'vertical VFOV'
                : 'horizontal HFOV'
          } (AR ${aspectRatio.toFixed(2)} at z=${crestZ.toFixed(2)} m).`
        : fovStatus === 'WARN'
          ? `Crest footprint within 10 cm of ${
              wideAxis === 'Y'
                ? marginY < marginX
                  ? 'HFOV'
                  : 'VFOV'
                : marginY < marginX
                  ? 'VFOV'
                  : 'HFOV'
            } frustum edge.`
          : `Fits 2D rectangular frustum (margins X +${marginX.toFixed(2)}m, Y +${marginY.toFixed(2)}m).`,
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

  // 5. Live System & Hardware Readiness Gate (excluding intentionally evicted drones)
  const activeSlice = readiness.drones
    .slice(0, n)
    .filter((d) => d.selfHealingStatus !== 'EVICTED');
  const expectedActiveCount = Math.max(1, activeSlice.length);
  const freshOdomCount = activeSlice.filter(
    (d) => d.hasOdom && !d.locLost
  ).length;
  const lowBatDrones = activeSlice.filter(
    (d) =>
      d.hasBattery &&
      d.batteryPct !== null &&
      d.batteryPct < SAFETY_THRESHOLDS.batteryCritPct
  );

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
      sysDetail = `30 Hz synthetic telemetry active; switch to LIVE WS before physical flight.`;
    }
  } else if (!readiness.wsConnected) {
    sysStatus = 'FAIL';
    sysMeasured = 'WS Disconnected';
    sysDetail = 'ROS 2 WebSocket server (127.0.0.1:8765) is unreachable.';
  } else if (
    freshOdomCount < expectedActiveCount ||
    lowBatDrones.length > 0 ||
    !readiness.estopPublishable
  ) {
    sysStatus = 'FAIL';
    sysMeasured = `Odom ${freshOdomCount}/${expectedActiveCount} | E-Stop ${readiness.estopPublishable ? 'OK' : 'LOCKED'}`;
    sysDetail = !readiness.estopPublishable
      ? 'Remote E-Stop topic is not in websocket_server publish_allowlist!'
      : lowBatDrones.length > 0
        ? `Critical battery (<15%) reported on ${lowBatDrones.map((d) => d.namespace).join(', ')}.`
        : `Only ${freshOdomCount}/${expectedActiveCount} active drones have fresh ROS odometry (<250 ms).`;
  } else if (!readiness.videoHealthy) {
    sysStatus = 'WARN';
    sysMeasured = `Odom ${freshOdomCount}/${expectedActiveCount} | Video Offline`;
    sysDetail =
      'Telemetry & E-Stop ready, but local MJPEG video_server (8080) is not responding.';
  } else {
    sysStatus = 'PASS';
    sysMeasured = `${freshOdomCount}/${n} Ready + Video OK`;
    sysDetail =
      'WebSocket, MJPEG server, E-Stop allowlist, and fresh odometry verified.';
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
  if (mode === 'line_wave') {
    const axisDeg = params.lineAxis === 'Y' ? '90.0' : '0.0';
    return [
      'ros2 run circular_wave_sim unified_healing_swarm --ros-args',
      `-p task:=line_wave`,
      `-p num_drones:=${params.numDrones}`,
      `-p line_spacing:=${params.lineSpacing.toFixed(2)}`,
      `-p line_axis_deg:=${axisDeg}`,
      `-p z_base:=${params.zBase.toFixed(2)}`,
      `-p amplitude:=${params.amplitude.toFixed(2)}`,
      `-p t_wave:=${params.tWave.toFixed(1)}`,
      `-p d_safe:=${params.dSafe.toFixed(2)}`,
    ].join(' ');
  }
  return [
    'ros2 run circular_wave_sim unified_healing_swarm --ros-args',
    `-p task:=circular_wave`,
    `-p num_drones:=${params.numDrones}`,
    `-p radius:=${params.circleRadius.toFixed(2)}`,
    `-p z_base:=${params.zBase.toFixed(2)}`,
    `-p amplitude:=${params.amplitude.toFixed(2)}`,
    `-p t_rot:=${params.tRot.toFixed(1)}`,
    `-p t_wave:=${params.tWave.toFixed(1)}`,
    `-p d_safe:=${params.dSafe.toFixed(2)}`,
  ].join(' ');
}
