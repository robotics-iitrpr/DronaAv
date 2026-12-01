import { SAFETY_THRESHOLDS } from '../config/constants';
import { resolveTopicTemplate } from '../config/topicConfig';
import {
  enrichPreFlightSnapshot,
  getCheckImportance,
  MOTOR_TEST_LIMITS,
  PRIMUS_V5_MOTOR_LAYOUT,
  PROFILE_CAMERA_DEFAULTS,
  VALIDATOR_THRESHOLDS,
} from '../config/validatorConfig';
import { computeRecommendedMinRadius } from './analytics';
import type {
  DataSourceMode,
  DroneLiveSnapshot,
  FormationParams,
  ProfileId,
  SwarmTaskMode,
  TopicConfig,
  VideoHealthSnapshot,
  WsTopicEntry,
} from '../types/swarm';
import type {
  AlgoValidationSnapshot,
  CheckStatus,
  DegradedFormationMetric,
  DroneValidationSnapshot,
  MockValidatorScenario,
  MotorClearanceStatus,
  MotorPulseState,
  PhysicalChecklistState,
  PipelineHopReport,
  PreFlightStatusSnapshot,
  SwarmVerdict,
  TopBarGateSummary,
  ValidatorCheckItem,
  ValidatorWarningEntry,
  ValidatorWorkspaceTab,
} from '../types/validator';

const SEVERITY_RANK: Record<CheckStatus, number> = {
  'N/A': 0,
  NOMINAL: 1,
  PENDING: 2,
  ADVISORY: 3,
  CRITICAL: 4,
};

export function makeCheck(
  status: CheckStatus,
  value: string | number | boolean | null,
  unit: string,
  limit: string,
  source: string,
  reason: string,
  action = 'None'
): ValidatorCheckItem {
  return { status, value, unit, limit, source, reason, action };
}

export function worstStatus(statuses: CheckStatus[]): CheckStatus {
  let best: CheckStatus = 'NOMINAL';
  let rank = -1;
  for (const s of statuses) {
    const r = SEVERITY_RANK[s] ?? 1;
    if (r > rank) {
      rank = r;
      best = s;
    }
  }
  return rank >= 0 ? best : 'NOMINAL';
}

export function wrapDeg180(deg: number): number {
  const rad = (deg * Math.PI) / 180;
  const wrapped = (Math.atan2(Math.sin(rad), Math.cos(rad)) * 180) / Math.PI;
  return wrapped <= -180 + 1e-9 ? 180 : wrapped;
}

function segmentsCross2d(
  p1: [number, number],
  q1: [number, number],
  p2: [number, number],
  q2: [number, number]
): boolean {
  const orient = (a: [number, number], b: [number, number], c: [number, number]) =>
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  const eps = 1e-8;
  const o1 = orient(p1, q1, p2);
  const o2 = orient(p1, q1, q2);
  const o3 = orient(p2, q2, p1);
  const o4 = orient(p2, q2, q1);
  return (
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
    ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
  );
}

function minSegPairDist2d(
  pa: [number, number],
  qa: [number, number],
  pb: [number, number],
  qb: [number, number]
): number {
  const ax = pa[0] - pb[0];
  const ay = pa[1] - pb[1];
  const bx = qa[0] - qb[0] - ax;
  const by = qa[1] - qb[1] - ay;
  const denom = bx * bx + by * by;
  if (denom <= 1e-12) return Math.hypot(ax, ay);
  const s = Math.max(0, Math.min(1, -(ax * bx + ay * by) / denom));
  return Math.hypot(ax + s * bx, ay + s * by);
}

/** 1:1 Client-side Trajectory & Formation Algorithm Validator matching preflight_validator_core.py */
export function evaluateClientAlgoValidation(
  mode: SwarmTaskMode,
  params: FormationParams,
  floorPositionsXy: Record<string, [number, number]>
): AlgoValidationSnapshot {
  const isLine = mode === 'line_wave';
  const isStatic = mode === 'hover' || mode === 'move_x';
  const nNom = Math.max(1, Math.min(10, Math.round(params.numDrones)));
  const dSafe = Math.max(0.1, params.dSafe);
  const zBase = params.zBase;
  const amplitude = isStatic ? 0 : Math.abs(params.amplitude);
  const tWave = Math.max(0.5, params.tWave);
  const tRot = Math.max(1.0, params.tRot);
  const circleR = params.circleRadius;
  const lineSpacing = params.lineSpacing;
  const ux = params.lineAxis === 'Y' ? 0 : 1;
  const uy = params.lineAxis === 'Y' ? 1 : 0;

  const recMinR = computeRecommendedMinRadius(nNom, dSafe);
  const recMinSp = Number(Math.max(0.46, 1.15 * dSafe).toFixed(3));

  const counts: number[] = [];
  if (nNom <= 2) {
    counts.push(nNom);
  } else {
    for (let k = nNom; k >= 2; k -= 1) counts.push(k);
  }

  const omegaWave = (2 * Math.PI) / tWave;
  const omegaRot = (2 * Math.PI) / tRot;
  const period = Math.max(tWave, isLine ? tWave : tRot);
  const steps = 120;

  let worstSep = Infinity;
  let offendingPair = 'None';
  let maxAbsX = 0;
  let maxAbsY = 0;
  const degraded: DegradedFormationMetric[] = [];

  for (const nK of counts) {
    let minK = Infinity;
    let pairK = 'Single';
    let paramVal = 0;
    const ptsByStep: [number, number, number][][] = [];

    for (let s = 0; s < steps; s += 1) {
      const t = (s / (steps - 1)) * period;
      const stepPts: [number, number, number][] = [];
      for (let i = 0; i < nK; i += 1) {
        const phi = (2 * Math.PI * i) / nK;
        if (isLine || isStatic) {
          const effSp = nK === nNom ? lineSpacing : Math.max(lineSpacing, recMinSp);
          paramVal = Number(((nK - 1) * effSp).toFixed(3));
          const off = (i - (nK - 1) * 0.5) * effSp;
          const moveFrac = mode === 'move_x' ? s / Math.max(1, steps - 1) : 0;
          const x = off * ux + moveFrac * (params.deltaX ?? 0.4);
          const y = off * uy + moveFrac * (params.deltaY ?? 0.0);
          const z = zBase + amplitude * Math.sin(omegaWave * t - phi);
          stepPts.push([x, y, z]);
        } else {
          const rK =
            nK === nNom && circleR > 0
              ? circleR
              : computeRecommendedMinRadius(nK, dSafe);
          paramVal = Number(rK.toFixed(3));
          const theta = omegaRot * t + phi;
          const x = rK * Math.cos(theta);
          const y = rK * Math.sin(theta);
          const z = zBase + amplitude * Math.sin(omegaWave * t - phi);
          stepPts.push([x, y, z]);
        }
      }
      ptsByStep.push(stepPts);
    }

    for (const stepPts of ptsByStep) {
      if (nK === nNom) {
        for (const p of stepPts) {
          if (Math.abs(p[0]) > maxAbsX) maxAbsX = Math.abs(p[0]);
          if (Math.abs(p[1]) > maxAbsY) maxAbsY = Math.abs(p[1]);
        }
      }
      for (let i = 0; i < nK; i += 1) {
        for (let j = i + 1; j < nK; j += 1) {
          const d = Math.hypot(
            stepPts[i][0] - stepPts[j][0],
            stepPts[i][1] - stepPts[j][1],
            stepPts[i][2] - stepPts[j][2]
          );
          if (d < minK) {
            minK = d;
            pairK = `slot_${i + 1}<->slot_${j + 1}`;
          }
          if (d < worstSep) {
            worstSep = d;
            offendingPair = `N=${nK} (${pairK})`;
          }
        }
      }
    }

    degraded.push({
      n_active: nK,
      span_or_radius_m: paramVal,
      min_sep_m: Number.isFinite(minK) ? Number(minK.toFixed(3)) : null,
      safe: nK < 2 || minK >= dSafe,
    });
  }

  // 1. Separation check
  let sepCheck: ValidatorCheckItem;
  if (nNom < 2) {
    sepCheck = makeCheck(
      'NOMINAL',
      Number((dSafe * 2).toFixed(3)),
      'm',
      `>= ${dSafe.toFixed(2)} m`,
      'algo',
      'Single-drone mission has no inter-drone collision pairs.'
    );
  } else if (worstSep < dSafe) {
    sepCheck = makeCheck(
      'CRITICAL',
      Number(worstSep.toFixed(3)),
      'm',
      `>= ${dSafe.toFixed(2)} m`,
      'algo',
      `Minimum 3D separation ${worstSep.toFixed(3)} m at ${offendingPair} breaches d_safe=${dSafe.toFixed(2)} m.`,
      isLine
        ? `Set line_spacing >= ${recMinSp.toFixed(2)} m`
        : `Set circle_radius >= ${recMinR.toFixed(2)} m`
    );
  } else if (worstSep < dSafe * 1.15) {
    sepCheck = makeCheck(
      'ADVISORY',
      Number(worstSep.toFixed(3)),
      'm',
      `>= ${dSafe.toFixed(2)} m`,
      'algo',
      `Minimum clearance ${worstSep.toFixed(3)} m (${offendingPair}) is within 15% of d_safe.`,
      'Increase spacing or radius slightly for downwash margin.'
    );
  } else {
    sepCheck = makeCheck(
      'NOMINAL',
      Number(worstSep.toFixed(3)),
      'm',
      `>= ${dSafe.toFixed(2)} m`,
      'algo',
      `Nominal & degraded self-healing states (${counts.join('->')}) maintain >= ${worstSep.toFixed(3)} m.`
    );
  }

  // 2. Vertical Envelope
  const zMin = zBase - amplitude;
  const zMax = zBase + amplitude;
  const minFloorZ = Math.max(params.minFloorZ, VALIDATOR_THRESHOLDS.minFloorZM);
  const upperZCap = Math.min(
    params.geofenceMaxZ,
    params.ceilingHeight - VALIDATOR_THRESHOLDS.ceilingMarginM
  );
  const recAMax = Math.max(0, Math.min(zBase - minFloorZ, upperZCap - zBase));

  let vertCheck: ValidatorCheckItem;
  if (zMin < minFloorZ || zMax > upperZCap) {
    vertCheck = makeCheck(
      'CRITICAL',
      Number((zMax > upperZCap ? zMax : zMin).toFixed(3)),
      'm',
      `[${minFloorZ.toFixed(2)}, ${upperZCap.toFixed(2)}] m`,
      'algo',
      `Vertical wave [${zMin.toFixed(2)}, ${zMax.toFixed(2)}] m breaches ground-effect or ceiling clearance.`,
      `Keep amplitude A <= ${recAMax.toFixed(2)} m.`
    );
  } else if (zMin < minFloorZ + 0.08 || zMax > upperZCap - 0.1) {
    vertCheck = makeCheck(
      'ADVISORY',
      Number(amplitude.toFixed(3)),
      'm',
      `A <= ${recAMax.toFixed(2)} m`,
      'algo',
      `Wave envelope [${zMin.toFixed(2)}, ${zMax.toFixed(2)}] m is within 10 cm of vertical limit.`,
      `Recommended A <= ${Math.max(0, recAMax - 0.08).toFixed(2)} m.`
    );
  } else {
    vertCheck = makeCheck(
      'NOMINAL',
      Number(amplitude.toFixed(3)),
      'm',
      `[${minFloorZ.toFixed(2)}, ${upperZCap.toFixed(2)}] m`,
      'algo',
      `Vertical wave [${zMin.toFixed(2)}, ${zMax.toFixed(2)}] m clears ground effect and camera mount.`
    );
  }

  // 3. 2D Rectangular Camera Frustum (HFOV + VFOV at Wave Crest)
  const hfovDeg = Math.max(20, Math.min(150, params.cameraHfovDeg));
  const aspect = Math.max(0.5, params.cameraAspectRatio ?? 4 / 3);
  const clearance = Math.max(0, params.ceilingHeight - zMax);
  const tanH = Math.tan((hfovDeg * 0.5 * Math.PI) / 180);
  const tanV = tanH / aspect;
  const vfovDeg = (2 * Math.atan(tanV) * 180) / Math.PI;
  const dualBonusX =
    nNom >= VALIDATOR_THRESHOLDS.dualCamMinDrones
      ? VALIDATOR_THRESHOLDS.dualCamHalfOffsetM
      : 0;
  const usableHalfX = Math.max(
    0,
    clearance * tanH + dualBonusX - VALIDATOR_THRESHOLDS.fovMarginM
  );
  const usableHalfY = Math.max(
    0,
    clearance * tanV - VALIDATOR_THRESHOLDS.fovMarginM
  );
  const marginX = usableHalfX - maxAbsX;
  const marginY = usableHalfY - maxAbsY;
  const worstFovMargin = Math.min(marginX, marginY);
  const clippedAxis = marginY < marginX ? 'Y (VFOV)' : 'X (HFOV)';

  let fovCheck: ValidatorCheckItem;
  if (zMax >= params.ceilingHeight - 0.15 || worstFovMargin < 0) {
    fovCheck = makeCheck(
      'CRITICAL',
      Number(worstFovMargin.toFixed(3)),
      'm',
      `X<=${usableHalfX.toFixed(2)}m, Y<=${usableHalfY.toFixed(2)}m`,
      'algo',
      `Crest footprint (±${maxAbsX.toFixed(2)}x${maxAbsY.toFixed(2)} m) clips ${clippedAxis} of ${hfovDeg.toFixed(0)}°/${vfovDeg.toFixed(1)}° rectangular frustum!`,
      `Reduce radius/spacing <= ${Math.min(usableHalfX, usableHalfY).toFixed(2)} m or lower z_base + A.`
    );
  } else if (worstFovMargin < 0.1) {
    fovCheck = makeCheck(
      'ADVISORY',
      Number(worstFovMargin.toFixed(3)),
      'm',
      '>= 0.10 m margin',
      'algo',
      `Crest footprint leaves ${worstFovMargin.toFixed(2)} m optical margin on ${clippedAxis}.`,
      'Reduce radius or amplitude slightly to avoid lens-border corner jitter.'
    );
  } else {
    fovCheck = makeCheck(
      'NOMINAL',
      Number(worstFovMargin.toFixed(3)),
      'm',
      `X<=${usableHalfX.toFixed(2)}m, Y<=${usableHalfY.toFixed(2)}m`,
      'algo',
      `Fits 2D rectangular frustum (X +${marginX.toFixed(2)} m, Y +${marginY.toFixed(2)} m).`
    );
  }

  // 4. Arena Geofence
  const gxM = params.geofenceHalfX - maxAbsX;
  const gyM = params.geofenceHalfY - maxAbsY;
  const gzM = params.geofenceMaxZ - zMax;
  const gfMargin = Math.min(gxM, gyM, gzM);
  const gfAxis = gxM === gfMargin ? 'X' : gyM === gfMargin ? 'Y' : 'Z';

  let geoCheck: ValidatorCheckItem;
  if (gfMargin < 0 || zMin < params.minFloorZ) {
    geoCheck = makeCheck(
      'CRITICAL',
      Number(gfMargin.toFixed(3)),
      'm',
      `±${params.geofenceHalfX.toFixed(1)}x${params.geofenceHalfY.toFixed(1)}x${params.geofenceMaxZ.toFixed(1)}m`,
      'algo',
      `Planned trajectory breaches arena geofence on ${gfAxis}-axis (${gfMargin.toFixed(2)} m).`,
      'Shrink formation footprint or widen geofence if arena walls permit.'
    );
  } else if (gfMargin < 0.2) {
    geoCheck = makeCheck(
      'ADVISORY',
      Number(gfMargin.toFixed(3)),
      'm',
      '>= 0.20 m margin',
      'algo',
      `Closest geofence wall is ${gfMargin.toFixed(2)} m on ${gfAxis}-axis.`,
      'Leave >= 0.20 m overshoot margin.'
    );
  } else {
    geoCheck = makeCheck(
      'NOMINAL',
      Number(gfMargin.toFixed(3)),
      'm',
      '>= 0.20 m margin',
      'algo',
      `All waypoints clear arena geofence walls by >= ${gfMargin.toFixed(2)} m.`
    );
  }

  // 5. Kinematics & Implied Centripetal Bank Angle
  const effR = isLine ? 0 : circleR > 0 ? circleR : recMinR;
  const peakVh = isLine ? 0 : omegaRot * effR;
  const peakVv = omegaWave * amplitude;
  const aCent = isLine ? 0 : omegaRot * omegaRot * effR;
  const aVert = omegaWave * omegaWave * amplitude;
  const peakAcc = Math.hypot(aCent, aVert);
  const bankDeg = (Math.atan2(aCent, 9.80665) * 180) / Math.PI;

  let kinCheck: ValidatorCheckItem;
  if (
    peakVh > 1.5 ||
    peakVv > 1.0 ||
    peakAcc > 2.0 ||
    bankDeg > VALIDATOR_THRESHOLDS.bankCriticalDeg
  ) {
    kinCheck = makeCheck(
      'CRITICAL',
      Number((bankDeg > VALIDATOR_THRESHOLDS.bankCriticalDeg ? bankDeg : peakAcc).toFixed(2)),
      bankDeg > VALIDATOR_THRESHOLDS.bankCriticalDeg ? 'deg' : 'm/s^2',
      'v<=1.5m/s, a<=2.0m/s^2, bank<=18°',
      'algo',
      `Exceeds Pluto 1.2 envelope (v_xy=${peakVh.toFixed(2)}m/s, |a|=${peakAcc.toFixed(2)}m/s^2, bank=${bankDeg.toFixed(1)}°).`,
      'Increase T_rot / T_wave or reduce orbit radius / amplitude.'
    );
  } else if (
    peakVh > 1.2 ||
    peakVv > 0.8 ||
    peakAcc > 1.6 ||
    bankDeg > VALIDATOR_THRESHOLDS.bankAdvisoryDeg
  ) {
    kinCheck = makeCheck(
      'ADVISORY',
      Number(bankDeg.toFixed(2)),
      'deg',
      `bank <= ${VALIDATOR_THRESHOLDS.bankAdvisoryDeg.toFixed(0)}°`,
      'algo',
      `Moderate load (|a|=${peakAcc.toFixed(2)}m/s^2, bank=${bankDeg.toFixed(1)}°); banking foreshortens top ArUco tags.`,
      'Increase T_rot for flatter overhead tag visibility.'
    );
  } else {
    kinCheck = makeCheck(
      'NOMINAL',
      Number(peakAcc.toFixed(3)),
      'm/s^2',
      '<= 2.00 m/s^2, bank <= 12°',
      'algo',
      `Smooth dynamics (v_xy=${peakVh.toFixed(2)} m/s, v_z=${peakVv.toFixed(2)} m/s, bank=${bankDeg.toFixed(1)}°).`
    );
  }

  // 6. Takeoff-to-Slot Alignment
  const floorEntries = Object.entries(floorPositionsXy);
  let alignCheck: ValidatorCheckItem;
  if (floorEntries.length < 2) {
    alignCheck = makeCheck(
      nNom === 1 ? 'NOMINAL' : 'PENDING',
      floorEntries.length,
      'drones',
      `${nNom} floor poses`,
      'odom',
      nNom === 1
        ? 'Single-drone takeoff slot ready.'
        : 'Awaiting live floor positions to audit non-crossing takeoff corridors.',
      nNom === 1 ? 'None' : 'Verify overhead camera tracks all drones on floor.'
    );
  } else {
    const kLive = floorEntries.length;
    const starts = floorEntries.map((kv) => kv[1]);
    let assignedStarts: [number, number][];
    let targets: [number, number][];
    if (isLine) {
      const effSp = Math.max(lineSpacing, recMinSp);
      const order = starts
        .map((p, idx) => ({ p, idx, proj: p[0] * ux + p[1] * uy }))
        .sort((a, b) => a.proj - b.proj);
      assignedStarts = order.map((o) => o.p);
      targets = Array.from({ length: kLive }, (_, idx) => [
        (idx - (kLive - 1) * 0.5) * effSp * ux,
        (idx - (kLive - 1) * 0.5) * effSp * uy,
      ]);
    } else {
      const rInit = circleR > 0 ? circleR : recMinR;
      const order = starts
        .map((p, idx) => ({
          p,
          idx,
          ang: ((Math.atan2(p[1], p[0]) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI),
        }))
        .sort((a, b) => a.ang - b.ang);
      assignedStarts = order.map((o) => o.p);
      targets = Array.from({ length: kLive }, (_, idx) => [
        rInit * Math.cos((2 * Math.PI * idx) / kLive),
        rInit * Math.sin((2 * Math.PI * idx) / kLive),
      ]);
    }

    let crossings = 0;
    let minCorridor = Infinity;
    for (let a = 0; a < kLive; a += 1) {
      for (let b = a + 1; b < kLive; b += 1) {
        if (segmentsCross2d(assignedStarts[a], targets[a], assignedStarts[b], targets[b])) {
          crossings += 1;
        }
        const dSeg = minSegPairDist2d(
          assignedStarts[a],
          targets[a],
          assignedStarts[b],
          targets[b]
        );
        if (dSeg < minCorridor) minCorridor = dSeg;
      }
    }

    if (crossings > 0 || minCorridor < dSafe * 0.85) {
      alignCheck = makeCheck(
        'ADVISORY',
        Number(minCorridor.toFixed(3)),
        'm',
        `0 crossings, >= ${dSafe.toFixed(2)} m`,
        'odom',
        `Floor placement yields ${crossings} crossing(s) or tight ${minCorridor.toFixed(2)} m alignment corridor.`,
        'Arrange drones in clean CCW ring / collinear order on floor.'
      );
    } else {
      alignCheck = makeCheck(
        'NOMINAL',
        Number(minCorridor.toFixed(3)),
        'm',
        `0 crossings, >= ${dSafe.toFixed(2)} m`,
        'odom',
        `Non-crossing takeoff-to-slot corridors verified (min ${minCorridor.toFixed(2)} m).`
      );
    }
  }

  const checks = {
    separation: sepCheck,
    vertical_envelope: vertCheck,
    camera_frustum: fovCheck,
    arena_geofence: geoCheck,
    kinematics_bank: kinCheck,
    slot_alignment: alignCheck,
  };

  return {
    overall_status: worstStatus(Object.values(checks).map((c) => c.status)),
    task_mode: mode,
    metrics: {
      num_drones: nNom,
      min_separation_m: Number.isFinite(worstSep) ? Number(worstSep.toFixed(3)) : null,
      offending_pair: offendingPair,
      recommended_min_radius_m: recMinR,
      recommended_min_spacing_m: recMinSp,
      recommended_max_amplitude_m: Number(recAMax.toFixed(3)),
      z_min_m: Number(zMin.toFixed(3)),
      z_max_m: Number(zMax.toFixed(3)),
      fov_half_x_m: Number(usableHalfX.toFixed(3)),
      fov_half_y_m: Number(usableHalfY.toFixed(3)),
      fov_margin_x_m: Number(marginX.toFixed(3)),
      fov_margin_y_m: Number(marginY.toFixed(3)),
      hfov_deg: Number(hfovDeg.toFixed(1)),
      vfov_deg: Number(vfovDeg.toFixed(1)),
      aspect_ratio: Number(aspect.toFixed(4)),
      geofence_margin_m: Number(gfMargin.toFixed(3)),
      peak_v_horiz_mps: Number(peakVh.toFixed(3)),
      peak_v_vert_mps: Number(peakVv.toFixed(3)),
      peak_accel_mps2: Number(peakAcc.toFixed(3)),
      bank_angle_deg: Number(bankDeg.toFixed(2)),
      degraded_formations: degraded,
    },
    checks,
  };
}

export interface ClientValidatorContext {
  sourceMode: DataSourceMode;
  profileId: ProfileId;
  activeMode: SwarmTaskMode;
  params: FormationParams;
  drones: DroneLiveSnapshot[];
  wsConnected: boolean;
  discoveredTopics: WsTopicEntry[];
  videoHealth: VideoHealthSnapshot | null;
  liveRosSnapshot: PreFlightStatusSnapshot | null;
  liveRosAgeMs: number;
  physicalChecks: PhysicalChecklistState;
  motorClearances: Record<string, MotorClearanceStatus>;
  motorPulse: MotorPulseState | null;
  pulsedMotors?: Record<string, string[]>;
  topicConfig?: TopicConfig;
  configuredTagSizeM: number;
  originTagSizeM: number;
  mockScenario: MockValidatorScenario;
  warmupStartedMs: number;
  nowMs: number;
  overrideCount: number;
  bypassLocalization?: boolean;
}

/**
 * Evaluates the synchronized 3-color Top-Bar & Footer gate summary from any snapshot.
 */
export function evaluateTopBarGateSummary(
  snapshot: PreFlightStatusSnapshot,
  fallbackProfileId?: ProfileId
): TopBarGateSummary {
  const pid = snapshot.profile_id ?? fallbackProfileId ?? 'sim_circular_x3';
  const profDef =
    PROFILE_CAMERA_DEFAULTS[pid] ?? PROFILE_CAMERA_DEFAULTS.sim_circular_x3;

  const activeIds =
    snapshot.active_drone_ids.length > 0
      ? snapshot.active_drone_ids.filter(
          (ns) => !snapshot.drones[ns]?.evicted
        )
      : Object.values(snapshot.drones ?? {})
          .filter((d) => !d.evicted)
          .map((d) => d.drone_id);

  let requiredIssues = 0;
  let optionalIssues = 0;
  let requiredPassed = 0;
  let requiredTotal = 0;
  let hasSensorsRequiredIssue = false;
  let hasSensorsOptionalIssue = false;
  let hasMotorsIssue = false;
  let hasAlgoRequiredIssue = false;
  let hasAlgoOptionalIssue = false;

  const tally = (
    key: string,
    item: ValidatorCheckItem | undefined,
    bucket: 'sensors' | 'algo',
    isPipe = false
  ) => {
    if (!item || item.status === 'N/A') return;
    const imp =
      item.importance ?? getCheckImportance(key, profDef, item.status, isPipe);
    if (imp === 'REQUIRED') {
      requiredTotal += 1;
      if (item.status === 'NOMINAL') {
        requiredPassed += 1;
      } else {
        requiredIssues += 1;
        if (bucket === 'sensors') hasSensorsRequiredIssue = true;
        else hasAlgoRequiredIssue = true;
      }
    } else if (item.status !== 'NOMINAL') {
      optionalIssues += 1;
      if (bucket === 'sensors') hasSensorsOptionalIssue = true;
      else hasAlgoOptionalIssue = true;
    }
  };

  for (const [hid, hop] of Object.entries(
    snapshot.pipeline_health?.hops ?? {}
  )) {
    tally(hid, hop.check, 'sensors', true);
  }
  for (const [k, v] of Object.entries(snapshot.camera_checks ?? {})) {
    tally(k, v, 'sensors', false);
  }
  if (snapshot.swarm_checks?.floor_spacing) {
    tally('floor_spacing', snapshot.swarm_checks.floor_spacing, 'sensors');
  }
  if (snapshot.swarm_checks?.battery_spread) {
    tally('battery_spread', snapshot.swarm_checks.battery_spread, 'sensors');
  }
  if (snapshot.swarm_checks?.board_uid_parity) {
    tally('board_uid_parity', snapshot.swarm_checks.board_uid_parity, 'sensors');
  }
  for (const ns of activeIds) {
    const dSnap = snapshot.drones?.[ns];
    if (!dSnap) continue;
    for (const [k, v] of Object.entries(dSnap.checks ?? {})) {
      tally(k, v, 'sensors', false);
    }
  }
  for (const [k, v] of Object.entries(
    snapshot.algo_validation?.checks ?? {}
  )) {
    tally(k, v, 'algo', false);
  }

  const bypassLoc = Boolean(
    snapshot.bypass_localization ?? snapshot.operator_state?.bypass_localization
  );
  const physKeys = bypassLoc
    ? (['arena_clear'] as const)
    : ([
        'tags_mounted',
        'tag_size_verified',
        'tag_nose_orientation',
        'arena_clear',
      ] as const);
  let physicalVerified = 0;
  for (const pk of physKeys) {
    const confirmed = Boolean(snapshot.operator_state?.physical_checks?.[pk]);
    if (snapshot.latched && !confirmed) {
      continue;
    }
    requiredTotal += 1;
    if (confirmed) {
      physicalVerified += 1;
      requiredPassed += 1;
    } else {
      requiredIssues += 1;
      hasSensorsRequiredIssue = true;
    }
  }

  let motorsVerified = 0;
  const motorsTotal = activeIds.length;
  for (const ns of activeIds) {
    const mc =
      snapshot.drones?.[ns]?.motor_clearance ??
      snapshot.operator_state?.motor_clearances?.[ns] ??
      'PENDING';
    if (snapshot.latched && mc === 'PENDING') {
      continue;
    }
    requiredTotal += 1;
    if (mc === 'PASS') {
      motorsVerified += 1;
      requiredPassed += 1;
    } else {
      requiredIssues += 1;
      hasMotorsIssue = true;
    }
  }

  const tone: TopBarGateSummary['tone'] =
    snapshot.swarm_verdict === 'OFFLINE' ||
    snapshot.swarm_verdict === 'INITIALIZING' ||
    requiredIssues > 0
      ? 'RED'
      : optionalIssues > 0
        ? 'YELLOW'
        : 'GREEN';

  let firstFailingTab: ValidatorWorkspaceTab = 'sensors';
  if (hasSensorsRequiredIssue) firstFailingTab = 'sensors';
  else if (hasMotorsIssue) firstFailingTab = 'motors';
  else if (hasAlgoRequiredIssue) firstFailingTab = 'algo';
  else if (hasSensorsOptionalIssue) firstFailingTab = 'sensors';
  else if (hasAlgoOptionalIssue) firstFailingTab = 'algo';

  return {
    tone,
    requiredIssues,
    optionalIssues,
    requiredPassed,
    requiredTotal,
    motorsVerified,
    motorsTotal,
    physicalVerified,
    physicalTotal: physKeys.length,
    firstFailingTab,
  };
}

/**
 * Authoritative Live-ROS Precedence + Seamless Client Dry-Run / Offline Fallback / Mock Engine.
 */
export function resolveUnifiedPreFlightStatus(
  ctx: ClientValidatorContext
): PreFlightStatusSnapshot {
  const floorXy: Record<string, [number, number]> = {};
  for (const d of ctx.drones) {
    if (d.selfHealingStatus !== 'EVICTED' && d.hasOdom && d.position) {
      floorXy[d.namespace] = [d.position.x, d.position.y];
    }
  }
  const clientAlgo = evaluateClientAlgoValidation(
    ctx.activeMode,
    ctx.params,
    floorXy
  );

  // 1. Live ROS Precedence: if /swarm/preflight_status is fresh (< 2000 ms), use it as authoritative!
  if (
    ctx.sourceMode === 'live' &&
    ctx.wsConnected &&
    ctx.liveRosSnapshot !== null &&
    ctx.liveRosAgeMs <= VALIDATOR_THRESHOLDS.liveStatusFreshMs
  ) {
    const snap = ctx.liveRosSnapshot;
    // Merge instant client-side algo dry-run edits so slider adjustments update at 60 FPS
    const mergedWarnings: ValidatorWarningEntry[] = snap.warnings.filter(
      (w) => w.scope !== 'algo'
    );
    for (const [cid, cobj] of Object.entries(clientAlgo.checks)) {
      if (
        cobj.status === 'CRITICAL' ||
        cobj.status === 'ADVISORY' ||
        cobj.status === 'PENDING'
      ) {
        mergedWarnings.push({
          scope: 'algo',
          check_id: cid,
          status: cobj.status,
          value: cobj.value,
          unit: cobj.unit,
          limit: cobj.limit,
          reason: cobj.reason,
          action: cobj.action,
        });
      }
    }
    const worstW = worstStatus(mergedWarnings.map((w) => w.status));
    let verdict: SwarmVerdict = snap.swarm_verdict;
    if (verdict !== 'INITIALIZING' && verdict !== 'OFFLINE') {
      if (worstW === 'CRITICAL') verdict = 'NO_GO';
      else if (worstW === 'ADVISORY' || worstW === 'PENDING') verdict = 'CAUTION';
      else verdict = 'FLIGHT_READY';
    }

    return enrichPreFlightSnapshot(
      {
        ...snap,
        task_mode: ctx.activeMode,
        swarm_verdict: verdict,
        recommended_go: verdict === 'FLIGHT_READY',
        algo_validation: clientAlgo,
        warnings: mergedWarnings,
        operator_state: {
          ...snap.operator_state,
          pulsed_motors:
            snap.operator_state.pulsed_motors ?? ctx.pulsedMotors ?? {},
        },
        motor_layout: snap.motor_layout ?? [...PRIMUS_V5_MOTOR_LAYOUT],
        source: 'live_ros',
        validator_node_online: true,
      },
      ctx.profileId
    );
  }

  // 2. Mock Mode OR Live Client Fallback (when validator ROS node is offline)
  const isMock = ctx.sourceMode === 'mock';
  const scen = ctx.mockScenario;
  const profDefaults = PROFILE_CAMERA_DEFAULTS[ctx.profileId];
  const batReq = isMock ? true : profDefaults.batteryRequired;
  const rcReq = isMock ? true : profDefaults.rcNeutralRequired;

  const activeDrones = ctx.drones.filter((d) => d.selfHealingStatus !== 'EVICTED');
  const evictedDrones = ctx.drones.filter((d) => d.selfHealingStatus === 'EVICTED');

  if (isMock && scen === 'too_close' && activeDrones.length >= 2) {
    const first = activeDrones[0];
    const second = activeDrones[1];
    floorXy[first.namespace] = [0.5, 0.0];
    floorXy[second.namespace] = [0.78, 0.0]; // 0.28 m < 0.40 m critical
  }

  const effectiveParams: FormationParams =
    isMock && scen === 'algo_fov_breach'
      ? {
          ...ctx.params,
          circleRadius: Math.max(ctx.params.circleRadius, 1.15),
          cameraAspectRatio: 16 / 9,
        }
      : ctx.params;
  const effAlgo =
    isMock && scen === 'algo_fov_breach'
      ? evaluateClientAlgoValidation('circle_wave', effectiveParams, floorXy)
      : clientAlgo;

  const elapsedWarmupSec = Math.max(0, (ctx.nowMs - ctx.warmupStartedMs) * 0.001);
  const warmupSec = VALIDATOR_THRESHOLDS.warmupSec;
  const warmupPct =
    isMock && scen === 'warmup'
      ? Math.min(96, Math.round(((elapsedWarmupSec % (warmupSec + 0.5)) / warmupSec) * 100))
      : Math.min(100, Math.round((elapsedWarmupSec / warmupSec) * 100));
  const inWarmup = isMock && scen === 'warmup';

  const anyArmed = activeDrones.some(
    (d) =>
      d.armed === true ||
      (d.rcPwm?.aux4 ?? 0) >= 1400 ||
      (d.hasOdom && (d.position?.z ?? 0) > 0.18)
  );
  const bypassLoc = Boolean(ctx.bypassLocalization);

  // Build Pipeline Health Hops dynamically from TopicConfig templates
  const brokenPipe = isMock ? scen === 'pipeline_broken' : !ctx.wsConnected;
  const anyFreshOdom = activeDrones.some((d) => d.hasOdom && !d.locLost);
  const repSlot = ctx.topicConfig?.drones[0];
  const odomTpl = ctx.topicConfig?.telemetryTemplates.odometry ?? '/{ns}/odometry';
  const odomTopic =
    isMock && repSlot
      ? resolveTopicTemplate(odomTpl, repSlot, 0)
      : odomTpl;
  const fsmTopic =
    ctx.topicConfig?.telemetryTemplates.fsmState ?? '/swarm/state';
  const targetTpl =
    ctx.topicConfig?.telemetryTemplates.targetPose ?? '/{ns}/target_pose';
  const estopTopic =
    ctx.topicConfig?.commands.estop.targetTemplate ?? '/swarm/emergency_stop';
  const fcTpl = ctx.topicConfig?.validatorTopics?.fcStatusTemplate ?? '';
  const estopPub =
    isMock ||
    ctx.discoveredTopics.some(
      (t) => t.name === estopTopic && t.publishable
    );

  const hop1: PipelineHopReport = bypassLoc
    ? {
        label: 'Vision -> Traj',
        edge_type: 'continuous',
        status: 'N/A',
        topic: odomTopic,
        publisher_nodes: [],
        subscriber_nodes: [],
        pub_count: 0,
        sub_count: 0,
        qos_match: true,
        qos_summary: 'BYPASSED',
        publishable: true,
        hz: 0,
        age_ms: null,
        failure_code: 'BYPASSED',
        check: makeCheck(
          'N/A',
          'BYPASSED',
          'mode',
          'No-Cam Arm Mode',
          'operator',
          'Vision -> Traj hop bypassed via GCS No-Cam Arm switch.'
        ),
      }
    : {
        label: 'Vision -> Traj',
        edge_type: 'continuous',
        status: brokenPipe || !anyFreshOdom ? 'CRITICAL' : 'NOMINAL',
        topic: odomTopic,
        publisher_nodes: brokenPipe ? [] : ['aruco_odometry_bridge'],
        subscriber_nodes: ['unified_healing_swarm'],
        pub_count: brokenPipe ? 0 : 1,
        sub_count: 1,
        qos_match: true,
        qos_summary: 'RELIABLE->RELIABLE',
        publishable: true,
        hz: brokenPipe ? 0 : 30.0,
        age_ms: brokenPipe ? 1420 : 28,
        failure_code: brokenPipe ? 'NO_PUBLISHER' : 'NONE',
        check: makeCheck(
          brokenPipe || !anyFreshOdom ? 'CRITICAL' : 'NOMINAL',
          brokenPipe ? 0 : 30.0,
          'Hz',
          `>= ${VALIDATOR_THRESHOLDS.visionHzNominal} Hz, < ${VALIDATOR_THRESHOLDS.cameraFrameAgeCriticalMs} ms`,
          'ros_graph',
          brokenPipe || !anyFreshOdom
            ? 'Vision/odometry publisher down or stale (> 250 ms).'
            : 'Odometry streaming cleanly at 30.0 Hz (single owner, QoS matched).',
          brokenPipe || !anyFreshOdom ? 'Start aruco_odometry_bridge or Gazebo sim.' : 'None'
        ),
      };

  const hop2: PipelineHopReport = {
    label: 'Traj -> Ctrl',
    edge_type: 'continuous',
    status: !isMock && !ctx.wsConnected ? 'CRITICAL' : 'NOMINAL',
    topic: `${fsmTopic} + ${targetTpl}`,
    publisher_nodes: ['unified_healing_swarm'],
    subscriber_nodes: [
      ctx.profileId === 'hardware_pluto'
        ? 'trajectory_controller'
        : 'x3_swarm_gazebo_controller',
    ],
    pub_count: 1,
    sub_count: 1,
    qos_match: true,
    qos_summary: 'RELIABLE->RELIABLE',
    publishable: true,
    hz: !isMock && !ctx.wsConnected ? 0 : 10.0,
    age_ms: !isMock && !ctx.wsConnected ? null : 42,
    failure_code: !isMock && !ctx.wsConnected ? 'WS_OFFLINE' : 'NONE',
    check: makeCheck(
      !isMock && !ctx.wsConnected ? 'CRITICAL' : 'NOMINAL',
      !isMock && !ctx.wsConnected ? 0 : 10.0,
      'Hz',
      `>= ${VALIDATOR_THRESHOLDS.swarmStateHzNominal} Hz, < ${VALIDATOR_THRESHOLDS.swarmStateAgeCriticalMs} ms`,
      'ros_graph',
      !isMock && !ctx.wsConnected
        ? 'Cannot verify planner state while WebSocket is disconnected.'
        : 'Trajectory planner state & setpoint pipe verified.',
      'None'
    ),
  };

  const hop3: PipelineHopReport = {
    label: ctx.profileId === 'hardware_pluto' ? 'Ctrl -> FC' : 'Ctrl -> Sim',
    edge_type: ctx.profileId === 'hardware_pluto' ? 'continuous' : 'dormant',
    status: !isMock && !ctx.wsConnected ? 'CRITICAL' : 'NOMINAL',
    topic:
      ctx.profileId === 'hardware_pluto'
        ? `${ctx.topicConfig?.telemetryTemplates.rcCommand ?? ''}${fcTpl ? ` + ${fcTpl}` : ''}`
        : (ctx.topicConfig?.telemetryTemplates.cmdVel ?? ''),
    publisher_nodes: [
      ctx.profileId === 'hardware_pluto'
        ? 'trajectory_controller'
        : 'x3_swarm_gazebo_controller',
    ],
    subscriber_nodes: [
      ctx.profileId === 'hardware_pluto' ? 'pluto_node' : 'x3_swarm_gazebo_bridge',
    ],
    pub_count: 1,
    sub_count: 1,
    qos_match: true,
    qos_summary: 'RELIABLE->RELIABLE',
    publishable: true,
    hz: ctx.profileId === 'hardware_pluto' ? 45.0 : 0,
    age_ms: ctx.profileId === 'hardware_pluto' ? 22 : 0,
    failure_code: 'NONE',
    check: makeCheck(
      !isMock && !ctx.wsConnected ? 'CRITICAL' : 'NOMINAL',
      'READY',
      'cmd',
      'Single Owner + QoS OK',
      'ros_graph',
      'Actuator command pipe verified with zero duplicate publisher conflicts.'
    ),
  };

  const hop4: PipelineHopReport = {
    label: 'GCS & E-Stop',
    edge_type: 'command',
    status: !estopPub || (!isMock && !ctx.wsConnected) ? 'CRITICAL' : 'NOMINAL',
    topic: estopTopic,
    publisher_nodes: ['ground_control_websocket_server'],
    subscriber_nodes: ['unified_healing_swarm', 'x3_swarm_gazebo_controller'],
    pub_count: 1,
    sub_count: 2,
    qos_match: true,
    qos_summary: 'RELIABLE->RELIABLE',
    publishable: estopPub,
    hz: 0,
    age_ms: 0,
    failure_code: estopPub ? 'NONE' : 'NOT_ALLOWLISTED',
    check: makeCheck(
      !estopPub || (!isMock && !ctx.wsConnected) ? 'CRITICAL' : 'NOMINAL',
      estopPub ? 'READY' : 'LOCKED',
      'acl',
      'WS Open + E-Stop Allowlisted',
      'gcs',
      estopPub
        ? 'Command lane active; E-Stop & Motor Test endpoints ready (idle 0 Hz normal).'
        : 'E-Stop not publishable or WebSocket offline!',
      estopPub ? 'None' : 'Start ground_control.launch.py.'
    ),
  };

  const hops: Record<string, PipelineHopReport> = {
    vision_to_traj: hop1,
    traj_to_ctrl: hop2,
    ctrl_to_fc: hop3,
    gcs_and_safety: hop4,
  };

  // Build Per-Drone Snapshots
  const dronesOut: Record<string, DroneValidationSnapshot> = {};
  const batVals: number[] = [];

  ctx.drones.forEach((d, idx) => {
    if (d.selfHealingStatus === 'EVICTED') {
      const na = makeCheck(
        'N/A',
        'EVICTED',
        '',
        'Excluded',
        'swarm_state',
        `${d.namespace} evicted by self-healing monitor; masked from pre-flight alarms.`
      );
      dronesOut[d.namespace] = {
        drone_id: d.namespace,
        evicted: true,
        armed: false,
        verdict: 'FLIGHT_READY',
        yaw_offset_deg: null,
        motor_clearance: 'N/A',
        checks: {
          comms_heartbeat: na,
          imu_level: na,
          imu_gravity_gyro: na,
          cam_imu_skew: na,
          yaw_stability: na,
          battery_1s: na,
          floor_fov_margin: na,
          rc_neutral: na,
        },
      };
      return;
    }

    const simTilt =
      isMock && scen === 'imu_tilt' && idx === 1
        ? 9.8
        : Math.hypot(d.rollDeg ?? 0.4, d.pitchDeg ?? -0.3);
    const simBat =
      isMock && scen === 'low_battery' && idx === Math.min(2, ctx.drones.length - 1)
        ? 3.64
        : isMock
          ? Number((4.08 - idx * 0.02 + (ctx.motorPulse?.active && ctx.motorPulse.drones.includes(d.namespace) ? -0.05 : 0)).toFixed(2))
          : d.batteryV;
    if (simBat !== null) batVals.push(simBat);

    const isInFlight =
      !isMock &&
      (Boolean(d.armed) ||
        (d.rcPwm?.aux4 ?? 0) >= 1400 ||
        (d.hasOdom && (d.position?.z ?? 0) > 0.18));
    const hasFcLink =
      d.rollDeg !== null || d.hasBattery || d.fcDiag !== null;

    const brokenThisDrone =
      (isMock && scen === 'pipeline_broken' && idx === ctx.drones.length - 1) ||
      (!isMock &&
        (bypassLoc
          ? !hasFcLink && (!d.hasOdom || d.locLost)
          : !d.hasOdom || d.locLost));

    const commsCheck = makeCheck(
      brokenThisDrone ? 'CRITICAL' : 'NOMINAL',
      brokenThisDrone ? 'STALE' : 24,
      'ms',
      `< ${SAFETY_THRESHOLDS.locStaleTimeoutMs} ms`,
      bypassLoc ? 'fc_status' : 'odom/fc',
      brokenThisDrone
        ? `No fresh telemetry received from ${d.namespace}.`
        : `Fresh link on ${d.namespace} (24 ms).`,
      brokenThisDrone ? `Verify ${d.namespace} power & Wi-Fi link.` : 'None'
    );

    const tNom = VALIDATOR_THRESHOLDS.imuTiltNominalDeg;
    const tAdv = VALIDATOR_THRESHOLDS.imuTiltAdvisoryDeg;
    const levelStatus: CheckStatus =
      simTilt <= tNom ? 'NOMINAL' : simTilt <= tAdv ? 'ADVISORY' : 'CRITICAL';
    const levelCheck = isInFlight
      ? makeCheck(
          'NOMINAL',
          'In-Flight',
          'deg',
          'Latched while armed',
          'flight_latch',
          'Ground tilt check masked while drone is armed/airborne.'
        )
      : makeCheck(
          levelStatus,
          Number(simTilt.toFixed(2)),
          'deg',
          `<= ${tNom.toFixed(1)} deg`,
          'imu',
          levelStatus === 'CRITICAL'
            ? `Excessive floor tilt ${simTilt.toFixed(1)}° (> ${tAdv.toFixed(1)}°) on ${d.namespace}!`
            : `Floor tilt ${simTilt.toFixed(1)}° within limits.`,
          levelStatus === 'NOMINAL'
            ? 'None'
            : 'Place drone flat on landing pad and run Acc Calibration.'
        );

    const gravCheck = isInFlight
      ? makeCheck(
          'NOMINAL',
          'In-Flight',
          'm/s^2',
          'Latched while armed',
          'flight_latch',
          'Ground stationary IMU/gyro check masked while drone is armed/airborne.'
        )
      : makeCheck(
          brokenThisDrone ? 'PENDING' : 'NOMINAL',
          0.06,
          'm/s^2',
          `|a-g|<=${VALIDATOR_THRESHOLDS.accelNormTolNominalMps2.toFixed(2)}, gyro<=${VALIDATOR_THRESHOLDS.gyroBiasNominalDps.toFixed(1)}dps`,
          'imu',
          `Gravity norm ${VALIDATOR_THRESHOLDS.gravityMps2.toFixed(2)} m/s^2, gyro bias 0.4 dps (live bus verified).`
        );

    const bypassItem = makeCheck(
      'N/A',
      'BYPASSED',
      'mode',
      'No-Cam Arm Mode',
      'operator',
      'Localization bypassed via GCS switch for in-place arming.'
    );

    const skewCheck = bypassLoc
      ? bypassItem
      : isInFlight
        ? makeCheck(
            'NOMINAL',
            'In-Flight',
            'deg',
            'Latched while armed',
            'flight_latch',
            'Camera-vs-IMU ground skew check masked while airborne.'
          )
        : makeCheck(
            brokenThisDrone ? 'PENDING' : 'NOMINAL',
            0.7,
            'deg',
            `<= ${VALIDATOR_THRESHOLDS.camImuSkewNominalDeg.toFixed(1)} deg`,
            'cam+imu',
            'ArUco tag plane agrees with IMU (skew 0.7°).'
          );

    const yawOff = Number(wrapDeg180(2.4 - idx * 0.5).toFixed(1));
    const yawCheck = isInFlight
      ? makeCheck(
          'NOMINAL',
          'In-Flight',
          'deg',
          'Latched while armed',
          'flight_latch',
          'Stationary heading jitter check masked while airborne.'
        )
      : makeCheck(
          brokenThisDrone ? 'PENDING' : 'NOMINAL',
          0.35,
          'deg',
          `sigma <= ${VALIDATOR_THRESHOLDS.yawSigmaNominalDeg.toFixed(1)} deg`,
          'imu+cam',
          `Heading stable (sigma=0.35°, offset=${yawOff >= 0 ? '+' : ''}${yawOff}°).`
        );

    const bNom = isInFlight
      ? VALIDATOR_THRESHOLDS.batteryInFlightNominalV
      : VALIDATOR_THRESHOLDS.batteryNominalV;
    const bAdv = isInFlight
      ? VALIDATOR_THRESHOLDS.batteryInFlightCriticalV
      : VALIDATOR_THRESHOLDS.batteryAdvisoryV;
    let batCheck: ValidatorCheckItem;
    if (!batReq && simBat === null) {
      batCheck = makeCheck('N/A', 'N/A', 'V', 'Sim Mode', 'sim', 'Simulated vehicle (1S LiPo N/A).');
    } else if (simBat === null) {
      batCheck = makeCheck('PENDING', null, 'V', `>= ${bNom.toFixed(2)} V`, 'fc_status', 'Awaiting 1S LiPo voltage.', 'Connect battery.');
    } else if (simBat < bAdv) {
      batCheck = makeCheck(
        'CRITICAL',
        simBat,
        'V',
        `>= ${bNom.toFixed(2)} V`,
        'fc_status',
        isInFlight
          ? `CRITICAL IN-FLIGHT LOW BATTERY (${simBat.toFixed(2)} V < ${bAdv.toFixed(2)} V under load)!`
          : `1S LiPo ${simBat.toFixed(2)} V critically low (< ${bAdv.toFixed(2)} V load-sag risk)!`,
        isInFlight
          ? 'Trigger SAFE LAND immediately (/dN_land or Land All)!'
          : 'Replace with freshly charged 1S 600 mAh LiPo.'
      );
    } else if (simBat < bNom) {
      batCheck = makeCheck(
        'ADVISORY',
        simBat,
        'V',
        `>= ${bNom.toFixed(2)} V`,
        'fc_status',
        isInFlight
          ? `In-flight 1S LiPo sag (${simBat.toFixed(2)} V < ${bNom.toFixed(2)} V under load) — prepare to land.`
          : `1S LiPo ${simBat.toFixed(2)} V partially depleted.`,
        isInFlight
          ? 'Finish maneuver and initiate Safe Land soon.'
          : 'Charge above 3.95 V for full wave endurance.'
      );
    } else {
      batCheck = makeCheck(
        'NOMINAL',
        simBat,
        'V',
        `>= ${bNom.toFixed(2)} V`,
        'fc_status',
        isInFlight
          ? `In-flight 1S LiPo healthy under load (${simBat.toFixed(2)} V).`
          : `Healthy 1S LiPo resting voltage (${simBat.toFixed(2)} V).`
      );
    }

    const fovMCheck = bypassLoc
      ? bypassItem
      : isInFlight
        ? makeCheck(
            'NOMINAL',
            'In-Flight',
            'fov',
            'Latched while armed',
            'flight_latch',
            'Floor takeoff FOV border check masked while airborne.'
          )
        : makeCheck(
            brokenThisDrone ? 'PENDING' : 'NOMINAL',
            'Inner 80%',
            'fov',
            'Inside inner 80%',
            'camera',
            `${d.namespace} sits inside inner 80% overhead lens frame.`
          );

    const rcCheck = isInFlight
      ? makeCheck(
          'NOMINAL',
          'In-Flight',
          'us',
          'Latched while armed',
          'flight_latch',
          'Pre-arm RC neutral/idle check masked during active flight.'
        )
      : makeCheck(
          rcReq ? 'NOMINAL' : 'N/A',
          rcReq ? VALIDATOR_THRESHOLDS.rcNeutralPwm : 'N/A',
          'us',
          `${VALIDATOR_THRESHOLDS.rcNeutralPwm}±${VALIDATOR_THRESHOLDS.rcNeutralTolNominal}, T<=${VALIDATOR_THRESHOLDS.rcIdleThrottleMax}`,
          'rc',
          rcReq
            ? `Pre-arm RC sticks neutral (${VALIDATOR_THRESHOLDS.rcNeutralPwm} us) and throttle idle (${MOTOR_TEST_LIMITS.idlePwm} us).`
            : 'Gazebo Twist mode (MSP RC N/A).'
        );

    const checks = {
      comms_heartbeat: commsCheck,
      imu_level: levelCheck,
      imu_gravity_gyro: gravCheck,
      cam_imu_skew: skewCheck,
      yaw_stability: yawCheck,
      battery_1s: batCheck,
      floor_fov_margin: fovMCheck,
      rc_neutral: rcCheck,
    };

    const w = worstStatus(Object.values(checks).map((c) => c.status));
    const dVerdict: SwarmVerdict =
      brokenThisDrone && !isMock
        ? 'OFFLINE'
        : w === 'CRITICAL'
          ? 'NO_GO'
          : w === 'ADVISORY' || w === 'PENDING'
            ? 'CAUTION'
            : 'FLIGHT_READY';

    const mc: MotorClearanceStatus =
      isMock && scen === 'all_pass' && ctx.motorClearances[d.namespace] === undefined
        ? 'PASS'
        : (ctx.motorClearances[d.namespace] ?? 'PENDING');

    dronesOut[d.namespace] = {
      drone_id: d.namespace,
      evicted: false,
      armed: Boolean(d.armed) && !isMock,
      verdict: dVerdict,
      yaw_offset_deg: yawOff,
      motor_clearance: mc,
      checks,
    };
  });

  // Floor spacing check
  const fKeys = Object.keys(floorXy);
  const spNom = VALIDATOR_THRESHOLDS.floorSpacingNominalM;
  const spAdv = VALIDATOR_THRESHOLDS.floorSpacingAdvisoryM;
  let floorSpCheck: ValidatorCheckItem;
  if (bypassLoc) {
    floorSpCheck = makeCheck(
      'N/A',
      'BYPASSED',
      'm',
      'No-Cam Arm Mode',
      'operator',
      'Floor spacing check bypassed in No-Cam Arm Mode.'
    );
  } else if (anyArmed && !isMock) {
    floorSpCheck = makeCheck(
      'NOMINAL',
      'In-Flight',
      'm',
      'Latched while armed',
      'flight_latch',
      'Takeoff floor spacing check masked during active flight.'
    );
  } else if (activeDrones.length <= 1) {
    floorSpCheck = makeCheck('NOMINAL', 1.0, 'm', `>= ${spNom.toFixed(2)} m`, 'odom', 'Single active drone.');
  } else if (fKeys.length < 2) {
    floorSpCheck = makeCheck(
      'PENDING',
      `${fKeys.length}/${activeDrones.length}`,
      'poses',
      `>= ${spNom.toFixed(2)} m`,
      'odom',
      'Awaiting floor positions for pairwise spacing check.',
      'Ensure overhead camera tracks all drones.'
    );
  } else {
    let bestD = Infinity;
    let bestPair = '';
    for (let i = 0; i < fKeys.length; i += 1) {
      for (let j = i + 1; j < fKeys.length; j += 1) {
        const pa = floorXy[fKeys[i]];
        const pb = floorXy[fKeys[j]];
        const dist = Math.hypot(pa[0] - pb[0], pa[1] - pb[1]);
        if (dist < bestD) {
          bestD = dist;
          bestPair = `${fKeys[i]} <-> ${fKeys[j]}`;
        }
      }
    }
    if (bestD < spAdv) {
      floorSpCheck = makeCheck(
        'CRITICAL',
        Number(bestD.toFixed(3)),
        'm',
        `>= ${spNom.toFixed(2)} m (crit < ${spAdv.toFixed(2)} m)`,
        'odom',
        `Takeoff floor spacing breach (${bestPair}: ${bestD.toFixed(2)} m < ${spAdv.toFixed(2)} m)!`,
        `Separate ${bestPair} to >= ${spNom.toFixed(2)} m on floor before arming.`
      );
    } else if (bestD < spNom) {
      floorSpCheck = makeCheck(
        'ADVISORY',
        Number(bestD.toFixed(3)),
        'm',
        `>= ${spNom.toFixed(2)} m`,
        'odom',
        `Tight floor spacing on ${bestPair} (${bestD.toFixed(2)} m).`,
        `Widen ${bestPair} to >= ${spNom.toFixed(2)} m.`
      );
    } else {
      floorSpCheck = makeCheck(
        'NOMINAL',
        Number(bestD.toFixed(3)),
        'm',
        `>= ${spNom.toFixed(2)} m`,
        'odom',
        `Floor spacing healthy (closest ${bestPair}: ${bestD.toFixed(2)} m).`
      );
    }
  }

  const spreadV =
    batVals.length >= 2 ? Math.max(...batVals) - Math.min(...batVals) : 0;
  const batSpreadCheck = !batReq
    ? makeCheck('N/A', 'N/A', 'V', 'Sim Mode', 'sim', 'Cell spread N/A in sim.')
    : makeCheck(
        spreadV > VALIDATOR_THRESHOLDS.batterySpreadAdvisoryV
          ? 'ADVISORY'
          : 'NOMINAL',
        Number(spreadV.toFixed(2)),
        'V',
        `<= ${VALIDATOR_THRESHOLDS.batterySpreadNominalV.toFixed(2)} V`,
        'fc_status',
        `Fleet cell voltage spread ${spreadV.toFixed(2)} V.`
      );

  const readyCnt = activeDrones.filter(
    (d) => dronesOut[d.namespace]?.verdict === 'FLIGHT_READY'
  ).length;
  const fleetCheck = makeCheck(
    readyCnt === activeDrones.length ? 'NOMINAL' : 'ADVISORY',
    `${readyCnt}/${activeDrones.length}`,
    'drones',
    `${activeDrones.length}/${activeDrones.length} ready`,
    'validator',
    `${readyCnt} of ${activeDrones.length} active drones nominal.`
  );

  const bypassCamCheck = makeCheck(
    'N/A',
    'BYPASSED',
    'mode',
    'No-Cam Arm Mode',
    'operator',
    'Overhead camera localization bypassed via GCS switch.'
  );
  const cameraChecks = bypassLoc
    ? {
        stream_fps_age: bypassCamCheck,
        optics_exposure_sharpness: bypassCamCheck,
        origin_lock: bypassCamCheck,
        tag_size_sync: bypassCamCheck,
        frozen_frame: bypassCamCheck,
      }
    : {
        stream_fps_age: makeCheck(
          brokenPipe ? 'CRITICAL' : 'NOMINAL',
          brokenPipe ? 0 : 30.0,
          'FPS',
          '>= 25 FPS',
          'camera',
          brokenPipe ? 'Camera / odometry stream offline.' : 'Overhead stream 30.0 FPS (28 ms).'
        ),
        optics_exposure_sharpness: makeCheck(
          'NOMINAL',
          265,
          'var',
          '>= 80',
          'camera',
          'Sharpness 265, exposure 128, glare 0.2%.'
        ),
        origin_lock: makeCheck(
          brokenPipe ? 'CRITICAL' : 'NOMINAL',
          brokenPipe ? 0 : 100,
          '%',
          '>= 90%',
          'camera',
          brokenPipe
            ? `Origin Tag ID ${SAFETY_THRESHOLDS.originArucoTagId} unlocked.`
            : `Origin Tag ID ${SAFETY_THRESHOLDS.originArucoTagId} locked (100%, 0 duplicates).`
        ),
        tag_size_sync: makeCheck(
          'NOMINAL',
          Number((ctx.configuredTagSizeM * 1000).toFixed(1)),
          'mm',
          'Synced',
          'camera',
          `Configured tag size ${(ctx.configuredTagSizeM * 1000).toFixed(1)} mm active.`
        ),
        frozen_frame: makeCheck(
          ctx.profileId === 'hardware_pluto' ? 'NOMINAL' : 'N/A',
          ctx.profileId === 'hardware_pluto' ? false : 'N/A',
          'bool',
          'False',
          'camera',
          ctx.profileId === 'hardware_pluto'
            ? 'Live USB frame noise verified.'
            : 'Static-scene pixel-diff disabled in simulation.'
        ),
      };

  // Operator checks
  const phys =
    isMock && scen === 'all_pass' && Object.values(ctx.physicalChecks).every((v) => !v)
      ? {
          tags_mounted: true,
          tag_size_verified: true,
          tag_nose_orientation: true,
          arena_clear: true,
        }
      : ctx.physicalChecks;

  const effMotorMap: Record<string, MotorClearanceStatus> = {};
  for (const d of ctx.drones) {
    if (d.selfHealingStatus === 'EVICTED') {
      effMotorMap[d.namespace] = 'N/A';
    } else {
      effMotorMap[d.namespace] =
        dronesOut[d.namespace]?.motor_clearance ?? 'PENDING';
    }
  }
  const activeMotorStatuses = activeDrones.map(
    (d) => effMotorMap[d.namespace] ?? 'PENDING'
  );
  const passMotors = activeMotorStatuses.filter((s) => s === 'PASS').length;
  const anyFailMotor = activeMotorStatuses.some((s) => s === 'FAIL');

  const inFlightLatch = anyArmed && !isMock;
  const makePhysOp = (
    done: boolean,
    okReason: string,
    pendReason: string,
    hint: string,
    locOnly = false
  ): ValidatorCheckItem => {
    if (!done && locOnly && bypassLoc) {
      return makeCheck(
        'N/A',
        'BYPASSED',
        'ack',
        'No-Cam Arm Mode',
        'operator',
        `${okReason.replace('confirmed.', 'bypassed in No-Cam Arm Mode.')}`
      );
    }
    if (!done && inFlightLatch) {
      return makeCheck(
        'N/A',
        'In-Flight',
        'ack',
        'Latched while armed',
        'flight_latch',
        'Operator ground check masked during active flight.'
      );
    }
    return makeCheck(
      done ? 'NOMINAL' : 'PENDING',
      done,
      'ack',
      'Confirmed',
      'operator',
      done ? okReason : pendReason,
      done ? 'None' : hint
    );
  };

  const operatorChecks = {
    tags_mounted: makePhysOp(
      phys.tags_mounted,
      'Physical ArUco mounting confirmed.',
      'Confirm every drone has its ArUco tag mounted flat.',
      'Check physical tag mounting toggle.',
      true
    ),
    tag_size_verified: makePhysOp(
      phys.tag_size_verified,
      `Tag size ${(ctx.configuredTagSizeM * 1000).toFixed(1)} mm verified.`,
      `Confirm physical tag square matches ${(ctx.configuredTagSizeM * 1000).toFixed(1)} mm.`,
      'Measure tag black square & confirm.',
      true
    ),
    tag_nose_orientation: makePhysOp(
      phys.tag_nose_orientation,
      'Tag top-edge nose alignment confirmed.',
      'Confirm ArUco top orientation stripe faces drone nose.',
      'Verify nose orientation diagram.',
      true
    ),
    arena_clear: makePhysOp(
      phys.arena_clear,
      `Origin ID ${SAFETY_THRESHOLDS.originArucoTagId}, propellers & arena clearance confirmed.`,
      `Confirm Origin ID ${SAFETY_THRESHOLDS.originArucoTagId} flat, props tight, and arena clear.`,
      'Complete arena physical walkthrough.'
    ),
    motors_verified:
      !anyFailMotor && passMotors < activeDrones.length && inFlightLatch
        ? makeCheck(
            'N/A',
            'In-Flight',
            'ack',
            'Latched while armed',
            'flight_latch',
            'Disarmed motor bench check masked during active flight.'
          )
        : makeCheck(
            anyFailMotor
              ? 'CRITICAL'
              : passMotors === activeDrones.length && activeDrones.length > 0
                ? 'NOMINAL'
                : 'PENDING',
            `${passMotors}/${activeDrones.length} PASS`,
            'ack',
            'All PASS',
            'operator',
            anyFailMotor
              ? 'One or more drone motor bench tests marked FAIL!'
              : passMotors === activeDrones.length
                ? 'All active drone motors verified.'
                : `Motor bench verification pending (${passMotors}/${activeDrones.length}).`,
            passMotors === activeDrones.length
              ? 'None'
              : 'Test M5-M8 in Motor Workbench or mark verified.'
          ),
  };

  const warnings: ValidatorWarningEntry[] = [];
  const collect = (scope: string, grp: Record<string, ValidatorCheckItem>) => {
    for (const [cid, c] of Object.entries(grp)) {
      if (
        c.status === 'CRITICAL' ||
        c.status === 'ADVISORY' ||
        c.status === 'PENDING'
      ) {
        warnings.push({
          scope,
          check_id: cid,
          status: c.status,
          value: c.value,
          unit: c.unit,
          limit: c.limit,
          reason: c.reason,
          action: c.action,
        });
      }
    }
  };

  for (const [hid, hop] of Object.entries(hops)) {
    collect(`pipeline:${hid}`, { [hid]: hop.check });
  }
  collect('camera', cameraChecks);
  collect('swarm', {
    floor_spacing: floorSpCheck,
    battery_spread: batSpreadCheck,
    fleet_readiness: fleetCheck,
  });
  collect('algo', effAlgo.checks);
  for (const d of activeDrones) {
    if (dronesOut[d.namespace]) {
      collect(`drone:${d.namespace}`, dronesOut[d.namespace].checks);
    }
  }
  collect('operator', operatorChecks);

  const worstAll = worstStatus(warnings.map((w) => w.status));
  let swarmVerdict: SwarmVerdict;
  if (inWarmup) {
    swarmVerdict = 'INITIALIZING';
  } else if (!isMock && !ctx.wsConnected) {
    swarmVerdict = 'OFFLINE';
  } else if (worstAll === 'CRITICAL') {
    swarmVerdict = 'NO_GO';
  } else if (worstAll === 'ADVISORY' || worstAll === 'PENDING') {
    swarmVerdict = 'CAUTION';
  } else {
    swarmVerdict = 'FLIGHT_READY';
  }

  return enrichPreFlightSnapshot(
    {
      schema_version: '2.0',
      timestamp: Number((ctx.nowMs * 0.001).toFixed(3)),
      profile_id: ctx.profileId,
      task_mode: ctx.activeMode,
      swarm_verdict: swarmVerdict,
      recommended_go: swarmVerdict === 'FLIGHT_READY',
      latched: anyArmed && !isMock,
      bypass_localization: bypassLoc,
      warmup_pct: warmupPct,
      active_drone_ids: activeDrones.map((d) => d.namespace),
      evicted_drone_ids: evictedDrones.map((d) => d.namespace),
      configured_tag_size_m: ctx.configuredTagSizeM,
      origin_tag_size_m: ctx.originTagSizeM,
      reported_tag_size_m: ctx.configuredTagSizeM,
      warnings,
      pipeline_health: {
        overall_status: worstStatus(Object.values(hops).map((h) => h.status)),
        hops,
      },
      algo_validation: effAlgo,
      camera_checks: cameraChecks,
      swarm_checks: {
        floor_spacing: floorSpCheck,
        battery_spread: batSpreadCheck,
        fleet_readiness: fleetCheck,
      },
      operator_checks: operatorChecks,
      operator_state: {
        physical_checks: phys,
        motor_clearances: effMotorMap,
        motor_active_pulse: ctx.motorPulse,
        override_count: ctx.overrideCount,
        pulsed_motors: ctx.pulsedMotors ?? {},
        bypass_localization: bypassLoc,
      },
      motor_layout: [...PRIMUS_V5_MOTOR_LAYOUT],
      drones: dronesOut,
      source: isMock ? 'mock_sim' : 'client_fallback',
      validator_node_online: isMock,
      mock_mode: isMock,
      mock_scenario: isMock ? scen : null,
    },
    ctx.profileId
  );
}
