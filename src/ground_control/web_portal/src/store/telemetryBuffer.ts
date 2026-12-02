import {
  TRAIL_HISTORY_POINTS,
  Z_WAVEFORM_HISTORY_POINTS,
} from '../config/constants';
import type {
  ContinuousDronePoint,
  ContinuousTelemetrySample,
  DroneFcDiagnostics,
  DroneLiveSnapshot,
  DroneSelfHealingStatus,
  DroneSlotConfig,
  RcPwmReadout,
  SwarmKpiSummary,
  SwarmSelfHealingSnapshot,
  TopicRuntimeStats,
  Vec3,
  WsTopicEntry,
} from '../types/swarm';
import type { PreFlightStatusSnapshot } from '../types/validator';

export interface ZWaveformPoint {
  tSec: number;
  zActual: number | null;
  zTarget: number | null;
}

export interface MutableDroneTelemetry {
  id: string;
  namespace: string;
  label: string;
  arucoId: number;
  color: string;
  hasOdom: boolean;
  hasTarget: boolean;
  hasBattery: boolean;
  hasArmed: boolean;
  armed: boolean | null;
  armedSinceMs: number | null;
  position: Vec3;
  velocity: Vec3;
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
  gyroDps: Vec3 | null;
  accNormMps2: number | null;
  fcDiag: DroneFcDiagnostics | null;
  targetPosition: Vec3;
  targetYawDeg: number | null;
  cmdVel: Vec3 | null;
  cmdYawRate: number | null;
  rcPwm: RcPwmReadout | null;
  hasCmdFeedback: boolean;
  batteryV: number | null;
  batteryState: 0 | 1 | 2 | null;
  currentMa: number | null;
  mahDrawnTotal: number | null;
  armBaselineMahDrawn: number | null;
  armFallbackMahConsumed: number;
  armLastEnergySampleMs: number | null;
  mahConsumedSinceArm: number | null;
  lastOdomMs: number;
  rxTimestampsMs: number[];
  totalHealthSamples: number;
  validHealthSamples: number;
  trailRing: Float32Array;
  trailHead: number;
  trailCount: number;
  targetTrailRing: Float32Array;
  targetTrailHead: number;
  targetTrailCount: number;
  plannedPath: Vec3[];
  zHistory: ZWaveformPoint[];
  lastZSampleMs: number;
  selfHealingStatus: DroneSelfHealingStatus;
  evictedReason: string | null;
}

interface MutableTopicEntry {
  name: string;
  type: string;
  publishable: boolean;
  isImage: boolean;
  rxTimesMs: number[];
  lastMessageMs: number;
  lastPayload: Record<string, unknown> | null;
}

function createEmptyDroneTelemetry(slot: DroneSlotConfig): MutableDroneTelemetry {
  return {
    id: slot.id,
    namespace: slot.namespace,
    label: slot.label,
    arucoId: slot.arucoId,
    color: slot.color,
    hasOdom: false,
    hasTarget: false,
    hasBattery: false,
    hasArmed: false,
    armed: null,
    armedSinceMs: null,
    position: { x: 0, y: 0, z: 0 },
    velocity: { x: 0, y: 0, z: 0 },
    rollDeg: null,
    pitchDeg: null,
    yawDeg: null,
    gyroDps: null,
    accNormMps2: null,
    fcDiag: null,
    targetPosition: { x: 0, y: 0, z: 0 },
    targetYawDeg: null,
    cmdVel: null,
    cmdYawRate: null,
    rcPwm: null,
    hasCmdFeedback: false,
    batteryV: null,
    batteryState: null,
    currentMa: null,
    mahDrawnTotal: null,
    armBaselineMahDrawn: null,
    armFallbackMahConsumed: 0,
    armLastEnergySampleMs: null,
    mahConsumedSinceArm: null,
    lastOdomMs: 0,
    rxTimestampsMs: [],
    totalHealthSamples: 0,
    validHealthSamples: 0,
    trailRing: new Float32Array(TRAIL_HISTORY_POINTS * 3),
    trailHead: 0,
    trailCount: 0,
    targetTrailRing: new Float32Array(TRAIL_HISTORY_POINTS * 3),
    targetTrailHead: 0,
    targetTrailCount: 0,
    plannedPath: [],
    zHistory: [],
    lastZSampleMs: 0,
    selfHealingStatus: 'ACTIVE',
    evictedReason: null,
  };
}

class HighRateTelemetryBuffer {
  public drones: Map<string, MutableDroneTelemetry> = new Map();
  public orderedIds: string[] = [];
  public topics: Map<string, MutableTopicEntry> = new Map();
  public originTagLocked: boolean | null = null;
  public rawFsmState: string | null = null;
  public swarmState: SwarmSelfHealingSnapshot | null = null;
  public preflightStatus: PreFlightStatusSnapshot | null = null;
  public lastPreflightMs = 0;
  public arucoDiagnostics: Record<string, unknown> | null = null;
  public lastArucoDiagMs = 0;
  public fcStatusByDroneId: Map<
    string,
    { payload: Record<string, unknown>; rxMs: number }
  > = new Map();
  public continuousHistory: ContinuousTelemetrySample[] = [];
  private startEpochMs = performance.now();

  public syncSlots(slots: DroneSlotConfig[]): void {
    const nextIds: string[] = [];
    const seen = new Set<string>();

    for (const slot of slots) {
      nextIds.push(slot.id);
      seen.add(slot.id);
      const existing = this.drones.get(slot.id);
      if (existing) {
        existing.namespace = slot.namespace;
        existing.label = slot.label;
        existing.arucoId = slot.arucoId;
        existing.color = slot.color;
      } else {
        this.drones.set(slot.id, createEmptyDroneTelemetry(slot));
      }
    }

    for (const oldId of Array.from(this.drones.keys())) {
      if (!seen.has(oldId)) {
        this.drones.delete(oldId);
      }
    }

    this.orderedIds = nextIds;
  }

  /** Complete wipe when switching between MOCK and LIVE WS so zero synthetic data ever leaks. */
  public resetAllForCleanSession(slots: DroneSlotConfig[]): void {
    this.drones.clear();
    this.topics.clear();
    this.originTagLocked = null;
    this.rawFsmState = null;
    this.swarmState = null;
    this.preflightStatus = null;
    this.lastPreflightMs = 0;
    this.arucoDiagnostics = null;
    this.lastArucoDiagMs = 0;
    this.fcStatusByDroneId.clear();
    this.continuousHistory = [];
    this.startEpochMs = performance.now();
    this.syncSlots(slots);
  }

  public applySwarmSelfHealingSnapshot(snap: SwarmSelfHealingSnapshot): void {
    this.swarmState = snap;
    const evictedMap = new Map<string, string>();
    if (Array.isArray(snap.evicted_drones)) {
      for (const item of snap.evicted_drones) {
        if (item && typeof item.drone_id === 'string') {
          evictedMap.set(item.drone_id, item.reason ?? 'evicted');
        }
      }
    }
    for (const d of this.drones.values()) {
      const report = snap.drones?.[d.namespace];
      if (evictedMap.has(d.namespace) || report?.status === 'EVICTED') {
        d.selfHealingStatus = 'EVICTED';
        d.evictedReason = evictedMap.get(d.namespace) ?? 'evicted';
        d.hasTarget = false;
        d.armed = false;
        d.hasArmed = true;
      } else if (
        report?.status === 'SUSPECT' ||
        snap.fault?.suspect_drone === d.namespace
      ) {
        d.selfHealingStatus = 'SUSPECT';
        d.evictedReason = null;
      } else {
        d.selfHealingStatus = 'ACTIVE';
        d.evictedReason = null;
      }
    }
  }

  public syncTopicDirectory(entries: WsTopicEntry[]): void {
    const activeNames = new Set<string>();
    for (const item of entries) {
      activeNames.add(item.name);
      const existing = this.topics.get(item.name);
      if (existing) {
        existing.type = item.type;
        existing.publishable = Boolean(item.publishable);
        existing.isImage = Boolean(item.is_image);
      } else {
        this.topics.set(item.name, {
          name: item.name,
          type: item.type,
          publishable: Boolean(item.publishable),
          isImage: Boolean(item.is_image),
          rxTimesMs: [],
          lastMessageMs: 0,
          lastPayload: null,
        });
      }
    }
    for (const key of Array.from(this.topics.keys())) {
      if (!activeNames.has(key)) {
        this.topics.delete(key);
      }
    }
  }

  public recordRawTopicMessage(
    topic: string,
    type: string,
    payload: Record<string, unknown>,
    nowMs: number,
    pausedInspector = false
  ): void {
    let entry = this.topics.get(topic);
    if (!entry) {
      entry = {
        name: topic,
        type,
        publishable: false,
        isImage: false,
        rxTimesMs: [],
        lastMessageMs: 0,
        lastPayload: null,
      };
      this.topics.set(topic, entry);
    }
    entry.rxTimesMs.push(nowMs);
    const cutoff = nowMs - 1500;
    while (entry.rxTimesMs.length > 0 && entry.rxTimesMs[0] < cutoff) {
      entry.rxTimesMs.shift();
    }
    entry.lastMessageMs = nowMs;
    if (!pausedInspector) {
      entry.lastPayload = payload;
    }
  }

  public updateOdometry(
    droneId: string,
    pos: Vec3,
    vel: Vec3 | null,
    yawDeg: number | null,
    nowMs: number,
    rollDeg: number | null = null,
    pitchDeg: number | null = null
  ): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (
      !Number.isFinite(pos.x) ||
      !Number.isFinite(pos.y) ||
      !Number.isFinite(pos.z)
    ) {
      return;
    }

    d.hasOdom = true;
    d.position.x = pos.x;
    d.position.y = pos.y;
    d.position.z = pos.z;
    if (vel) {
      d.velocity.x = vel.x;
      d.velocity.y = vel.y;
      d.velocity.z = vel.z;
    }
    if (rollDeg !== null && Number.isFinite(rollDeg)) {
      d.rollDeg = rollDeg;
    }
    if (pitchDeg !== null && Number.isFinite(pitchDeg)) {
      d.pitchDeg = pitchDeg;
    }
    if (yawDeg !== null && Number.isFinite(yawDeg)) {
      d.yawDeg = yawDeg;
    }

    d.lastOdomMs = nowMs;
    d.rxTimestampsMs.push(nowMs);
    const cutoff = nowMs - 1500;
    while (d.rxTimestampsMs.length > 0 && d.rxTimestampsMs[0] < cutoff) {
      d.rxTimestampsMs.shift();
    }

    const writeIdx = d.trailHead * 3;
    d.trailRing[writeIdx] = pos.x;
    d.trailRing[writeIdx + 1] = pos.y;
    d.trailRing[writeIdx + 2] = pos.z;
    d.trailHead = (d.trailHead + 1) % TRAIL_HISTORY_POINTS;
    if (d.trailCount < TRAIL_HISTORY_POINTS) {
      d.trailCount += 1;
    }

    this.maybeSampleZPoint(d, nowMs);
  }

  public updateTargetPose(
    droneId: string,
    targetPos: Vec3,
    targetYawDeg: number | null,
    nowMs = performance.now()
  ): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (
      !Number.isFinite(targetPos.x) ||
      !Number.isFinite(targetPos.y) ||
      !Number.isFinite(targetPos.z)
    ) {
      return;
    }
    d.hasTarget = true;
    d.targetPosition.x = targetPos.x;
    d.targetPosition.y = targetPos.y;
    d.targetPosition.z = targetPos.z;
    if (targetYawDeg !== null && Number.isFinite(targetYawDeg)) {
      d.targetYawDeg = targetYawDeg;
    }

    const writeIdx = d.targetTrailHead * 3;
    d.targetTrailRing[writeIdx] = targetPos.x;
    d.targetTrailRing[writeIdx + 1] = targetPos.y;
    d.targetTrailRing[writeIdx + 2] = targetPos.z;
    d.targetTrailHead = (d.targetTrailHead + 1) % TRAIL_HISTORY_POINTS;
    if (d.targetTrailCount < TRAIL_HISTORY_POINTS) {
      d.targetTrailCount += 1;
    }

    this.maybeSampleZPoint(d, nowMs);
  }

  private maybeSampleZPoint(d: MutableDroneTelemetry, nowMs: number): void {
    if (nowMs - d.lastZSampleMs < 48) return;
    if (!d.hasOdom && !d.hasTarget) return;
    d.lastZSampleMs = nowMs;
    const tSec = (nowMs - this.startEpochMs) * 0.001;
    d.zHistory.push({
      tSec,
      zActual: d.hasOdom ? d.position.z : null,
      zTarget: d.hasTarget ? d.targetPosition.z : null,
    });
    if (d.zHistory.length > Z_WAVEFORM_HISTORY_POINTS) {
      d.zHistory.shift();
    }
  }

  public updateCmdVel(droneId: string, linear: Vec3, yawRate: number): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    d.cmdVel = { x: linear.x, y: linear.y, z: linear.z };
    d.cmdYawRate = yawRate;
    d.hasCmdFeedback = true;
  }

  public updateRcPwm(droneId: string, pwm: RcPwmReadout): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    d.rcPwm = pwm;
    d.hasCmdFeedback = true;
  }

  public updateBattery(droneId: string, voltage: number): void {
    const d = this.drones.get(droneId);
    if (!d || !Number.isFinite(voltage)) return;
    d.hasBattery = true;
    d.batteryV = voltage;
  }

  public updateFcBatteryTelemetry(
    droneId: string,
    batteryWarning: number | null,
    currentMa: number | null,
    mahDrawn: number | null,
    nowMs: number
  ): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (
      batteryWarning !== null &&
      Number.isFinite(batteryWarning) &&
      batteryWarning >= 0
    ) {
      d.batteryState = Math.min(2, Math.max(0, Math.round(batteryWarning))) as
        | 0
        | 1
        | 2;
    }
    if (currentMa !== null && Number.isFinite(currentMa)) {
      d.currentMa = currentMa;
    }
    if (mahDrawn !== null && Number.isFinite(mahDrawn) && mahDrawn >= 0) {
      d.mahDrawnTotal = mahDrawn;
    }

    if (d.armed === true) {
      if (d.armLastEnergySampleMs !== null && d.currentMa !== null) {
        const dtMs = Math.max(0, Math.min(2000, nowMs - d.armLastEnergySampleMs));
        d.armFallbackMahConsumed +=
          (Math.max(0, d.currentMa) * (dtMs / 1000.0)) / 3600.0;
      }
      d.armLastEnergySampleMs = nowMs;

      if (d.mahDrawnTotal !== null) {
        if (d.armBaselineMahDrawn === null) {
          d.armBaselineMahDrawn = d.mahDrawnTotal;
        }
        const rawDelta = Math.max(0, d.mahDrawnTotal - d.armBaselineMahDrawn);
        d.mahConsumedSinceArm =
          rawDelta > 0 || d.mahDrawnTotal > 0
            ? Number(rawDelta.toFixed(1))
            : Number(d.armFallbackMahConsumed.toFixed(1));
      } else if (d.currentMa !== null) {
        d.mahConsumedSinceArm = Number(d.armFallbackMahConsumed.toFixed(1));
      }
    } else if (d.mahConsumedSinceArm === null && d.mahDrawnTotal !== null) {
      d.mahConsumedSinceArm = 0;
    }
  }

  public clearEvictionsForReset(): void {
    if (this.swarmState) {
      this.swarmState = {
        ...this.swarmState,
        evicted_drones: [],
        drones: Object.fromEntries(
          Object.entries(this.swarmState.drones ?? {}).map(([ns, rep]) => [
            ns,
            rep.status === 'EVICTED' ? { ...rep, status: 'ACTIVE' } : rep,
          ])
        ),
      };
    }
    for (const d of this.drones.values()) {
      if (d.selfHealingStatus === 'EVICTED') {
        d.selfHealingStatus = 'ACTIVE';
        d.evictedReason = null;
      }
    }
  }

  public updateArmed(droneId: string, armed: boolean, nowMs: number): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (d.selfHealingStatus === 'EVICTED' && armed) {
      return;
    }
    d.hasArmed = true;
    if (armed && d.armed !== true) {
      d.armedSinceMs = nowMs;
      d.armBaselineMahDrawn = d.mahDrawnTotal;
      d.armFallbackMahConsumed = 0;
      d.armLastEnergySampleMs = nowMs;
      d.mahConsumedSinceArm = 0;
    } else if (!armed) {
      d.armedSinceMs = null;
      d.armLastEnergySampleMs = null;
    }
    d.armed = armed;
  }

  public setAllArmed(armed: boolean, nowMs: number): void {
    for (const d of this.drones.values()) {
      d.hasArmed = true;
      if (armed && d.armed !== true) {
        d.armedSinceMs = nowMs;
        d.armBaselineMahDrawn = d.mahDrawnTotal;
        d.armFallbackMahConsumed = 0;
        d.armLastEnergySampleMs = nowMs;
        d.mahConsumedSinceArm = 0;
      } else if (!armed) {
        d.armedSinceMs = null;
        d.armLastEnergySampleMs = null;
      }
      d.armed = armed;
    }
  }

  public readOrderedTrail(droneId: string): Vec3[] {
    const d = this.drones.get(droneId);
    if (!d || !d.hasOdom || d.trailCount === 0) return [];
    const pts: Vec3[] = new Array<Vec3>(d.trailCount);
    const start = d.trailCount < TRAIL_HISTORY_POINTS ? 0 : d.trailHead;
    for (let i = 0; i < d.trailCount; i += 1) {
      const ringIdx = ((start + i) % TRAIL_HISTORY_POINTS) * 3;
      pts[i] = {
        x: d.trailRing[ringIdx],
        y: d.trailRing[ringIdx + 1],
        z: d.trailRing[ringIdx + 2],
      };
    }
    return pts;
  }

  public updatePlannedPath(droneId: string, rawPts: Vec3[]): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (rawPts.length <= TRAIL_HISTORY_POINTS) {
      d.plannedPath = rawPts;
      return;
    }
    const sampled: Vec3[] = [];
    const stride = (rawPts.length - 1) / (TRAIL_HISTORY_POINTS - 1);
    for (let i = 0; i < TRAIL_HISTORY_POINTS; i += 1) {
      sampled.push(rawPts[Math.min(rawPts.length - 1, Math.round(i * stride))]);
    }
    d.plannedPath = sampled;
  }

  public readOrderedTargetTrail(droneId: string): Vec3[] {
    const d = this.drones.get(droneId);
    if (!d) return [];
    if (d.plannedPath.length >= 2) {
      return d.plannedPath;
    }
    if (!d.hasTarget || d.targetTrailCount === 0) return [];
    const pts: Vec3[] = new Array<Vec3>(d.targetTrailCount);
    const start =
      d.targetTrailCount < TRAIL_HISTORY_POINTS ? 0 : d.targetTrailHead;
    for (let i = 0; i < d.targetTrailCount; i += 1) {
      const ringIdx = ((start + i) % TRAIL_HISTORY_POINTS) * 3;
      pts[i] = {
        x: d.targetTrailRing[ringIdx],
        y: d.targetTrailRing[ringIdx + 1],
        z: d.targetTrailRing[ringIdx + 2],
      };
    }
    return pts;
  }

  public clearTrailsAndHistory(): void {
    this.startEpochMs = performance.now();
    this.continuousHistory = [];
    for (const d of this.drones.values()) {
      d.trailHead = 0;
      d.trailCount = 0;
      d.targetTrailHead = 0;
      d.targetTrailCount = 0;
      d.plannedPath = [];
      d.zHistory = [];
      d.lastZSampleMs = 0;
    }
  }

  public pushContinuousSample(
    drones: DroneLiveSnapshot[],
    kpis: SwarmKpiSummary,
    nowMs: number
  ): void {
    const tSec = Number(
      (Math.max(0, nowMs - this.startEpochMs) * 0.001).toFixed(2)
    );
    const points: ContinuousDronePoint[] = drones.map((d) => ({
      droneId: d.id,
      namespace: d.namespace,
      color: d.color,
      active: d.selfHealingStatus !== 'EVICTED',
      x: d.position ? d.position.x : null,
      y: d.position ? d.position.y : null,
      z: d.position ? d.position.z : null,
      tx: d.targetPosition ? d.targetPosition.x : null,
      ty: d.targetPosition ? d.targetPosition.y : null,
      tz: d.targetPosition ? d.targetPosition.z : null,
      driftCm: d.drift3dM !== null ? d.drift3dM * 100 : null,
      rollDeg: d.rollDeg ?? null,
      pitchDeg: d.pitchDeg ?? null,
      yawDeg: d.yawDeg,
      gyroXDps: d.gyroDps ? d.gyroDps.x : null,
      gyroYDps: d.gyroDps ? d.gyroDps.y : null,
      gyroZDps: d.gyroDps ? d.gyroDps.z : null,
      gyroNormDps: d.gyroDps
        ? Math.hypot(d.gyroDps.x, d.gyroDps.y, d.gyroDps.z)
        : null,
      accNormMps2: d.accNormMps2 ?? null,
      speedMps: d.velocity
        ? Math.hypot(d.velocity.x, d.velocity.y, d.velocity.z)
        : null,
      batteryV: d.batteryV,
      locHz: d.locHz,
      rcThrottle: d.rcPwm ? d.rcPwm.throttle : null,
    }));

    this.continuousHistory.push({
      tSec,
      minSepM: kpis.minSeparationM,
      rmsDriftCm: kpis.rmsDriftCm,
      drones: points,
    });
    if (this.continuousHistory.length > 300) {
      this.continuousHistory.shift();
    }
  }

  /**
   * Computes the live mean altitude of the active drone formation (preferring received target Z
   * for zero-wave-jitter mean height, falling back to actual odometry Z, then fallbackZ).
   */
  public computeMeanFormationZ(fallbackZ: number, ceilingHeight = 3.05): number {
    let targetSum = 0;
    let targetCount = 0;
    let odomSum = 0;
    let odomCount = 0;

    for (const id of this.orderedIds) {
      const d = this.drones.get(id);
      if (!d || d.selfHealingStatus === 'EVICTED') continue;
      if (d.hasTarget && Number.isFinite(d.targetPosition.z) && d.targetPosition.z > 0.08) {
        targetSum += d.targetPosition.z;
        targetCount += 1;
      }
      if (d.hasOdom && Number.isFinite(d.position.z) && d.position.z > 0.08) {
        odomSum += d.position.z;
        odomCount += 1;
      }
    }

    const rawMean =
      targetCount > 0
        ? targetSum / targetCount
        : odomCount > 0
          ? odomSum / odomCount
          : fallbackZ;

    return Math.max(0.12, Math.min(ceilingHeight - 0.15, rawMean));
  }

  public getTopicStatsSnapshot(nowMs: number): TopicRuntimeStats[] {
    const cutoff = nowMs - 1500;
    const out: TopicRuntimeStats[] = [];
    for (const entry of this.topics.values()) {
      while (entry.rxTimesMs.length > 0 && entry.rxTimesMs[0] < cutoff) {
        entry.rxTimesMs.shift();
      }
      let hz = 0;
      if (entry.rxTimesMs.length >= 2) {
        const spanSec =
          (entry.rxTimesMs[entry.rxTimesMs.length - 1] - entry.rxTimesMs[0]) *
          0.001;
        hz = spanSec > 0.04 ? (entry.rxTimesMs.length - 1) / spanSec : 0;
      }
      out.push({
        name: entry.name,
        type: entry.type,
        publishable: entry.publishable,
        isImage: entry.isImage,
        hz: Math.round(hz * 10) / 10,
        lastMessageMs: entry.lastMessageMs,
        lastPayload: entry.lastPayload,
      });
    }
    return out.sort((a, b) => a.name.localeCompare(b.name));
  }
}

export const telemetryBuffer = new HighRateTelemetryBuffer();
