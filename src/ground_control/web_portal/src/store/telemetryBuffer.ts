import {
  SAFETY_THRESHOLDS,
  TRAIL_HISTORY_POINTS,
  Z_WAVEFORM_HISTORY_POINTS,
} from '../config/constants';
import type {
  DroneSlotConfig,
  RcPwmReadout,
  TopicRuntimeStats,
  Vec3,
  WsTopicEntry,
} from '../types/swarm';

export interface ZWaveformPoint {
  tSec: number;
  zActual: number;
  zTarget: number;
}

export interface MutableDroneTelemetry {
  id: string;
  namespace: string;
  label: string;
  arucoId: number;
  color: string;
  armed: boolean;
  armedSinceMs: number | null;
  position: Vec3;
  velocity: Vec3;
  yawDeg: number;
  targetPosition: Vec3;
  targetYawDeg: number;
  cmdVel: Vec3;
  cmdYawRate: number;
  rcPwm: RcPwmReadout | null;
  hasCmdFeedback: boolean;
  batteryV: number;
  lastOdomMs: number;
  rxTimestampsMs: number[];
  totalHealthSamples: number;
  validHealthSamples: number;
  trailRing: Float32Array;
  trailHead: number;
  trailCount: number;
  zHistory: ZWaveformPoint[];
  lastZSampleMs: number;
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

class HighRateTelemetryBuffer {
  public drones: Map<string, MutableDroneTelemetry> = new Map();
  public orderedIds: string[] = [];
  public topics: Map<string, MutableTopicEntry> = new Map();
  public originTagLocked = true;
  public rawFsmState = 'WAVE';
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
        this.drones.set(slot.id, {
          id: slot.id,
          namespace: slot.namespace,
          label: slot.label,
          arucoId: slot.arucoId,
          color: slot.color,
          armed: false,
          armedSinceMs: null,
          position: { x: 0, y: 0, z: 0 },
          velocity: { x: 0, y: 0, z: 0 },
          yawDeg: 0,
          targetPosition: { x: 0, y: 0, z: 0 },
          targetYawDeg: 0,
          cmdVel: { x: 0, y: 0, z: 0 },
          cmdYawRate: 0,
          rcPwm: null,
          hasCmdFeedback: false,
          batteryV: SAFETY_THRESHOLDS.batteryFullV - 0.12,
          lastOdomMs: 0,
          rxTimestampsMs: [],
          totalHealthSamples: 0,
          validHealthSamples: 0,
          trailRing: new Float32Array(TRAIL_HISTORY_POINTS * 3),
          trailHead: 0,
          trailCount: 0,
          zHistory: [],
          lastZSampleMs: 0,
        });
      }
    }

    for (const oldId of Array.from(this.drones.keys())) {
      if (!seen.has(oldId)) {
        this.drones.delete(oldId);
      }
    }

    this.orderedIds = nextIds;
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
    nowMs: number
  ): void {
    const d = this.drones.get(droneId);
    if (!d) return;

    d.position.x = pos.x;
    d.position.y = pos.y;
    d.position.z = pos.z;
    if (vel) {
      d.velocity.x = vel.x;
      d.velocity.y = vel.y;
      d.velocity.z = vel.z;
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

    // Push into trail ring buffer if moved > 4mm or every ~33ms
    const writeIdx = d.trailHead * 3;
    d.trailRing[writeIdx] = pos.x;
    d.trailRing[writeIdx + 1] = pos.y;
    d.trailRing[writeIdx + 2] = pos.z;
    d.trailHead = (d.trailHead + 1) % TRAIL_HISTORY_POINTS;
    if (d.trailCount < TRAIL_HISTORY_POINTS) {
      d.trailCount += 1;
    }

    // Sample Z(t) waveform at ~20 Hz (50ms)
    if (nowMs - d.lastZSampleMs >= 48) {
      d.lastZSampleMs = nowMs;
      const tSec = (nowMs - this.startEpochMs) * 0.001;
      d.zHistory.push({
        tSec,
        zActual: pos.z,
        zTarget: d.targetPosition.z,
      });
      if (d.zHistory.length > Z_WAVEFORM_HISTORY_POINTS) {
        d.zHistory.shift();
      }
    }
  }

  public updateTargetPose(
    droneId: string,
    targetPos: Vec3,
    targetYawDeg: number | null
  ): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    d.targetPosition.x = targetPos.x;
    d.targetPosition.y = targetPos.y;
    d.targetPosition.z = targetPos.z;
    if (targetYawDeg !== null && Number.isFinite(targetYawDeg)) {
      d.targetYawDeg = targetYawDeg;
    }
  }

  public updateCmdVel(droneId: string, linear: Vec3, yawRate: number): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    d.cmdVel.x = linear.x;
    d.cmdVel.y = linear.y;
    d.cmdVel.z = linear.z;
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
    d.batteryV = voltage;
  }

  public updateArmed(droneId: string, armed: boolean, nowMs: number): void {
    const d = this.drones.get(droneId);
    if (!d) return;
    if (armed && !d.armed) {
      d.armedSinceMs = nowMs;
    } else if (!armed) {
      d.armedSinceMs = null;
    }
    d.armed = armed;
  }

  public setAllArmed(armed: boolean, nowMs: number): void {
    for (const d of this.drones.values()) {
      if (armed && !d.armed) {
        d.armedSinceMs = nowMs;
      } else if (!armed) {
        d.armedSinceMs = null;
      }
      d.armed = armed;
    }
  }

  public readOrderedTrail(droneId: string): Vec3[] {
    const d = this.drones.get(droneId);
    if (!d || d.trailCount === 0) return [];
    const pts: Vec3[] = new Array<Vec3>(d.trailCount);
    const start =
      d.trailCount < TRAIL_HISTORY_POINTS ? 0 : d.trailHead;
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

  public clearTrailsAndHistory(): void {
    this.startEpochMs = performance.now();
    for (const d of this.drones.values()) {
      d.trailHead = 0;
      d.trailCount = 0;
      d.zHistory = [];
      d.lastZSampleMs = 0;
    }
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
