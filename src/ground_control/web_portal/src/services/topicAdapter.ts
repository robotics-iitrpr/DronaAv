import {
  extractByFieldPath,
  extractNumberByPath,
  resolveTopicTemplate,
} from '../config/topicConfig';
import {
  enrichPreFlightSnapshot,
  VALIDATOR_TOPICS,
} from '../config/validatorConfig';
import { telemetryBuffer } from '../store/telemetryBuffer';
import type {
  FsmStage,
  SwarmSelfHealingSnapshot,
  TopicConfig,
  WsMessageEnvelope,
} from '../types/swarm';
import type { PreFlightStatusSnapshot } from '../types/validator';

export function quaternionToEulerDeg(
  qx: number,
  qy: number,
  qz: number,
  qw: number
): { rollDeg: number; pitchDeg: number; yawDeg: number } {
  const sinrCosp = 2 * (qw * qx + qy * qz);
  const cosrCosp = 1 - 2 * (qx * qx + qy * qy);
  const roll = Math.atan2(sinrCosp, cosrCosp);

  const sinp = 2 * (qw * qy - qz * qx);
  const pitch =
    Math.abs(sinp) >= 1 ? Math.sign(sinp) * (Math.PI * 0.5) : Math.asin(sinp);

  const sinyCosp = 2 * (qw * qz + qx * qy);
  const cosyCosp = 1 - 2 * (qy * qy + qz * qz);
  const yaw = Math.atan2(sinyCosp, cosyCosp);

  return {
    rollDeg: (roll * 180) / Math.PI,
    pitchDeg: (pitch * 180) / Math.PI,
    yawDeg: (yaw * 180) / Math.PI,
  };
}

export function quaternionToYawDeg(
  qx: number,
  qy: number,
  qz: number,
  qw: number
): number {
  return quaternionToEulerDeg(qx, qy, qz, qw).yawDeg;
}

export function normalizeFsmStage(rawText: string): FsmStage | null {
  const upper = rawText.trim().toUpperCase();
  if (!upper) return null;
  if (
    upper.includes('WAIT') &&
    !upper.includes('HOVER_WAIT') &&
    !upper.includes('FAULT')
  ) {
    return 'WAITING_ODOM';
  }
  if (
    upper.includes('IDLE') ||
    upper.includes('DISCOVER') ||
    upper.includes('RESET')
  ) {
    return 'WAITING_ODOM';
  }
  if (
    upper.includes('TAKEOFF') ||
    upper.includes('STAGE 1') ||
    upper.includes('ASCEND')
  ) {
    return 'TAKEOFF';
  }
  if (
    upper.includes('ALIGN') ||
    upper.includes('LEVEL_Z') ||
    upper.includes('RECONFIG_XY') ||
    upper.includes('CONVERG') ||
    upper.includes('SETTLE') ||
    upper.includes('STAGE 2') ||
    upper.includes('STAGE 3')
  ) {
    return 'ALIGN';
  }
  if (
    upper.includes('WAVE') ||
    upper.includes('FAULT_FLY_GRACE') ||
    upper.includes('FAULT_HOVER_WAIT') ||
    upper.includes('KILL_AND_CLEAR') ||
    upper.includes('DEGRADED_HOVER') ||
    upper.includes('ORBIT') ||
    upper.includes('ACTIVE') ||
    upper.includes('HOVER') ||
    upper.includes('FREEZE')
  ) {
    return 'WAVE';
  }
  if (
    upper.includes('LAND') ||
    upper.includes('COMPLETE') ||
    upper.includes('ESTOP') ||
    upper.includes('GLOBAL_FAILSAFE') ||
    upper.includes('DISARM')
  ) {
    return 'LAND';
  }
  return null;
}

type TopicRouteHandler = (msg: Record<string, unknown>, nowMs: number) => void;

export class ConfigurableTopicAdapter {
  private config: TopicConfig;
  private routes: Map<string, TopicRouteHandler[]> = new Map();
  private onFsmStageDetected?: (stage: FsmStage, rawText: string) => void;
  private onSwarmStateSnapshot?: (snap: SwarmSelfHealingSnapshot) => void;

  constructor(
    initialConfig: TopicConfig,
    onFsmStageDetected?: (stage: FsmStage, rawText: string) => void,
    onSwarmStateSnapshot?: (snap: SwarmSelfHealingSnapshot) => void
  ) {
    this.config = initialConfig;
    this.onFsmStageDetected = onFsmStageDetected;
    this.onSwarmStateSnapshot = onSwarmStateSnapshot;
    this.rebuildRoutes();
  }

  public updateConfig(nextConfig: TopicConfig): void {
    this.config = nextConfig;
    this.rebuildRoutes();
  }

  private addRoute(topic: string, fn: TopicRouteHandler): void {
    const clean = topic.trim();
    if (!clean) return;
    const list = this.routes.get(clean);
    if (list) {
      list.push(fn);
    } else {
      this.routes.set(clean, [fn]);
    }
  }

  public rebuildRoutes(): void {
    this.routes.clear();
    const { drones, telemetryTemplates: tpl, fieldPaths: fp } = this.config;

    drones.forEach((slot, idx) => {
      const odomTopic = resolveTopicTemplate(tpl.odometry, slot, idx);
      this.addRoute(odomTopic, (msg, nowMs) => {
        const px =
          extractNumberByPath(msg, fp.posX) ??
          extractNumberByPath(msg, 'pose.position.x');
        const py =
          extractNumberByPath(msg, fp.posY) ??
          extractNumberByPath(msg, 'pose.position.y');
        const pz =
          extractNumberByPath(msg, fp.posZ) ??
          extractNumberByPath(msg, 'pose.position.z');
        if (px === undefined || py === undefined || pz === undefined) return;

        const vx = extractNumberByPath(msg, fp.velX) ?? 0;
        const vy = extractNumberByPath(msg, fp.velY) ?? 0;
        const vz = extractNumberByPath(msg, fp.velZ) ?? 0;

        const qx =
          extractNumberByPath(msg, fp.quatX) ??
          extractNumberByPath(msg, 'pose.orientation.x');
        const qy =
          extractNumberByPath(msg, fp.quatY) ??
          extractNumberByPath(msg, 'pose.orientation.y');
        const qz =
          extractNumberByPath(msg, fp.quatZ) ??
          extractNumberByPath(msg, 'pose.orientation.z');
        const qw =
          extractNumberByPath(msg, fp.quatW) ??
          extractNumberByPath(msg, 'pose.orientation.w');

        const euler =
          qx !== undefined &&
          qy !== undefined &&
          qz !== undefined &&
          qw !== undefined
            ? quaternionToEulerDeg(qx, qy, qz, qw)
            : null;

        telemetryBuffer.updateOdometry(
          slot.id,
          { x: px, y: py, z: pz },
          { x: vx, y: vy, z: vz },
          euler ? euler.yawDeg : null,
          nowMs,
          euler ? euler.rollDeg : null,
          euler ? euler.pitchDeg : null
        );
      });

      const plannedPathTopic = resolveTopicTemplate(
        tpl.plannedPath ?? '/{ns}_trajectory_path',
        slot,
        idx
      );
      if (plannedPathTopic) {
        this.addRoute(plannedPathTopic, (msg) => {
          const poses = msg.poses;
          if (!Array.isArray(poses) || poses.length < 2) return;
          const pts: { x: number; y: number; z: number }[] = [];
          for (const item of poses) {
            const px = extractNumberByPath(item, 'pose.position.x');
            const py = extractNumberByPath(item, 'pose.position.y');
            const pz = extractNumberByPath(item, 'pose.position.z');
            if (px !== undefined && py !== undefined && pz !== undefined) {
              pts.push({ x: px, y: py, z: pz });
            }
          }
          if (pts.length >= 2) {
            telemetryBuffer.updatePlannedPath(slot.id, pts);
          }
        });
      }

      const targetTopic = resolveTopicTemplate(tpl.targetPose, slot, idx);
      this.addRoute(targetTopic, (msg, nowMs) => {
        const d = telemetryBuffer.drones.get(slot.id);
        if (d && d.selfHealingStatus === 'EVICTED') {
          return;
        }
        const tx =
          extractNumberByPath(msg, fp.targetX) ??
          extractNumberByPath(msg, 'pose.pose.position.x') ??
          extractNumberByPath(msg, 'pose.position.x');
        const ty =
          extractNumberByPath(msg, fp.targetY) ??
          extractNumberByPath(msg, 'pose.pose.position.y') ??
          extractNumberByPath(msg, 'pose.position.y');
        const tz =
          extractNumberByPath(msg, fp.targetZ) ??
          extractNumberByPath(msg, 'pose.pose.position.z') ??
          extractNumberByPath(msg, 'pose.position.z');
        if (tx === undefined || ty === undefined || tz === undefined) return;

        const qx =
          extractNumberByPath(msg, fp.targetQuatX) ??
          extractNumberByPath(msg, 'pose.pose.orientation.x');
        const qy =
          extractNumberByPath(msg, fp.targetQuatY) ??
          extractNumberByPath(msg, 'pose.pose.orientation.y');
        const qz =
          extractNumberByPath(msg, fp.targetQuatZ) ??
          extractNumberByPath(msg, 'pose.pose.orientation.z');
        const qw =
          extractNumberByPath(msg, fp.targetQuatW) ??
          extractNumberByPath(msg, 'pose.pose.orientation.w');
        const yawDeg =
          qx !== undefined &&
          qy !== undefined &&
          qz !== undefined &&
          qw !== undefined
            ? quaternionToYawDeg(qx, qy, qz, qw)
            : null;

        telemetryBuffer.updateTargetPose(
          slot.id,
          { x: tx, y: ty, z: tz },
          yawDeg,
          nowMs
        );
      });

      const cmdVelTopic = resolveTopicTemplate(tpl.cmdVel, slot, idx);
      this.addRoute(cmdVelTopic, (msg) => {
        const lx = extractNumberByPath(msg, fp.cmdLinearX) ?? 0;
        const ly = extractNumberByPath(msg, fp.cmdLinearY) ?? 0;
        const lz = extractNumberByPath(msg, fp.cmdLinearZ) ?? 0;
        const az = extractNumberByPath(msg, fp.cmdAngularZ) ?? 0;
        telemetryBuffer.updateCmdVel(slot.id, { x: lx, y: ly, z: lz }, az);
      });

      const rcTopic = resolveTopicTemplate(tpl.rcCommand, slot, idx);
      this.addRoute(rcTopic, (msg, nowMs) => {
        const arr = extractByFieldPath(msg, fp.rcArrayPath);
        if (Array.isArray(arr) && arr.length >= 4) {
          const roll = Number(arr[0]) || 1500;
          const pitch = Number(arr[1]) || 1500;
          const throttle = Number(arr[2]) || 1000;
          const yaw = Number(arr[3]) || 1500;
          telemetryBuffer.updateRcPwm(slot.id, { roll, pitch, throttle, yaw });
          if (arr.length >= 8) {
            const aux4 = Number(arr[7]) || 1000;
            telemetryBuffer.updateArmed(slot.id, aux4 >= 1400, nowMs);
          }
          return;
        }
        const roll = extractNumberByPath(msg, fp.rcRoll);
        const pitch = extractNumberByPath(msg, fp.rcPitch);
        const throttle = extractNumberByPath(msg, fp.rcThrottle);
        const yaw = extractNumberByPath(msg, fp.rcYaw);
        if (
          roll !== undefined &&
          pitch !== undefined &&
          throttle !== undefined &&
          yaw !== undefined
        ) {
          telemetryBuffer.updateRcPwm(slot.id, { roll, pitch, throttle, yaw });
        }
      });

      const batteryTopic = resolveTopicTemplate(tpl.battery, slot, idx);
      this.addRoute(batteryTopic, (msg) => {
        const voltage = extractNumberByPath(msg, fp.batteryVoltage);
        if (voltage !== undefined) {
          const normV = voltage > 15 ? voltage * 0.1 : voltage;
          telemetryBuffer.updateBattery(slot.id, normV);
        }
        const sensorYaw = extractNumberByPath(msg, fp.sensorYawDeg);
        if (sensorYaw !== undefined) {
          const d = telemetryBuffer.drones.get(slot.id);
          if (d) d.yawDeg = sensorYaw;
        }
      });

      const armedTopic = resolveTopicTemplate(tpl.armed, slot, idx);
      this.addRoute(armedTopic, (msg, nowMs) => {
        const raw = extractByFieldPath(msg, fp.armedBool);
        if (typeof raw === 'boolean') {
          telemetryBuffer.updateArmed(slot.id, raw, nowMs);
        } else if (typeof raw === 'number') {
          telemetryBuffer.updateArmed(slot.id, raw > 0, nowMs);
        }
      });

      // Route configured FC status template (e.g. /{ns}_fc_status) for hardware telemetry
      const fcTpl = this.config.validatorTopics?.fcStatusTemplate ?? '';
      const fcTopic = resolveTopicTemplate(fcTpl, slot, idx);
      this.addRoute(fcTopic, (msg, nowMs) => {
        const rawStr = extractByFieldPath(msg, 'data');
        if (typeof rawStr !== 'string' || !rawStr.trim().startsWith('{')) return;
        try {
          const parsed = JSON.parse(rawStr) as Record<string, unknown>;
          telemetryBuffer.fcStatusByDroneId.set(slot.id, {
            payload: parsed,
            rxMs: nowMs,
          });
          const d = telemetryBuffer.drones.get(slot.id);
          if (d) {
            if (typeof parsed.roll_deg === 'number') d.rollDeg = parsed.roll_deg;
            if (typeof parsed.pitch_deg === 'number') d.pitchDeg = parsed.pitch_deg;
            if (typeof parsed.yaw_deg === 'number') d.yawDeg = parsed.yaw_deg;
            if (typeof parsed.battery_v === 'number' && parsed.battery_v > 0.5) {
              telemetryBuffer.updateBattery(slot.id, parsed.battery_v);
            }
            if (typeof parsed.armed === 'boolean') {
              telemetryBuffer.updateArmed(slot.id, parsed.armed, nowMs);
            }
            if (Array.isArray(parsed.rc_channels) && parsed.rc_channels.length >= 4) {
              telemetryBuffer.updateRcPwm(slot.id, {
                roll: Number(parsed.rc_channels[0]) || 1500,
                pitch: Number(parsed.rc_channels[1]) || 1500,
                throttle: Number(parsed.rc_channels[2]) || 1000,
                yaw: Number(parsed.rc_channels[3]) || 1500,
              });
            }
          }
        } catch {
          // Ignore malformed JSON frames
        }
      });
    });

    const fsmTopic = resolveTopicTemplate(tpl.fsmState);
    this.addRoute(fsmTopic, (msg) => {
      const textVal = extractByFieldPath(msg, fp.fsmStateText);
      if (typeof textVal !== 'string' || !textVal.trim()) return;
      const trimmed = textVal.trim();
      if (trimmed.startsWith('{')) {
        try {
          const parsed = JSON.parse(trimmed) as SwarmSelfHealingSnapshot;
          if (parsed && typeof parsed.fsm_state === 'string') {
            telemetryBuffer.rawFsmState = parsed.fsm_state;
            telemetryBuffer.applySwarmSelfHealingSnapshot(parsed);
            if (this.onSwarmStateSnapshot) {
              this.onSwarmStateSnapshot(parsed);
            }
            const stage = normalizeFsmStage(parsed.fsm_state);
            if (stage && this.onFsmStageDetected) {
              this.onFsmStageDetected(stage, parsed.fsm_state);
            }
            return;
          }
        } catch {
          // Fall back to plain string handling if JSON parsing fails
        }
      }
      telemetryBuffer.swarmState = null;
      telemetryBuffer.rawFsmState = trimmed;
      const stage = normalizeFsmStage(trimmed);
      if (stage && this.onFsmStageDetected) {
        this.onFsmStageDetected(stage, trimmed);
      }
    });

    const originTopic = resolveTopicTemplate(tpl.originLocked);
    this.addRoute(originTopic, (msg) => {
      const val = extractByFieldPath(msg, 'data');
      if (typeof val === 'boolean') {
        telemetryBuffer.originTagLocked = val;
      }
    });

    const preflightStatusTopic = resolveTopicTemplate(
      this.config.validatorTopics?.preflightStatus ??
        VALIDATOR_TOPICS.preflightStatus
    );
    this.addRoute(preflightStatusTopic, (msg, nowMs) => {
      const rawStr = extractByFieldPath(msg, 'data');
      if (typeof rawStr !== 'string' || !rawStr.trim().startsWith('{')) return;
      try {
        const parsed = JSON.parse(rawStr) as PreFlightStatusSnapshot;
        if (parsed && parsed.schema_version === '2.0') {
          telemetryBuffer.preflightStatus = enrichPreFlightSnapshot(
            {
              ...parsed,
              source: 'live_ros',
              validator_node_online: true,
            },
            this.config.profileId
          );
          telemetryBuffer.lastPreflightMs = nowMs;
        }
      } catch {
        // Ignore malformed status packet
      }
    });

    const arucoDiagTopic = resolveTopicTemplate(
      this.config.validatorTopics?.arucoDiagnostics ??
        VALIDATOR_TOPICS.arucoDiagnostics
    );
    this.addRoute(arucoDiagTopic, (msg, nowMs) => {
      const rawStr = extractByFieldPath(msg, 'data');
      if (typeof rawStr !== 'string' || !rawStr.trim().startsWith('{')) return;
      try {
        const parsed = JSON.parse(rawStr) as Record<string, unknown>;
        telemetryBuffer.arucoDiagnostics = parsed;
        telemetryBuffer.lastArucoDiagMs = nowMs;
        if (typeof parsed.origin_locked === 'boolean') {
          telemetryBuffer.originTagLocked = parsed.origin_locked;
        }
      } catch {
        // Ignore malformed diagnostics JSON
      }
    });
  }

  public ingestEnvelope(
    envelope: WsMessageEnvelope,
    nowMs: number,
    inspectorPaused = false
  ): void {
    telemetryBuffer.recordRawTopicMessage(
      envelope.topic,
      envelope.type,
      envelope.msg,
      nowMs,
      inspectorPaused
    );
    const handlers = this.routes.get(envelope.topic);
    if (!handlers) return;
    for (const fn of handlers) {
      fn(envelope.msg, nowMs);
    }
  }
}
