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
          const aux4 = arr.length >= 8 ? Number(arr[7]) || 1000 : undefined;
          telemetryBuffer.updateRcPwm(slot.id, { roll, pitch, throttle, yaw, aux4 });
          if (aux4 !== undefined) {
            telemetryBuffer.updateArmed(slot.id, aux4 >= 1400, nowMs);
          }
          return;
        }
        const roll = extractNumberByPath(msg, fp.rcRoll);
        const pitch = extractNumberByPath(msg, fp.rcPitch);
        const throttle = extractNumberByPath(msg, fp.rcThrottle);
        const yaw = extractNumberByPath(msg, fp.rcYaw);
        const aux4 = extractNumberByPath(msg, 'rc_aux4');
        if (
          roll !== undefined &&
          pitch !== undefined &&
          throttle !== undefined &&
          yaw !== undefined
        ) {
          telemetryBuffer.updateRcPwm(slot.id, { roll, pitch, throttle, yaw, aux4 });
        }
      });

      const batteryTopic = resolveTopicTemplate(tpl.battery, slot, idx);
      this.addRoute(batteryTopic, (msg, nowMs) => {
        const voltage = extractNumberByPath(msg, fp.batteryVoltage);
        if (voltage !== undefined) {
          const normV = voltage > 15 ? voltage * 0.1 : voltage;
          telemetryBuffer.updateBattery(slot.id, normV);
        }
        const bWarn = extractNumberByPath(msg, 'battery_warning');
        const cMa = extractNumberByPath(msg, 'current_ma');
        const mDrawn = extractNumberByPath(msg, 'mah_drawn');
        if (bWarn !== undefined || cMa !== undefined || mDrawn !== undefined) {
          telemetryBuffer.updateFcBatteryTelemetry(
            slot.id,
            bWarn ?? null,
            cMa ?? null,
            mDrawn ?? null,
            nowMs
          );
        }
        const d = telemetryBuffer.drones.get(slot.id);
        if (!d) return;
        const sensorYaw = extractNumberByPath(msg, fp.sensorYawDeg);
        if (sensorYaw !== undefined) d.yawDeg = sensorYaw;
        const rDeg = extractNumberByPath(msg, 'roll');
        const pDeg = extractNumberByPath(msg, 'pitch');
        if (rDeg !== undefined) d.rollDeg = rDeg;
        if (pDeg !== undefined) d.pitchDeg = pDeg;
        // Extract MagisV2 SensorMsg gyro (16.4 LSB/dps) & acc (512 LSB/g) when present
        const gx = extractNumberByPath(msg, 'gyro_x');
        const gy = extractNumberByPath(msg, 'gyro_y');
        const gz = extractNumberByPath(msg, 'gyro_z');
        if (gx !== undefined && gy !== undefined && gz !== undefined) {
          const isMagis = this.config.profileId === 'hardware_pluto';
          const scaleG = isMagis ? 1.0 / 16.4 : 1.0;
          d.gyroDps = {
            x: Number((gx * scaleG).toFixed(2)),
            y: Number((gy * scaleG).toFixed(2)),
            z: Number((gz * scaleG).toFixed(2)),
          };
        }
        const ax = extractNumberByPath(msg, 'acc_x');
        const ay = extractNumberByPath(msg, 'acc_y');
        const az = extractNumberByPath(msg, 'acc_z');
        if (ax !== undefined && ay !== undefined && az !== undefined) {
          const isMagis = this.config.profileId === 'hardware_pluto';
          const normRaw = Math.hypot(ax, ay, az);
          d.accNormMps2 = Number(
            (isMagis ? (normRaw / 512.0) * 9.80665 : normRaw).toFixed(2)
          );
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
            // Extract live Gyro (dps), Accel norm (m/s^2), and deep MagisV2 FC status
            if (
              typeof parsed.gyro_x === 'number' &&
              typeof parsed.gyro_y === 'number' &&
              typeof parsed.gyro_z === 'number'
            ) {
              const isMagis = this.config.profileId === 'hardware_pluto';
              const gDiv = isMagis ? 16.4 : 1.0;
              d.gyroDps = {
                x: Number((parsed.gyro_x / gDiv).toFixed(2)),
                y: Number((parsed.gyro_y / gDiv).toFixed(2)),
                z: Number((parsed.gyro_z / gDiv).toFixed(2)),
              };
            }
            if (
              typeof parsed.acc_x === 'number' &&
              typeof parsed.acc_y === 'number' &&
              typeof parsed.acc_z === 'number'
            ) {
              const isMagis = this.config.profileId === 'hardware_pluto';
              const nRaw = Math.hypot(parsed.acc_x, parsed.acc_y, parsed.acc_z);
              d.accNormMps2 = Number(
                (isMagis ? (nRaw / 512.0) * 9.80665 : nRaw).toFixed(2)
              );
            }
            const rawMotors = Array.isArray(parsed.msp_motor)
              ? parsed.msp_motor
              : Array.isArray(parsed.motors)
                ? parsed.motors
                : [];
            const motors4 =
              rawMotors.length >= 8
                ? [
                    Number(rawMotors[4]) || 1000,
                    Number(rawMotors[5]) || 1000,
                    Number(rawMotors[6]) || 1000,
                    Number(rawMotors[7]) || 1000,
                  ]
                : rawMotors.slice(0, 4).map((v) => Number(v) || 1000);
            d.fcDiag = {
              ipAddress: typeof parsed.ip_address === 'string' ? parsed.ip_address : null,
              uid: typeof parsed.uid === 'string' ? parsed.uid : null,
              variant: typeof parsed.variant === 'string' ? parsed.variant : null,
              buildDate: typeof parsed.build_date === 'string' ? parsed.build_date : null,
              cycleTimeUs: typeof parsed.cycle_time_us === 'number' ? parsed.cycle_time_us : null,
              i2cErrors: typeof parsed.i2c_errors === 'number' ? parsed.i2c_errors : null,
              trimRoll: typeof parsed.trim_roll === 'number' ? parsed.trim_roll : null,
              trimPitch: typeof parsed.trim_pitch === 'number' ? parsed.trim_pitch : null,
              socPct:
                typeof parsed.battery_soc_pct === 'number'
                  ? parsed.battery_soc_pct
                  : typeof parsed.battery_soc === 'number'
                    ? parsed.battery_soc
                    : null,
              currentMa: typeof parsed.current_ma === 'number' ? parsed.current_ma : null,
              mahDrawn: typeof parsed.mah_drawn === 'number' ? parsed.mah_drawn : null,
              mahRemaining:
                typeof parsed.mah_remaining === 'number' ? parsed.mah_remaining : null,
              batteryWarning:
                typeof parsed.battery_warning === 'number' ? parsed.battery_warning : null,
              activeModes: Array.isArray(parsed.active_modes)
                ? parsed.active_modes.map((m) => String(m))
                : [],
              motorsPwm: motors4,
            };
            telemetryBuffer.updateFcBatteryTelemetry(
              slot.id,
              d.fcDiag.batteryWarning,
              d.fcDiag.currentMa,
              d.fcDiag.mahDrawn,
              nowMs
            );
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
