import { SAFETY_THRESHOLDS } from '../config/constants';
import { resolveTopicTemplate } from '../config/topicConfig';
import type {
  CommandActionKey,
  FormationParams,
  FsmStage,
  SwarmTaskMode,
  TopicConfig,
  Vec3,
  WsMessageEnvelope,
  WsTopicEntry,
} from '../types/swarm';

function yawDegToQuat(yawDeg: number): {
  x: number;
  y: number;
  z: number;
  w: number;
} {
  const half = (yawDeg * Math.PI) / 360;
  return {
    x: 0,
    y: 0,
    z: Math.sin(half),
    w: Math.cos(half),
  };
}

interface SimDroneInternal {
  pos: Vec3;
  vel: Vec3;
  yawDeg: number;
  armed: boolean;
  batteryV: number;
}

export interface MockFaultState {
  driftSpikeUntilMs: number;
  proximityBreachUntilMs: number;
  locLossUntilMs: number;
  locLossDroneIndex: number;
}

export class MockSwarmSimulator {
  private timer: number | null = null;
  private config: TopicConfig;
  private mode: SwarmTaskMode = 'line_wave';
  private params: FormationParams;
  private fsmStage: FsmStage = 'WAVE';
  private stageElapsedSec = 0;
  private wavePhaseRad = 0;
  private orbitPhaseRad = 0;
  private frozen = false;
  private completedCycles = 1;
  private drones: SimDroneInternal[] = [];
  private lastTickMs = performance.now();
  private rxCounter = 0;

  public faults: MockFaultState = {
    driftSpikeUntilMs: 0,
    proximityBreachUntilMs: 0,
    locLossUntilMs: 0,
    locLossDroneIndex: 3,
  };

  private onTopics: (topics: WsTopicEntry[]) => void;
  private onMessage: (env: WsMessageEnvelope) => void;
  private onRate: (hz: number) => void;
  private onCycleState: (
    stage: FsmStage,
    cycleCurrent: number,
    frozen: boolean
  ) => void;

  constructor(
    config: TopicConfig,
    params: FormationParams,
    initialMode: SwarmTaskMode,
    callbacks: {
      onTopics: (topics: WsTopicEntry[]) => void;
      onMessage: (env: WsMessageEnvelope) => void;
      onRate: (hz: number) => void;
      onCycleState: (
        stage: FsmStage,
        cycleCurrent: number,
        frozen: boolean
      ) => void;
    }
  ) {
    this.config = config;
    this.params = { ...params };
    this.mode = initialMode;
    this.onTopics = callbacks.onTopics;
    this.onMessage = callbacks.onMessage;
    this.onRate = callbacks.onRate;
    this.onCycleState = callbacks.onCycleState;
    this.rebuildFleet(true);
  }

  public start(): void {
    if (this.timer !== null) return;
    this.lastTickMs = performance.now();
    this.emitTopicDirectory();
    this.timer = window.setInterval(() => {
      this.stepSimulation();
    }, 33); // ~30 Hz
  }

  public stop(): void {
    if (this.timer !== null) {
      window.clearInterval(this.timer);
      this.timer = null;
    }
    this.onRate(0);
  }

  public isRunning(): boolean {
    return this.timer !== null;
  }

  public setMode(mode: SwarmTaskMode): void {
    this.mode = mode;
    this.wavePhaseRad = 0;
    this.orbitPhaseRad = 0;
    this.completedCycles = 1;
    this.snapPositionsNearFormation();
  }

  /**
   * Full deterministic reset for Stop -> Flush -> Restart transitions:
   * stops interval, clears injected faults, resets phase/cycle/FSM, and rebuilds clean initial poses.
   */
  public resetForCleanRestart(
    mode: SwarmTaskMode,
    config: TopicConfig,
    params: FormationParams
  ): void {
    this.stop();
    this.mode = mode;
    this.config = config;
    this.params = { ...params };
    this.fsmStage = 'WAVE';
    this.stageElapsedSec = 0;
    this.wavePhaseRad = 0;
    this.orbitPhaseRad = 0;
    this.frozen = false;
    this.completedCycles = 1;
    this.rxCounter = 0;
    this.faults.driftSpikeUntilMs = 0;
    this.faults.proximityBreachUntilMs = 0;
    this.faults.locLossUntilMs = 0;
    this.faults.locLossDroneIndex = Math.max(0, config.drones.length - 1);
    this.rebuildFleet(true);
  }

  public updateConfigAndParams(
    config: TopicConfig,
    params: FormationParams,
    snapPositions = false
  ): void {
    const countChanged = config.drones.length !== this.drones.length;
    this.config = config;
    this.params = { ...params };
    if (countChanged) {
      this.rebuildFleet(true);
    } else if (snapPositions) {
      this.snapPositionsNearFormation();
    }
    if (this.isRunning()) {
      this.emitTopicDirectory();
    }
  }

  private computeIdealWaypoint(index: number, count: number): {
    pos: Vec3;
    yawDeg: number;
  } {
    const n = Math.max(1, count);
    if (this.mode === 'line_wave') {
      const coord = (index - (n - 1) * 0.5) * this.params.lineSpacing;
      const z =
        this.params.zBase +
        this.params.amplitude *
          Math.sin(this.wavePhaseRad - (2 * Math.PI * index) / n);
      return {
        pos:
          this.params.lineAxis === 'Y'
            ? { x: 0, y: coord, z }
            : { x: coord, y: 0, z },
        yawDeg: 0,
      };
    }

    const theta = (2 * Math.PI * index) / n + this.orbitPhaseRad;
    const x = this.params.circleRadius * Math.cos(theta);
    const y = this.params.circleRadius * Math.sin(theta);
    const z =
      this.params.zBase +
      this.params.amplitude *
        Math.sin(this.wavePhaseRad + (2 * Math.PI * index) / n);
    // Tangent heading along CCW orbit
    const yawDeg = (((theta + Math.PI * 0.5) * 180) / Math.PI) % 360;
    return { pos: { x, y, z }, yawDeg };
  }

  private rebuildFleet(airborneReady: boolean): void {
    const n = this.config.drones.length;
    this.drones = this.config.drones.map((_, i) => {
      const ideal = this.computeIdealWaypoint(i, n);
      return {
        pos: airborneReady
          ? { ...ideal.pos }
          : { x: ideal.pos.x * 0.7, y: ideal.pos.y * 0.7, z: 0.04 },
        vel: { x: 0, y: 0, z: 0 },
        yawDeg: ideal.yawDeg,
        armed: airborneReady,
        batteryV: SAFETY_THRESHOLDS.batteryFullV - 0.09 - i * 0.03,
      };
    });
    this.faults.locLossDroneIndex = Math.max(0, n - 1);
  }

  private snapPositionsNearFormation(): void {
    const n = this.drones.length;
    for (let i = 0; i < n; i += 1) {
      const ideal = this.computeIdealWaypoint(i, n);
      if (this.fsmStage === 'WAVE' || this.fsmStage === 'ALIGN') {
        this.drones[i].pos = { ...ideal.pos };
        this.drones[i].yawDeg = ideal.yawDeg;
      }
    }
  }

  public emitTopicDirectory(): void {
    const entries: WsTopicEntry[] = [
      {
        name: '/overhead_camera/aruco_debug',
        type: 'sensor_msgs/msg/Image',
        publishable: false,
        is_image: true,
      },
      {
        name: '/overhead_camera/image_raw',
        type: 'sensor_msgs/msg/Image',
        publishable: false,
        is_image: true,
      },
      {
        name: resolveTopicTemplate(this.config.telemetryTemplates.fsmState),
        type: 'std_msgs/msg/String',
        publishable: false,
      },
    ];

    const seen = new Set<string>(entries.map((e) => e.name));
    const pushUnique = (entry: WsTopicEntry) => {
      if (!entry.name || seen.has(entry.name)) return;
      seen.add(entry.name);
      entries.push(entry);
    };

    this.config.drones.forEach((slot, idx) => {
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.odometry, slot, idx),
        type: 'nav_msgs/msg/Odometry',
        publishable: false,
      });
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.targetPose, slot, idx),
        type: 'geometry_msgs/msg/PoseStamped',
        publishable: false,
      });
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.cmdVel, slot, idx),
        type: 'geometry_msgs/msg/Twist',
        publishable: false,
      });
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.rcCommand, slot, idx),
        type: 'std_msgs/msg/Int32MultiArray',
        publishable: false,
      });
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.battery, slot, idx),
        type: 'std_msgs/msg/Float32',
        publishable: false,
      });
      pushUnique({
        name: resolveTopicTemplate(this.config.telemetryTemplates.armed, slot, idx),
        type: 'std_msgs/msg/Bool',
        publishable: true,
      });
    });

    for (const cmd of Object.values(this.config.commands)) {
      if (cmd.transport === 'topic') {
        if (cmd.targetTemplate.includes('{')) {
          this.config.drones.forEach((slot, idx) => {
            pushUnique({
              name: resolveTopicTemplate(cmd.targetTemplate, slot, idx),
              type: cmd.interfaceType,
              publishable: true,
            });
          });
        } else {
          pushUnique({
            name: cmd.targetTemplate,
            type: cmd.interfaceType,
            publishable: true,
          });
        }
      }
    }

    this.onTopics(entries);
  }

  public executeMockCommand(
    action: CommandActionKey,
    droneIndex?: number
  ): { ok: boolean; detail: string } {
    switch (action) {
      case 'arm':
        this.drones.forEach((d) => {
          d.armed = true;
        });
        if (this.fsmStage === 'LAND') {
          this.fsmStage = 'WAITING_ODOM';
          this.stageElapsedSec = 0;
        }
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return { ok: true, detail: 'All mock drones ARMED (AUX4=1500)' };

      case 'disarm':
        this.drones.forEach((d) => {
          d.armed = false;
          d.pos.z = 0.04;
          d.vel = { x: 0, y: 0, z: 0 };
        });
        this.frozen = false;
        this.fsmStage = 'WAITING_ODOM';
        this.stageElapsedSec = 0;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return { ok: true, detail: 'All mock drones DISARMED on ground' };

      case 'takeoff':
        this.drones.forEach((d) => {
          d.armed = true;
        });
        this.frozen = false;
        this.fsmStage = 'TAKEOFF';
        this.stageElapsedSec = 0;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return { ok: true, detail: 'Transitioned FSM -> TAKEOFF' };

      case 'align':
        this.drones.forEach((d) => {
          d.armed = true;
        });
        this.frozen = false;
        this.fsmStage = 'ALIGN';
        this.stageElapsedSec = 0;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return { ok: true, detail: 'Transitioned FSM -> ALIGN formation slots' };

      case 'start_wave':
        this.drones.forEach((d) => {
          d.armed = true;
        });
        this.frozen = false;
        this.fsmStage = 'WAVE';
        this.stageElapsedSec = 0;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return {
          ok: true,
          detail: `Started ${this.mode === 'line_wave' ? 'Line Wave' : 'Circular Wave'} progression`,
        };

      case 'hover_freeze':
        this.frozen = !this.frozen;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return {
          ok: true,
          detail: this.frozen
            ? 'Phase progression FROZEN — drones holding current 3D setpoints'
            : 'Phase progression RESUMED smoothly',
        };

      case 'land':
        this.frozen = false;
        this.fsmStage = 'LAND';
        this.stageElapsedSec = 0;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return { ok: true, detail: 'Smooth minimum-jerk descent initiated (LAND)' };

      case 'per_drone_disarm': {
        const idx =
          typeof droneIndex === 'number' &&
          droneIndex >= 0 &&
          droneIndex < this.drones.length
            ? droneIndex
            : 0;
        this.drones[idx].armed = false;
        this.drones[idx].pos.z = 0.03;
        this.drones[idx].vel = { x: 0, y: 0, z: 0 };
        const ns = this.config.drones[idx]?.namespace ?? `Drone ${idx + 1}`;
        return { ok: true, detail: `Disarmed ${ns} (motor kill AUX4=1000)` };
      }

      case 'estop':
        this.drones.forEach((d) => {
          d.armed = false;
          d.pos.z = 0.03;
          d.vel = { x: 0, y: 0, z: 0 };
        });
        this.frozen = false;
        this.fsmStage = 'LAND';
        this.stageElapsedSec = 99;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
        return {
          ok: true,
          detail: 'REMOTE E-STOP EXECUTED — Immediate motor kill across all drones',
        };
    }
  }

  public injectDriftSpike(): string {
    const now = performance.now();
    this.faults.driftSpikeUntilMs = now + 5500;
    const targetNs =
      this.config.drones[Math.min(1, this.config.drones.length - 1)]?.namespace ??
      'Drone 2';
    return `Injected 24 cm wind/sag drift spike on ${targetNs} (5.5s)`;
  }

  public triggerProximityBreach(): string {
    const now = performance.now();
    this.faults.proximityBreachUntilMs = now + 5500;
    const a = this.config.drones[0]?.namespace ?? 'Drone 1';
    const b =
      this.config.drones[Math.min(1, this.config.drones.length - 1)]?.namespace ??
      'Drone 2';
    return `Triggered proximity breach (${a} <-> ${b} < ${this.params.dSafe.toFixed(2)} m) for 5.5s`;
  }

  public simulateLocLoss(): string {
    const now = performance.now();
    const idx = Math.max(0, this.config.drones.length - 1);
    this.faults.locLossDroneIndex = idx;
    this.faults.locLossUntilMs = now + 5000;
    const ns = this.config.drones[idx]?.namespace ?? `Drone ${idx + 1}`;
    return `Suppressed ArUco odometry on ${ns} for 5.0s (>250 ms LOC LOST test)`;
  }

  private stepSimulation(): void {
    const now = performance.now();
    const dt = Math.min(0.08, Math.max(0.005, (now - this.lastTickMs) * 0.001));
    this.lastTickMs = now;
    this.stageElapsedSec += dt;

    // Automatic stage progression for Takeoff -> Align -> Wave
    if (this.fsmStage === 'TAKEOFF' && this.stageElapsedSec >= 2.6) {
      this.fsmStage = 'ALIGN';
      this.stageElapsedSec = 0;
      this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
    } else if (this.fsmStage === 'ALIGN' && this.stageElapsedSec >= 2.4) {
      this.fsmStage = 'WAVE';
      this.stageElapsedSec = 0;
      this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
    } else if (this.fsmStage === 'LAND' && this.stageElapsedSec >= 2.8) {
      const anyArmed = this.drones.some((d) => d.armed);
      if (anyArmed) {
        this.drones.forEach((d) => {
          d.armed = false;
        });
      }
    }

    if (this.fsmStage === 'WAVE' && !this.frozen) {
      const omegaW =
        this.params.tWave > 0.1 ? (2 * Math.PI) / this.params.tWave : 1.0;
      this.wavePhaseRad += omegaW * dt;
      if (this.mode === 'circle_wave') {
        const omegaR =
          this.params.tRot > 0.1 ? (2 * Math.PI) / this.params.tRot : 0.4;
        this.orbitPhaseRad += omegaR * dt;
      }
      const nextCycle = Math.min(
        this.params.totalCycles,
        Math.floor(this.wavePhaseRad / (2 * Math.PI)) + 1
      );
      if (nextCycle !== this.completedCycles) {
        this.completedCycles = nextCycle;
        this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
      }
    }

    const n = this.drones.length;
    const driftActive = now < this.faults.driftSpikeUntilMs;
    const proxActive = now < this.faults.proximityBreachUntilMs;
    const locLossActive = now < this.faults.locLossUntilMs;

    let msgCountThisTick = 1;
    const modePrefix = this.mode === 'line_wave' ? 'LINE' : 'CIRCULAR';
    const rawStageLabel =
      this.fsmStage === 'WAVE'
        ? `${modePrefix}_WAVE`
        : this.fsmStage === 'ALIGN'
          ? `ALIGN_${modePrefix === 'LINE' ? 'LINE' : 'CIRCLE'}`
          : `${modePrefix}_${this.fsmStage}`;
    this.onMessage({
      op: 'message',
      topic: resolveTopicTemplate(this.config.telemetryTemplates.fsmState),
      type: 'std_msgs/msg/String',
      msg: { data: this.frozen ? `${rawStageLabel}_FROZEN` : rawStageLabel },
    });

    for (let i = 0; i < n; i += 1) {
      const slot = this.config.drones[i];
      const sim = this.drones[i];
      if (!slot || !sim) continue;

      const ideal = this.computeIdealWaypoint(i, n);
      let target: Vec3 = { ...ideal.pos };

      if (this.fsmStage === 'WAITING_ODOM') {
        target = { x: sim.pos.x, y: sim.pos.y, z: 0.04 };
      } else if (this.fsmStage === 'TAKEOFF') {
        const alpha = Math.min(1, this.stageElapsedSec / 2.6);
        target = {
          x: ideal.pos.x * 0.85,
          y: ideal.pos.y * 0.85,
          z: 0.05 + alpha * (this.params.zBase - 0.05),
        };
      } else if (this.fsmStage === 'ALIGN') {
        target = { x: ideal.pos.x, y: ideal.pos.y, z: this.params.zBase };
      } else if (this.fsmStage === 'LAND') {
        const alpha = Math.min(1, this.stageElapsedSec / 2.6);
        target = {
          x: sim.pos.x,
          y: sim.pos.y,
          z: Math.max(0.03, (1 - alpha) * this.params.zBase),
        };
      }

      if (!sim.armed) {
        sim.pos.z = Math.max(0.03, sim.pos.z - 1.2 * dt);
        sim.vel = { x: 0, y: 0, z: 0 };
      } else {
        // Subtle natural tracking micro-jitter (~1.4 cm) + optional injected faults
        const phaseSeed = now * 0.0028 + i * 1.7;
        let disturbX = 0.009 * Math.sin(phaseSeed);
        let disturbY = 0.009 * Math.cos(phaseSeed * 1.13);
        let disturbZ = -0.008 + 0.007 * Math.sin(phaseSeed * 0.9);

        const driftDroneIdx = Math.min(1, n - 1);
        if (driftActive && i === driftDroneIdx) {
          disturbX += 0.15;
          disturbY += 0.08;
          disturbZ -= 0.18; // realistic 24.7 cm 3D drift spike
        }

        let trackedGoal = {
          x: target.x + disturbX,
          y: target.y + disturbY,
          z: Math.max(0.03, target.z + disturbZ),
        };

        if (proxActive && n >= 2 && (i === 0 || i === 1)) {
          const d0 = this.computeIdealWaypoint(0, n).pos;
          const d1 = this.computeIdealWaypoint(1, n).pos;
          const mid = {
            x: (d0.x + d1.x) * 0.5,
            y: (d0.y + d1.y) * 0.5,
            z: (d0.z + d1.z) * 0.5,
          };
          const sign = i === 0 ? -1 : 1;
          // Place drones 0.24 m apart (< 0.40 m d_safe)
          trackedGoal = {
            x: mid.x + sign * 0.085,
            y: mid.y + sign * 0.085,
            z: mid.z,
          };
        }

        const kp = 6.8;
        const vx = Math.max(-1.6, Math.min(1.6, (trackedGoal.x - sim.pos.x) * kp));
        const vy = Math.max(-1.6, Math.min(1.6, (trackedGoal.y - sim.pos.y) * kp));
        const vz = Math.max(-1.2, Math.min(1.2, (trackedGoal.z - sim.pos.z) * kp));
        sim.vel = { x: vx, y: vy, z: vz };
        sim.pos = {
          x: sim.pos.x + vx * dt,
          y: sim.pos.y + vy * dt,
          z: Math.max(0.03, sim.pos.z + vz * dt),
        };
        sim.yawDeg = ideal.yawDeg;
        sim.batteryV = Math.max(
          SAFETY_THRESHOLDS.batteryMinV + 0.15,
          sim.batteryV - 0.0007 * dt
        );
      }

      const targetQuat = yawDegToQuat(ideal.yawDeg);
      const actualQuat = yawDegToQuat(sim.yawDeg);

      // Publish target pose
      this.onMessage({
        op: 'message',
        topic: resolveTopicTemplate(this.config.telemetryTemplates.targetPose, slot, i),
        type: 'geometry_msgs/msg/PoseStamped',
        msg: {
          pose: {
            position: { x: target.x, y: target.y, z: target.z },
            orientation: targetQuat,
          },
        },
      });
      msgCountThisTick += 1;

      // Publish odometry UNLESS localization loss is active for this drone
      const suppressOdom = locLossActive && i === this.faults.locLossDroneIndex;
      if (!suppressOdom) {
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(this.config.telemetryTemplates.odometry, slot, i),
          type: 'nav_msgs/msg/Odometry',
          msg: {
            pose: {
              pose: {
                position: { x: sim.pos.x, y: sim.pos.y, z: sim.pos.z },
                orientation: actualQuat,
              },
            },
            twist: {
              twist: {
                linear: { x: sim.vel.x, y: sim.vel.y, z: sim.vel.z },
                angular: { x: 0, y: 0, z: 0 },
              },
            },
          },
        });
        msgCountThisTick += 1;
      }

      // Publish closed-loop cmd_vel and RC PWM
      this.onMessage({
        op: 'message',
        topic: resolveTopicTemplate(this.config.telemetryTemplates.cmdVel, slot, i),
        type: 'geometry_msgs/msg/Twist',
        msg: {
          linear: { x: sim.vel.x, y: sim.vel.y, z: sim.vel.z },
          angular: { x: 0, y: 0, z: 0 },
        },
      });
      const rcRoll = Math.round(1500 - sim.vel.y * 95);
      const rcPitch = Math.round(1500 + sim.vel.x * 95);
      const rcThrottle = sim.armed ? Math.round(1510 + sim.vel.z * 160) : 1000;
      const rcAux4 = sim.armed ? 1500 : 1000;
      this.onMessage({
        op: 'message',
        topic: resolveTopicTemplate(this.config.telemetryTemplates.rcCommand, slot, i),
        type: 'std_msgs/msg/Int32MultiArray',
        msg: {
          data: [rcRoll, rcPitch, rcThrottle, 1500, 1500, 1500, 1500, rcAux4],
          rc_roll: rcRoll,
          rc_pitch: rcPitch,
          rc_throttle: rcThrottle,
          rc_yaw: 1500,
        },
      });
      msgCountThisTick += 2;

      // Publish battery & armed at ~5 Hz
      if (this.rxCounter % 6 === 0) {
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(this.config.telemetryTemplates.battery, slot, i),
          type: 'std_msgs/msg/Float32',
          msg: { data: Number(sim.batteryV.toFixed(3)), battery: Number(sim.batteryV.toFixed(3)), yaw: sim.yawDeg },
        });
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(this.config.telemetryTemplates.armed, slot, i),
          type: 'std_msgs/msg/Bool',
          msg: { data: sim.armed },
        });
        msgCountThisTick += 2;
      }
    }

    this.rxCounter += 1;
    if (this.rxCounter % 10 === 0) {
      this.onRate(Math.round(msgCountThisTick * 30));
    }
  }

  public getWavePhaseRad(): number {
    return this.wavePhaseRad;
  }
}
