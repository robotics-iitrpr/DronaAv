import { SAFETY_THRESHOLDS } from '../config/constants';
import { resolveTopicTemplate } from '../config/topicConfig';
import type {
  CommandActionKey,
  DroneSelfHealingStatus,
  EvictedDroneRecord,
  FormationParams,
  FsmStage,
  SelfHealingFsmState,
  SwarmCommandAck,
  SwarmDroneReportItem,
  SwarmRecentEvent,
  SwarmSelfHealingSnapshot,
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

function wrapAnglePi(delta: number): number {
  const w = Math.atan2(Math.sin(delta), Math.cos(delta));
  return w <= -Math.PI + 1e-12 ? Math.PI : w;
}

function quinticProfile(
  tau: number,
  duration: number
): { s: number; dsDt: number } {
  const dur = Math.max(1e-4, duration);
  const u = Math.max(0, Math.min(1, tau));
  const u2 = u * u;
  const u3 = u2 * u;
  const u4 = u3 * u;
  const u5 = u4 * u;
  const s = 10 * u3 - 15 * u4 + 6 * u5;
  const dsDt =
    tau <= 0 || tau >= 1 ? 0 : (30 * u2 - 60 * u3 + 30 * u4) / dur;
  return { s, dsDt };
}

function computeTargetRadiusSim(
  nActive: number,
  dSafe: number,
  requestedRadius: number,
  nInitial: number
): number {
  if (nActive <= 1) return 0;
  const minChord = (dSafe * 1.15) / (2 * Math.sin(Math.PI / nActive));
  const minArc = (nActive * (dSafe + 0.05)) / (2 * Math.PI);
  let tableR = 0.8;
  if (nActive === 2) tableR = 0.5;
  else if (nActive === 3) tableR = 0.65;
  else if (nActive === 4) tableR = 0.8;
  else tableR = Math.max(0.8, minArc, minChord);

  if (nActive === nInitial && requestedRadius > 0) {
    return Math.max(requestedRadius, minChord);
  }
  return Math.max(tableR, minChord);
}

function solveMinimumDisplacementSlotsSim(
  currentAngles: Map<string, number>
): {
  ccwIds: string[];
  slotTargets: Map<string, number>;
  phaseOffsets: Map<string, number>;
} {
  const n = currentAngles.size;
  if (n === 0) {
    return {
      ccwIds: [],
      slotTargets: new Map(),
      phaseOffsets: new Map(),
    };
  }
  if (n === 1) {
    const [onlyId, ang] = Array.from(currentAngles.entries())[0];
    return {
      ccwIds: [onlyId],
      slotTargets: new Map([[onlyId, ang]]),
      phaseOffsets: new Map([[onlyId, 0]]),
    };
  }
  const twoPi = 2 * Math.PI;
  const items = Array.from(currentAngles.entries()).map(([ns, raw]) => {
    let mod = raw % twoPi;
    if (mod < 0) mod += twoPi;
    if (mod >= twoPi - 1e-10) mod = 0;
    return { ns, raw, mod };
  });
  items.sort((a, b) => (a.mod !== b.mod ? a.mod - b.mod : a.ns.localeCompare(b.ns)));

  const step = twoPi / n;
  let sinSum = 0;
  let cosSum = 0;
  items.forEach((it, k) => {
    const rk = it.raw - k * step;
    sinSum += Math.sin(rk);
    cosSum += Math.cos(rk);
  });
  const anchor = Math.atan2(sinSum, cosSum);

  const ccwIds: string[] = [];
  const slotTargets = new Map<string, number>();
  const phaseOffsets = new Map<string, number>();
  items.forEach((it, k) => {
    ccwIds.push(it.ns);
    const delta = wrapAnglePi(anchor + k * step - it.raw);
    slotTargets.set(it.ns, it.raw + delta);
    phaseOffsets.set(it.ns, -k * step);
  });
  return { ccwIds, slotTargets, phaseOffsets };
}

interface SimDroneInternal {
  namespace: string;
  pos: Vec3;
  vel: Vec3;
  cmdPos: Vec3;
  cmdVel: Vec3;
  yawDeg: number;
  armed: boolean;
  batteryV: number;
  status: DroneSelfHealingStatus;
  psi: number;
  phi: number;
  faultMode: 'none' | 'freeze_pose' | 'drop_odom';
  faultReason: string | null;
  faultStartSec: number | null;
  healthyStreakSec: number;
  lastOdomSec: number;
  levelZStart: number;
  polarRStart: number;
  polarPsiStart: number;
  polarPsiEnd: number;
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
  private mode: SwarmTaskMode = 'circle_wave';
  private params: FormationParams;
  private shState: SelfHealingFsmState = 'CIRCULAR_WAVE';
  private fsmStage: FsmStage = 'WAVE';
  private simClockSec = 0;
  private stageStartSec = 0;
  private wavePhaseRad = 0;
  private waveAmpGain = 1;
  private orbitGain = 1;
  private waveVelGain = 1;
  private brakeAlphaStart = 1;
  private brakeBetaStart = 1;
  private brakeGammaStart = 1;
  private rampInElapsedSec = 2;
  private currentRadius = 0.8;
  private targetRadius = 0.8;
  private reconfigProgress = 1;
  private suspectDrone: string | null = null;
  private earlyProximityTriggered = false;
  private clearingDrone: string | null = null;
  private evictedRecords: EvictedDroneRecord[] = [];
  private recentEvents: SwarmRecentEvent[] = [];
  private lastCmdAck: SwarmCommandAck | null = null;
  private frozen = false;
  private completedCycles = 1;
  private drones: SimDroneInternal[] = [];
  private lastTickMs = performance.now();
  private rxCounter = 0;

  private readonly flyGraceSec = 3.0;
  private readonly hoverWaitSec = 3.0;
  private readonly brakeRampSec = 0.7;
  private readonly levelZDuration = 1.8;
  private readonly reconfigDuration = 2.8;
  private readonly clearanceMinSec = 1.2;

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
    }, 33);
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

  private pushEvent(
    type: string,
    droneId: string | null,
    detail: string
  ): void {
    this.recentEvents.push({
      ts: Number((1795810000 + this.simClockSec).toFixed(3)),
      type,
      drone_id: droneId,
      detail,
    });
    if (this.recentEvents.length > 20) {
      this.recentEvents.shift();
    }
  }

  private setShState(next: SelfHealingFsmState, detail?: string): void {
    const prev = this.shState;
    this.shState = next;
    this.stageStartSec = this.simClockSec;
    if (prev !== next) {
      this.pushEvent('STATE_CHANGE', this.suspectDrone, detail ?? `${prev} -> ${next}`);
    }
    const nextCoarse: FsmStage =
      next === 'WAITING_ODOM'
        ? 'WAITING_ODOM'
        : next === 'TAKEOFF'
          ? 'TAKEOFF'
          : next === 'ALIGN_CIRCLE' ||
              next === 'ALIGN_LINE' ||
              next === 'LEVEL_Z' ||
              next === 'RECONFIG_XY'
            ? 'ALIGN'
            : next === 'LAND' || next === 'COMPLETED' || next === 'GLOBAL_FAILSAFE'
              ? 'LAND'
              : 'WAVE';
    if (nextCoarse !== this.fsmStage) {
      this.fsmStage = nextCoarse;
      this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
    }
  }

  public setMode(mode: SwarmTaskMode): void {
    this.mode = mode;
    this.resetForCleanRestart(mode, this.config, this.params);
    this.start();
  }

  public resetForCleanRestart(
    mode: SwarmTaskMode,
    config: TopicConfig,
    params: FormationParams
  ): void {
    this.stop();
    this.mode = mode;
    this.config = config;
    this.params = { ...params };
    this.simClockSec = 0;
    this.stageStartSec = 0;
    this.wavePhaseRad = 0;
    this.waveAmpGain = 1;
    this.orbitGain = 1;
    this.waveVelGain = 1;
    this.rampInElapsedSec = 2;
    this.frozen = false;
    this.completedCycles = 1;
    this.rxCounter = 0;
    this.suspectDrone = null;
    this.earlyProximityTriggered = false;
    this.clearingDrone = null;
    this.evictedRecords = [];
    this.recentEvents = [];
    this.lastCmdAck = null;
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
    if (countChanged || snapPositions) {
      this.rebuildFleet(true);
    }
    if (this.isRunning()) {
      this.emitTopicDirectory();
    }
  }

  private activeDronesList(): SimDroneInternal[] {
    return this.drones.filter((d) => d.status !== 'EVICTED');
  }

  private rebuildFleet(airborneReady: boolean): void {
    const n = this.config.drones.length;
    this.targetRadius = computeTargetRadiusSim(
      n,
      this.params.dSafe,
      this.params.circleRadius,
      n
    );
    this.currentRadius = this.targetRadius;
    this.reconfigProgress = 1;
    this.shState = this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE';
    this.fsmStage = 'WAVE';

    this.drones = this.config.drones.map((slot, i) => {
      const psi = (2 * Math.PI * i) / Math.max(1, n);
      const phi = -(2 * Math.PI * i) / Math.max(1, n);
      let x = this.targetRadius * Math.cos(psi);
      let y = this.targetRadius * Math.sin(psi);
      let z = this.params.zBase + this.params.amplitude * Math.sin(phi);
      if (this.mode === 'line_wave') {
        const coord = (i - (n - 1) * 0.5) * this.params.lineSpacing;
        x = this.params.lineAxis === 'X' ? coord : 0;
        y = this.params.lineAxis === 'Y' ? coord : 0;
      }
      if (!airborneReady) {
        z = 0.05;
      }
      const yawDeg =
        this.mode === 'line_wave'
          ? 0
          : (((psi + Math.PI * 0.5) * 180) / Math.PI) % 360;
      return {
        namespace: slot.namespace,
        pos: { x, y, z },
        vel: { x: 0, y: 0, z: 0 },
        cmdPos: { x, y, z },
        cmdVel: { x: 0, y: 0, z: 0 },
        yawDeg,
        armed: airborneReady,
        batteryV: SAFETY_THRESHOLDS.batteryFullV - 0.09 - i * 0.03,
        status: 'ACTIVE',
        psi,
        phi,
        faultMode: 'none',
        faultReason: null,
        faultStartSec: null,
        healthyStreakSec: 0,
        lastOdomSec: 0,
        levelZStart: z,
        polarRStart: this.targetRadius,
        polarPsiStart: psi,
        polarPsiEnd: psi,
      };
    });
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
      {
        name: this.config.swarmCommandTopic || '/swarm/command',
        type: 'std_msgs/msg/String',
        publishable: true,
      },
      {
        name: this.config.mockFaultTopic || '/swarm/mock_fault',
        type: 'std_msgs/msg/String',
        publishable: true,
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

  private evictDroneNow(drone: SimDroneInternal, reason: string): void {
    if (drone.status === 'EVICTED') return;
    drone.status = 'EVICTED';
    drone.armed = false;
    drone.faultStartSec = null;
    this.evictedRecords.push({
      drone_id: drone.namespace,
      reason,
      evicted_at: Number((1795810000 + this.simClockSec).toFixed(3)),
    });
    this.clearingDrone = drone.namespace;
    this.suspectDrone = null;
    this.earlyProximityTriggered = false;
    const remaining = this.activeDronesList().length;
    this.pushEvent(
      'DRONE_KILLED',
      drone.namespace,
      `Evicted ${drone.namespace} (${reason}); ${remaining} active remaining`
    );
    if (remaining === 0) {
      this.setShState('COMPLETED', 'Evicted final drone -> COMPLETED');
    } else {
      this.setShState(
        'KILL_AND_CLEAR',
        `${this.shState} -> KILL_AND_CLEAR (evicted ${drone.namespace})`
      );
    }
    this.emitSwarmStateJson();
  }

  public dispatchSwarmCommand(payload: {
    cmd_id: string;
    action: string;
    drone_id?: string;
    reason?: string;
  }): { ok: boolean; detail: string } {
    const action = payload.action.toUpperCase();
    if (action === 'KILL_DRONE') {
      const target = this.drones.find((d) => d.namespace === payload.drone_id);
      if (!target) {
        return { ok: false, detail: `Unknown drone_id ${payload.drone_id ?? ''}` };
      }
      if (target.status === 'EVICTED') {
        return { ok: true, detail: `${target.namespace} already evicted` };
      }
      const reason = payload.reason || 'manual_disarm';
      this.lastCmdAck = {
        cmd_id: payload.cmd_id,
        action,
        ok: true,
        message: `Evicting ${target.namespace} (${reason})`,
      };
      this.evictDroneNow(target, reason);
      return { ok: true, detail: `Evicting ${target.namespace} (${reason})` };
    }

    if (action === 'CANCEL_FAULT') {
      const cleared: string[] = [];
      for (const d of this.drones) {
        if (
          d.status !== 'EVICTED' &&
          (!payload.drone_id || d.namespace === payload.drone_id)
        ) {
          if (d.status === 'SUSPECT' || d.faultMode !== 'none') {
            d.status = 'ACTIVE';
            d.faultMode = 'none';
            d.faultReason = null;
            d.faultStartSec = null;
            d.healthyStreakSec = 0;
            cleared.push(d.namespace);
          }
        }
      }
      this.faults.locLossUntilMs = 0;
      if (
        this.shState === 'FAULT_FLY_GRACE' ||
        this.shState === 'FAULT_HOVER_WAIT'
      ) {
        this.suspectDrone = null;
        this.earlyProximityTriggered = false;
        this.waveAmpGain = 1;
        this.orbitGain = 1;
        this.waveVelGain = 1;
        this.setShState('CIRCULAR_WAVE', 'Operator CANCEL_FAULT -> CIRCULAR_WAVE');
      }
      const msg =
        cleared.length > 0
          ? `Cancelled fault & restored tracking on ${cleared.join(', ')}`
          : 'No active suspect fault to cancel';
      this.lastCmdAck = {
        cmd_id: payload.cmd_id,
        action,
        ok: true,
        message: msg,
      };
      this.pushEvent('FAULT_CANCELLED', payload.drone_id ?? null, msg);
      this.emitSwarmStateJson();
      return { ok: true, detail: msg };
    }

    if (action === 'LAND_ALL') {
      return this.executeMockCommand('land');
    }
    if (action === 'ESTOP') {
      return this.executeMockCommand('estop');
    }
    return { ok: false, detail: `Unsupported command ${action}` };
  }

  public freezeNextActiveDrone(): string {
    if (this.mode !== 'circle_wave') {
      this.mode = 'circle_wave';
      this.rebuildFleet(true);
    }
    const active = this.activeDronesList();
    if (active.length === 0) return 'No active drones remaining to freeze.';
    const pick = active.length >= 2 ? active[1] : active[0];
    pick.faultMode = 'freeze_pose';
    pick.vel = { x: 0, y: 0, z: 0 };
    return `Froze ${pick.namespace} in-place -> 3.0s Fly-Grace (+0.45m rear-end guard) + 3.0s Hover-Wait -> Auto-Evict & Shrink`;
  }

  public dropNextActiveDroneOdom(): string {
    if (this.mode !== 'circle_wave') {
      this.mode = 'circle_wave';
      this.rebuildFleet(true);
    }
    const active = this.activeDronesList();
    if (active.length === 0) return 'No active drones remaining.';
    const pick = active[active.length - 1];
    pick.faultMode = 'drop_odom';
    return `Dropped ArUco odometry on ${pick.namespace} -> 250ms Watchdog -> 3.0s Fly-Grace + 3.0s Hover-Wait`;
  }

  public instantKillNextActiveDrone(): string {
    const active = this.activeDronesList();
    if (active.length === 0) return 'All drones are already evicted.';
    const pick = active.length >= 2 ? active[1] : active[0];
    this.dispatchSwarmCommand({
      cmd_id: `mock_kill_${Date.now()}`,
      action: 'KILL_DRONE',
      drone_id: pick.namespace,
      reason: 'manual_disarm',
    });
    return `Dispatched immediate KILL_DRONE on ${pick.namespace} -> KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY`;
  }

  public executeMockCommand(
    action: CommandActionKey,
    droneIndex?: number
  ): { ok: boolean; detail: string } {
    switch (action) {
      case 'arm':
        this.rebuildFleet(false);
        this.drones.forEach((d) => {
          d.armed = true;
        });
        this.setShState('WAITING_ODOM', 'Fleet ARMED -> WAITING_ODOM');
        return { ok: true, detail: 'All mock drones ARMED (AUX4=1500)' };

      case 'disarm':
        this.drones.forEach((d) => {
          d.armed = false;
          d.pos.z = 0.04;
          d.vel = { x: 0, y: 0, z: 0 };
        });
        this.frozen = false;
        this.setShState('COMPLETED', 'GLOBAL_DISARM -> COMPLETED');
        return { ok: true, detail: 'All mock drones DISARMED on ground' };

      case 'takeoff':
        if (this.evictedRecords.length > 0 || this.shState === 'COMPLETED') {
          this.rebuildFleet(false);
        }
        this.drones.forEach((d) => {
          if (d.status !== 'EVICTED') d.armed = true;
        });
        this.frozen = false;
        this.setShState('TAKEOFF', 'WAITING_ODOM -> TAKEOFF');
        return { ok: true, detail: 'Transitioned FSM -> TAKEOFF' };

      case 'align':
        this.frozen = false;
        if (this.mode === 'line_wave') {
          this.setShState('ALIGN_LINE', 'Transitioned -> ALIGN_LINE');
        } else {
          this.seedPolarReconfig(2.4);
          this.setShState('ALIGN_CIRCLE', 'Transitioned -> ALIGN_CIRCLE');
        }
        return { ok: true, detail: 'Transitioned FSM -> ALIGN formation slots' };

      case 'start_wave':
        if (
          this.evictedRecords.length > 0 ||
          this.shState === 'COMPLETED' ||
          this.shState === 'GLOBAL_FAILSAFE'
        ) {
          this.evictedRecords = [];
          this.suspectDrone = null;
          this.earlyProximityTriggered = false;
          this.rebuildFleet(true);
          this.pushEvent('SWARM_RESET', null, 'Reset mock fleet to full nominal ring');
        } else {
          this.frozen = false;
          this.setShState(
            this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE',
            'Started wave progression'
          );
        }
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
            ? 'Phase progression FROZEN — holding 3D setpoints'
            : 'Phase progression RESUMED smoothly',
        };

      case 'land':
        this.frozen = false;
        this.drones.forEach((d) => {
          d.levelZStart = d.pos.z;
        });
        this.setShState('LAND', `${this.shState} -> LAND`);
        return { ok: true, detail: 'Smooth minimum-jerk descent initiated (LAND)' };

      case 'per_drone_disarm': {
        const idx =
          typeof droneIndex === 'number' &&
          droneIndex >= 0 &&
          droneIndex < this.drones.length
            ? droneIndex
            : 0;
        const target = this.drones[idx];
        return this.dispatchSwarmCommand({
          cmd_id: `disarm_${Date.now()}`,
          action: 'KILL_DRONE',
          drone_id: target.namespace,
          reason: 'manual_disarm',
        });
      }

      case 'estop':
        this.drones.forEach((d) => {
          d.armed = false;
          d.pos.z = 0.03;
          d.vel = { x: 0, y: 0, z: 0 };
        });
        this.frozen = false;
        this.setShState('GLOBAL_FAILSAFE', 'ESTOP -> GLOBAL_FAILSAFE');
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
    return this.dropNextActiveDroneOdom();
  }

  private seedPolarReconfig(durationSec: number): void {
    const active = this.activeDronesList();
    const nInitial = this.drones.length;
    this.targetRadius = computeTargetRadiusSim(
      active.length,
      this.params.dSafe,
      this.params.circleRadius,
      nInitial
    );
    const angleMap = new Map<string, number>();
    active.forEach((d) => {
      const r0 = Math.hypot(d.cmdPos.x, d.cmdPos.y);
      const raw = r0 >= 0.05 ? Math.atan2(d.cmdPos.y, d.cmdPos.x) : d.psi;
      angleMap.set(d.namespace, d.psi + wrapAnglePi(raw - d.psi));
    });
    const { slotTargets, phaseOffsets } = solveMinimumDisplacementSlotsSim(angleMap);
    active.forEach((d) => {
      const r0 = Math.hypot(d.cmdPos.x, d.cmdPos.y);
      const psiTarget = slotTargets.get(d.namespace) ?? d.psi;
      const psiStart =
        r0 < 0.05
          ? psiTarget
          : psiTarget + wrapAnglePi(Math.atan2(d.cmdPos.y, d.cmdPos.x) - psiTarget);
      d.polarRStart = r0;
      d.polarPsiStart = psiStart;
      d.polarPsiEnd = psiStart + wrapAnglePi(psiTarget - psiStart);
      d.phi = phaseOffsets.get(d.namespace) ?? 0;
    });
    this.reconfigProgress = 0;
    void durationSec;
  }

  private buildSwarmStateSnapshot(): SwarmSelfHealingSnapshot {
    const active = this.activeDronesList();
    const spacingDeg = active.length >= 2 ? 360 / active.length : 0;
    let faultStage = 'NONE';
    let faultReason: string | null = null;
    let faultElapsed = 0;
    let remHover = 0;
    let remKill = 0;

    if (
      this.suspectDrone &&
      (this.shState === 'FAULT_FLY_GRACE' || this.shState === 'FAULT_HOVER_WAIT')
    ) {
      const sus = this.drones.find((d) => d.namespace === this.suspectDrone);
      faultReason = sus?.faultReason ?? 'tracking_error';
      faultElapsed =
        sus?.faultStartSec !== null && sus?.faultStartSec !== undefined
          ? Math.max(0, this.simClockSec - sus.faultStartSec)
          : 0;
      if (this.shState === 'FAULT_FLY_GRACE') {
        faultStage = 'FAULT_FLY_GRACE';
        remHover = Math.max(0, this.flyGraceSec - faultElapsed);
        remKill = remHover + this.hoverWaitSec;
      } else {
        faultStage = 'FAULT_HOVER_WAIT';
        const hoverEl = Math.max(0, this.simClockSec - this.stageStartSec);
        remHover = 0;
        remKill = Math.max(0, this.hoverWaitSec - hoverEl);
      }
    }

    const dronesDict: Record<string, SwarmDroneReportItem> = {};
    for (const d of this.drones) {
      const ageMs = Math.round(Math.max(0, this.simClockSec - d.lastOdomSec) * 1000);
      if (d.status === 'EVICTED') {
        dronesDict[d.namespace] = {
          status: 'EVICTED',
          slot_angle_deg: null,
          wave_phase_deg: null,
          tracking_error_m: null,
          odom_age_ms: ageMs,
        };
      } else {
        let deg = ((d.psi * 180) / Math.PI) % 360;
        if (deg < 0) deg += 360;
        const err = Math.hypot(
          d.pos.x - d.cmdPos.x,
          d.pos.y - d.cmdPos.y,
          d.pos.z - d.cmdPos.z
        );
        dronesDict[d.namespace] = {
          status: d.status,
          slot_angle_deg: Number(deg.toFixed(2)),
          wave_phase_deg: Number(((d.phi * 180) / Math.PI).toFixed(2)),
          tracking_error_m: Number(err.toFixed(4)),
          odom_age_ms: ageMs,
        };
      }
    }

    return {
      timestamp: Number((1795810000 + this.simClockSec).toFixed(3)),
      fsm_state: this.shState,
      task_mode: this.mode,
      hover_frozen: this.frozen,
      enable_self_healing: true,
      active_drones: active.map((d) => d.namespace),
      evicted_drones: [...this.evictedRecords],
      formation: {
        center_xy: [0, 0],
        z_base: Number(this.params.zBase.toFixed(3)),
        amplitude: Number(this.params.amplitude.toFixed(3)),
        current_radius: Number(this.currentRadius.toFixed(4)),
        target_radius: Number(this.targetRadius.toFixed(4)),
        angular_spacing_deg: Number(spacingDeg.toFixed(2)),
        wave_envelope: Number(this.waveAmpGain.toFixed(4)),
        orbit_envelope: Number(this.orbitGain.toFixed(4)),
        reconfig_progress: Number(this.reconfigProgress.toFixed(4)),
      },
      fault: {
        suspect_drone: this.suspectDrone,
        stage: faultStage,
        reason: faultReason,
        elapsed_sec: Number(faultElapsed.toFixed(3)),
        remaining_to_hover_sec: Number(remHover.toFixed(3)),
        remaining_to_kill_sec: Number(remKill.toFixed(3)),
        early_proximity_triggered: this.earlyProximityTriggered,
      },
      drones: dronesDict,
      last_cmd_ack: this.lastCmdAck,
      recent_events: [...this.recentEvents],
    };
  }

  private emitSwarmStateJson(): void {
    this.onMessage({
      op: 'message',
      topic: resolveTopicTemplate(this.config.telemetryTemplates.fsmState),
      type: 'std_msgs/msg/String',
      msg: { data: JSON.stringify(this.buildSwarmStateSnapshot()) },
    });
  }

  private stepSimulation(): void {
    const now = performance.now();
    const dt = Math.min(0.08, Math.max(0.005, (now - this.lastTickMs) * 0.001));
    this.lastTickMs = now;
    this.simClockSec += dt;
    const stageElapsed = this.simClockSec - this.stageStartSec;

    const omegaW =
      this.params.tWave > 0.1 ? (2 * Math.PI) / this.params.tWave : 1.0;
    const omegaR =
      this.params.tRot > 0.1 ? (2 * Math.PI) / this.params.tRot : 0.52;

    const active = this.activeDronesList();

    // 1. Evaluate per-drone fault detection on active circle_wave drones
    if (
      this.mode === 'circle_wave' &&
      this.shState !== 'WAITING_ODOM' &&
      this.shState !== 'LAND' &&
      this.shState !== 'COMPLETED'
    ) {
      for (const d of active) {
        const odomLost =
          d.faultMode === 'drop_odom' &&
          this.simClockSec - d.lastOdomSec > 0.25;
        const err3d = Math.hypot(
          d.pos.x - d.cmdPos.x,
          d.pos.y - d.cmdPos.y,
          d.pos.z - d.cmdPos.z
        );
        const highDrift = !odomLost && err3d > 0.4;
        const trigger = odomLost
          ? 'odom_timeout'
          : highDrift
            ? 'tracking_error'
            : null;

        if (d.status === 'ACTIVE' && trigger) {
          d.status = 'SUSPECT';
          d.faultReason = trigger;
          d.faultStartSec = this.simClockSec;
          d.healthyStreakSec = 0;
        } else if (d.status === 'SUSPECT') {
          if (!odomLost && err3d < 0.25 && d.faultMode === 'none') {
            d.healthyStreakSec += dt;
            if (d.healthyStreakSec >= 0.5) {
              d.status = 'ACTIVE';
              d.faultReason = null;
              d.faultStartSec = null;
              d.healthyStreakSec = 0;
            }
          } else {
            d.healthyStreakSec = 0;
            if (trigger) d.faultReason = trigger;
          }
        }
      }
    }

    const suspects = active.filter((d) => d.status === 'SUSPECT');

    // 2. Step deterministic self-healing FSM
    if (this.shState === 'WAITING_ODOM' && stageElapsed >= 0.4) {
      this.setShState('TAKEOFF', 'WAITING_ODOM -> TAKEOFF');
    } else if (this.shState === 'TAKEOFF') {
      const { s, dsDt } = quinticProfile(stageElapsed / 2.4, 2.4);
      active.forEach((d) => {
        d.cmdPos = {
          x: d.pos.x,
          y: d.pos.y,
          z: 0.05 + s * (this.params.zBase - 0.05),
        };
        d.cmdVel = { x: 0, y: 0, z: dsDt * (this.params.zBase - 0.05) };
      });
      if (stageElapsed >= 2.4) {
        if (this.mode === 'line_wave') {
          this.setShState('ALIGN_LINE', 'TAKEOFF -> ALIGN_LINE');
        } else {
          this.seedPolarReconfig(2.2);
          this.setShState('ALIGN_CIRCLE', 'TAKEOFF -> ALIGN_CIRCLE');
        }
      }
    } else if (this.shState === 'ALIGN_CIRCLE') {
      const { s, dsDt } = quinticProfile(stageElapsed / 2.2, 2.2);
      this.reconfigProgress = Math.min(1, stageElapsed / 2.2);
      let rSum = 0;
      active.forEach((d) => {
        const dr = this.targetRadius - d.polarRStart;
        const dpsi = d.polarPsiEnd - d.polarPsiStart;
        const rNow = d.polarRStart + dr * s;
        const psiNow = d.polarPsiStart + dpsi * s;
        const drDt = dr * dsDt;
        const dpsiDt = dpsi * dsDt;
        d.psi = psiNow;
        rSum += rNow;
        d.cmdPos = {
          x: rNow * Math.cos(psiNow),
          y: rNow * Math.sin(psiNow),
          z: this.params.zBase,
        };
        d.cmdVel = {
          x: drDt * Math.cos(psiNow) - rNow * dpsiDt * Math.sin(psiNow),
          y: drDt * Math.sin(psiNow) + rNow * dpsiDt * Math.cos(psiNow),
          z: 0,
        };
      });
      if (active.length > 0) this.currentRadius = rSum / active.length;
      if (stageElapsed >= 2.2) {
        this.currentRadius = this.targetRadius;
        this.wavePhaseRad = 0;
        this.rampInElapsedSec = 0;
        this.setShState('CIRCULAR_WAVE', 'ALIGN_CIRCLE -> CIRCULAR_WAVE');
      }
    } else if (
      this.shState === 'CIRCULAR_WAVE' ||
      this.shState === 'FAULT_FLY_GRACE'
    ) {
      if (this.shState === 'CIRCULAR_WAVE' && suspects.length > 0) {
        this.suspectDrone = suspects[0].namespace;
        this.earlyProximityTriggered = false;
        this.pushEvent(
          'FAULT_DETECTED',
          this.suspectDrone,
          `${this.suspectDrone} entered FAULT_FLY_GRACE (${suspects[0].faultReason})`
        );
        this.setShState(
          'FAULT_FLY_GRACE',
          `CIRCULAR_WAVE -> FAULT_FLY_GRACE (suspect=${this.suspectDrone})`
        );
      }

      if (this.shState === 'FAULT_FLY_GRACE') {
        if (suspects.length === 0) {
          this.suspectDrone = null;
          this.setShState('CIRCULAR_WAVE', 'FAULT_FLY_GRACE -> CIRCULAR_WAVE');
        } else {
          const sus =
            suspects.find((s) => s.namespace === this.suspectDrone) ?? suspects[0];
          this.suspectDrone = sus.namespace;
          const fElapsed =
            sus.faultStartSec !== null
              ? this.simClockSec - sus.faultStartSec
              : stageElapsed;
          const rearEndRisk = active.some(
            (other) =>
              other.namespace !== sus.namespace &&
              Math.hypot(other.pos.x - sus.pos.x, other.pos.y - sus.pos.y) < 0.45
          );
          if (rearEndRisk) {
            this.earlyProximityTriggered = true;
            this.brakeAlphaStart = this.waveAmpGain;
            this.brakeBetaStart = this.orbitGain;
            this.brakeGammaStart = this.waveVelGain;
            this.pushEvent(
              'EARLY_PROXIMITY_HOLD',
              sus.namespace,
              `Trailing drone < 0.45m of ${sus.namespace}; cutting FAULT_FLY_GRACE short`
            );
            this.setShState(
              'FAULT_HOVER_WAIT',
              `FAULT_FLY_GRACE -> FAULT_HOVER_WAIT (early proximity @ ${fElapsed.toFixed(2)}s)`
            );
          } else if (fElapsed >= this.flyGraceSec) {
            this.brakeAlphaStart = this.waveAmpGain;
            this.brakeBetaStart = this.orbitGain;
            this.brakeGammaStart = this.waveVelGain;
            this.setShState(
              'FAULT_HOVER_WAIT',
              'FAULT_FLY_GRACE -> FAULT_HOVER_WAIT (3.0s grace elapsed)'
            );
          }
        }
      }

      if (
        this.shState === 'CIRCULAR_WAVE' ||
        this.shState === 'FAULT_FLY_GRACE'
      ) {
        let dAlphaDt = 0;
        if (this.rampInElapsedSec < 2.0) {
          if (!this.frozen) {
            this.rampInElapsedSec = Math.min(2.0, this.rampInElapsedSec + dt);
          }
          const { s, dsDt } = quinticProfile(this.rampInElapsedSec / 2.0, 2.0);
          this.waveAmpGain = s;
          this.orbitGain = s;
          this.waveVelGain = s;
          dAlphaDt = this.frozen ? 0 : dsDt;
        } else {
          this.waveAmpGain = 1;
          this.orbitGain = 1;
          this.waveVelGain = 1;
        }
        const effRot = this.frozen ? 0 : this.orbitGain * omegaR;
        const effWave = this.frozen ? 0 : this.waveVelGain * omegaW;
        this.wavePhaseRad += effWave * dt;
        active.forEach((d) => {
          d.psi += effRot * dt;
          const arg = this.wavePhaseRad + d.phi;
          const z =
            this.params.zBase +
            this.waveAmpGain * this.params.amplitude * Math.sin(arg);
          const vz =
            dAlphaDt * this.params.amplitude * Math.sin(arg) +
            this.waveAmpGain *
              this.params.amplitude *
              effWave *
              Math.cos(arg);
          d.cmdPos = {
            x: this.currentRadius * Math.cos(d.psi),
            y: this.currentRadius * Math.sin(d.psi),
            z,
          };
          d.cmdVel = {
            x: -this.currentRadius * effRot * Math.sin(d.psi),
            y: this.currentRadius * effRot * Math.cos(d.psi),
            z: vz,
          };
        });
      }
    } else if (this.shState === 'FAULT_HOVER_WAIT') {
      if (suspects.length === 0) {
        this.suspectDrone = null;
        this.setShState('CIRCULAR_WAVE', 'FAULT_HOVER_WAIT -> CIRCULAR_WAVE');
      } else if (stageElapsed >= this.hoverWaitSec) {
        const sus =
          suspects.find((s) => s.namespace === this.suspectDrone) ?? suspects[0];
        this.evictDroneNow(sus, `${sus.faultReason ?? 'timeout'}_6s`);
      } else {
        if (stageElapsed < this.brakeRampSec) {
          const { s } = quinticProfile(
            stageElapsed / this.brakeRampSec,
            this.brakeRampSec
          );
          this.waveAmpGain = this.brakeAlphaStart;
          this.orbitGain = this.brakeBetaStart * (1 - s);
          this.waveVelGain = this.brakeGammaStart * (1 - s);
        } else {
          this.waveAmpGain = this.brakeAlphaStart;
          this.orbitGain = 0;
          this.waveVelGain = 0;
        }
        const effRot = this.orbitGain * omegaR;
        const effWave = this.waveVelGain * omegaW;
        this.wavePhaseRad += effWave * dt;
        active.forEach((d) => {
          d.psi += effRot * dt;
          const arg = this.wavePhaseRad + d.phi;
          d.cmdPos = {
            x: this.currentRadius * Math.cos(d.psi),
            y: this.currentRadius * Math.sin(d.psi),
            z:
              this.params.zBase +
              this.waveAmpGain * this.params.amplitude * Math.sin(arg),
          };
          d.cmdVel = {
            x: -this.currentRadius * effRot * Math.sin(d.psi),
            y: this.currentRadius * effRot * Math.cos(d.psi),
            z:
              this.waveAmpGain *
              this.params.amplitude *
              effWave *
              Math.cos(arg),
          };
        });
      }
    } else if (this.shState === 'KILL_AND_CLEAR') {
      active.forEach((d) => {
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
      const clearedObj = this.drones.find(
        (d) => d.namespace === this.clearingDrone
      );
      const floorClear =
        !clearedObj ||
        clearedObj.faultMode === 'drop_odom' ||
        clearedObj.pos.z < 0.25;
      if (stageElapsed >= this.clearanceMinSec && floorClear) {
        active.forEach((d) => {
          d.levelZStart = d.cmdPos.z;
        });
        this.waveAmpGain = 0;
        this.orbitGain = 0;
        this.waveVelGain = 0;
        this.reconfigProgress = 0;
        this.setShState('LEVEL_Z', 'KILL_AND_CLEAR -> LEVEL_Z');
      }
    } else if (this.shState === 'LEVEL_Z') {
      const { s, dsDt } = quinticProfile(
        stageElapsed / this.levelZDuration,
        this.levelZDuration
      );
      this.reconfigProgress = Math.min(1, stageElapsed / this.levelZDuration);
      active.forEach((d) => {
        const dz = this.params.zBase - d.levelZStart;
        d.cmdPos = {
          x: d.cmdPos.x,
          y: d.cmdPos.y,
          z: d.levelZStart + dz * s,
        };
        d.cmdVel = { x: 0, y: 0, z: dz * dsDt };
      });
      if (stageElapsed >= this.levelZDuration) {
        this.seedPolarReconfig(this.reconfigDuration);
        this.setShState(
          'RECONFIG_XY',
          `LEVEL_Z -> RECONFIG_XY (R_target=${this.targetRadius.toFixed(2)}m, N=${active.length})`
        );
      }
    } else if (this.shState === 'RECONFIG_XY') {
      const { s, dsDt } = quinticProfile(
        stageElapsed / this.reconfigDuration,
        this.reconfigDuration
      );
      this.reconfigProgress = Math.min(1, stageElapsed / this.reconfigDuration);
      let rSum = 0;
      active.forEach((d) => {
        const dr = this.targetRadius - d.polarRStart;
        const dpsi = d.polarPsiEnd - d.polarPsiStart;
        const rNow = d.polarRStart + dr * s;
        const psiNow = d.polarPsiStart + dpsi * s;
        const drDt = dr * dsDt;
        const dpsiDt = dpsi * dsDt;
        d.psi = psiNow;
        rSum += rNow;
        d.cmdPos = {
          x: rNow * Math.cos(psiNow),
          y: rNow * Math.sin(psiNow),
          z: this.params.zBase,
        };
        d.cmdVel = {
          x: drDt * Math.cos(psiNow) - rNow * dpsiDt * Math.sin(psiNow),
          y: drDt * Math.sin(psiNow) + rNow * dpsiDt * Math.cos(psiNow),
          z: 0,
        };
      });
      if (active.length > 0) this.currentRadius = rSum / active.length;
      if (stageElapsed >= this.reconfigDuration) {
        this.currentRadius = this.targetRadius;
        this.reconfigProgress = 1;
        if (active.length === 1) {
          this.setShState(
            'DEGRADED_HOVER',
            'RECONFIG_XY -> DEGRADED_HOVER (single survivor at centroid)'
          );
        } else {
          this.wavePhaseRad = 0;
          this.rampInElapsedSec = 0;
          this.pushEvent(
            'WAVE_RESYNC',
            null,
            `Synchronized ${active.length}-drone wave at R=${this.currentRadius.toFixed(2)}m`
          );
          this.setShState(
            'CIRCULAR_WAVE',
            `RECONFIG_XY -> CIRCULAR_WAVE (N=${active.length}, R=${this.currentRadius.toFixed(2)}m)`
          );
        }
      }
    } else if (this.shState === 'DEGRADED_HOVER') {
      active.forEach((d) => {
        d.cmdPos = { x: 0, y: 0, z: this.params.zBase };
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
    } else if (this.shState === 'ALIGN_LINE' || this.shState === 'LINE_WAVE') {
      if (this.shState === 'ALIGN_LINE' && stageElapsed >= 2.0) {
        this.setShState('LINE_WAVE', 'ALIGN_LINE -> LINE_WAVE');
      }
      if (!this.frozen && this.shState === 'LINE_WAVE') {
        this.wavePhaseRad += omegaW * dt;
      }
      active.forEach((d, idx) => {
        const coord = (idx - (active.length - 1) * 0.5) * this.params.lineSpacing;
        const z =
          this.shState === 'ALIGN_LINE'
            ? this.params.zBase
            : this.params.zBase +
              this.params.amplitude *
                Math.sin(this.wavePhaseRad - (2 * Math.PI * idx) / active.length);
        d.cmdPos =
          this.params.lineAxis === 'Y'
            ? { x: 0, y: coord, z }
            : { x: coord, y: 0, z };
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
    } else if (this.shState === 'LAND') {
      const { s, dsDt } = quinticProfile(stageElapsed / 2.6, 2.6);
      active.forEach((d) => {
        const dz = 0.04 - d.levelZStart;
        d.cmdPos = {
          x: d.cmdPos.x,
          y: d.cmdPos.y,
          z: Math.max(0.03, d.levelZStart + dz * s),
        };
        d.cmdVel = { x: 0, y: 0, z: dz * dsDt };
      });
      if (stageElapsed >= 2.6) {
        active.forEach((d) => {
          d.armed = false;
        });
        this.setShState('COMPLETED', 'LAND -> COMPLETED');
      }
    }

    const nextCycle = Math.min(
      this.params.totalCycles,
      Math.max(1, Math.floor(Math.abs(this.wavePhaseRad) / (2 * Math.PI)) + 1)
    );
    if (nextCycle !== this.completedCycles) {
      this.completedCycles = nextCycle;
      this.onCycleState(this.fsmStage, this.completedCycles, this.frozen);
    }

    const driftActive = now < this.faults.driftSpikeUntilMs;
    const proxActive = now < this.faults.proximityBreachUntilMs;
    let msgCountThisTick = 0;

    // Publish /swarm/state JSON at ~10 Hz
    if (this.rxCounter % 3 === 0) {
      this.emitSwarmStateJson();
      msgCountThisTick += 1;
    }

    const n = this.drones.length;
    for (let i = 0; i < n; i += 1) {
      const slot = this.config.drones[i];
      const sim = this.drones[i];
      if (!slot || !sim) continue;

      if (sim.status === 'EVICTED') {
        const prevZ = sim.pos.z;
        sim.pos.z = Math.max(0.04, prevZ - 1.5 * dt);
        sim.vel = { x: 0, y: 0, z: (sim.pos.z - prevZ) / dt };
      } else if (sim.faultMode === 'freeze_pose') {
        sim.vel = { x: 0, y: 0, z: 0 };
      } else if (!sim.armed) {
        sim.pos.z = Math.max(0.04, sim.pos.z - 1.2 * dt);
        sim.vel = { x: 0, y: 0, z: 0 };
      } else {
        const phaseSeed = now * 0.0028 + i * 1.7;
        let disturbX = 0.006 * Math.sin(phaseSeed);
        let disturbY = 0.006 * Math.cos(phaseSeed * 1.13);
        let disturbZ = -0.005 + 0.005 * Math.sin(phaseSeed * 0.9);

        if (driftActive && i === Math.min(1, n - 1)) {
          disturbX += 0.15;
          disturbY += 0.08;
          disturbZ -= 0.18;
        }

        let trackedGoal: Vec3 = {
          x: sim.cmdPos.x + disturbX,
          y: sim.cmdPos.y + disturbY,
          z: Math.max(0.03, sim.cmdPos.z + disturbZ),
        };

        if (proxActive && active.length >= 2 && (i === 0 || i === 1)) {
          const mid = {
            x: (this.drones[0].cmdPos.x + this.drones[1].cmdPos.x) * 0.5,
            y: (this.drones[0].cmdPos.y + this.drones[1].cmdPos.y) * 0.5,
            z: (this.drones[0].cmdPos.z + this.drones[1].cmdPos.z) * 0.5,
          };
          const sign = i === 0 ? -1 : 1;
          trackedGoal = {
            x: mid.x + sign * 0.085,
            y: mid.y + sign * 0.085,
            z: mid.z,
          };
        }

        const kp = 6.8;
        const vx = Math.max(
          -1.6,
          Math.min(1.6, sim.cmdVel.x + (trackedGoal.x - sim.pos.x) * kp)
        );
        const vy = Math.max(
          -1.6,
          Math.min(1.6, sim.cmdVel.y + (trackedGoal.y - sim.pos.y) * kp)
        );
        const vz = Math.max(
          -1.2,
          Math.min(1.2, sim.cmdVel.z + (trackedGoal.z - sim.pos.z) * kp)
        );
        sim.vel = { x: vx, y: vy, z: vz };
        sim.pos = {
          x: sim.pos.x + vx * dt,
          y: sim.pos.y + vy * dt,
          z: Math.max(0.03, sim.pos.z + vz * dt),
        };
        sim.yawDeg =
          this.mode === 'line_wave'
            ? 0
            : (((sim.psi + Math.PI * 0.5) * 180) / Math.PI) % 360;
        sim.batteryV = Math.max(
          SAFETY_THRESHOLDS.batteryMinV + 0.15,
          sim.batteryV - 0.0007 * dt
        );
      }

      const targetQuat = yawDegToQuat(sim.yawDeg);
      const actualQuat = yawDegToQuat(sim.yawDeg);

      // Publish target pose & cmd_vel ONLY for non-evicted drones (mirroring ROS node!)
      if (sim.status !== 'EVICTED') {
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(
            this.config.telemetryTemplates.targetPose,
            slot,
            i
          ),
          type: 'geometry_msgs/msg/PoseStamped',
          msg: {
            pose: {
              position: {
                x: sim.cmdPos.x,
                y: sim.cmdPos.y,
                z: sim.cmdPos.z,
              },
              orientation: targetQuat,
            },
          },
        });
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(
            this.config.telemetryTemplates.cmdVel,
            slot,
            i
          ),
          type: 'geometry_msgs/msg/Twist',
          msg: {
            linear: { x: sim.cmdVel.x, y: sim.cmdVel.y, z: sim.cmdVel.z },
            angular: { x: 0, y: 0, z: 0 },
          },
        });
        msgCountThisTick += 2;
      }

      if (sim.faultMode !== 'drop_odom') {
        sim.lastOdomSec = this.simClockSec;
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(
            this.config.telemetryTemplates.odometry,
            slot,
            i
          ),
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

      const rcRoll = Math.round(1500 - sim.vel.y * 95);
      const rcPitch = Math.round(1500 + sim.vel.x * 95);
      const rcThrottle = sim.armed ? Math.round(1510 + sim.vel.z * 160) : 1000;
      const rcAux4 = sim.armed ? 1500 : 1000;
      this.onMessage({
        op: 'message',
        topic: resolveTopicTemplate(
          this.config.telemetryTemplates.rcCommand,
          slot,
          i
        ),
        type: 'std_msgs/msg/Int32MultiArray',
        msg: {
          data: [rcRoll, rcPitch, rcThrottle, 1500, 1500, 1500, 1500, rcAux4],
          rc_roll: rcRoll,
          rc_pitch: rcPitch,
          rc_throttle: rcThrottle,
          rc_yaw: 1500,
        },
      });
      msgCountThisTick += 1;

      if (this.rxCounter % 6 === 0) {
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(
            this.config.telemetryTemplates.battery,
            slot,
            i
          ),
          type: 'std_msgs/msg/Float32',
          msg: {
            data: Number(sim.batteryV.toFixed(3)),
            battery: Number(sim.batteryV.toFixed(3)),
            yaw: sim.yawDeg,
          },
        });
        this.onMessage({
          op: 'message',
          topic: resolveTopicTemplate(
            this.config.telemetryTemplates.armed,
            slot,
            i
          ),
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
