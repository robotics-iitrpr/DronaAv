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

function hermiteEvalSim(
  p0: number,
  v0: number,
  p1: number,
  v1: number,
  tau: number,
  duration: number
): { p: number; v: number } {
  const T = Math.max(1e-4, duration);
  if (tau <= 0) return { p: p0, v: v0 };
  if (tau >= 1) return { p: p1, v: v1 };
  const u = tau;
  const u2 = u * u;
  const u3 = u2 * u;
  const h00 = 2 * u3 - 3 * u2 + 1;
  const h10 = u3 - 2 * u2 + u;
  const h01 = -2 * u3 + 3 * u2;
  const h11 = u3 - u2;
  const dh00 = 6 * u2 - 6 * u;
  const dh10 = 3 * u2 - 4 * u + 1;
  const dh01 = -6 * u2 + 6 * u;
  const dh11 = 3 * u2 - 2 * u;
  const p = h00 * p0 + h10 * (T * v0) + h01 * p1 + h11 * (T * v1);
  const v = (dh00 * p0 + dh10 * (T * v0) + dh01 * p1 + dh11 * (T * v1)) / T;
  return { p, v };
}

function computeSafeLandDurationSim(
  z0: number,
  zTouchdown = 0.04,
  descentSpeed = 0.3,
  maxPeakSpeed = 0.32
): number {
  const dz = Math.max(0, z0 - zTouchdown);
  return Math.max(
    2.5,
    Math.max(0, z0) / Math.max(0.05, descentSpeed),
    (1.875 * dz) / Math.max(0.05, maxPeakSpeed)
  );
}

function evalSafeLandZVzSim(
  z0: number,
  vz0: number,
  zTouchdown: number,
  elapsed: number,
  duration: number,
  maxPeakSpeed = 0.32
): { z: number; vz: number } {
  const T = Math.max(0.2, duration);
  if (elapsed >= T || z0 <= zTouchdown + 1e-5) {
    return { z: zTouchdown, vz: 0 };
  }
  const dz = Math.max(0, z0 - zTouchdown);
  const vInit = Math.max(-maxPeakSpeed, Math.min(0, vz0));
  const tau = Math.max(0, Math.min(1, elapsed / T));
  if (Math.abs(vInit) <= 1e-4) {
    const { s, dsDt } = quinticProfile(tau, T);
    const zVal = Math.max(zTouchdown, Math.min(z0, z0 - dz * s));
    const vzVal = Math.min(0, -dz * dsDt);
    return { z: zVal, vz: vzVal };
  }
  const vCap = -Math.min(Math.abs(vInit), (2.5 * dz) / T);
  const { p, v } = hermiteEvalSim(z0, vCap, zTouchdown, 0, tau, T);
  return {
    z: Math.max(zTouchdown, Math.min(z0, p)),
    vz: Math.min(0, v),
  };
}

function computeLineSpacingSim(requestedSpacing: number, dSafe: number): number {
  const minFloor = Math.max(0.46, 1.15 * Math.max(0.05, dSafe));
  if (requestedSpacing <= 0) {
    return Math.max(0.7, minFloor);
  }
  return Math.max(requestedSpacing, 1.15 * Math.max(0.05, dSafe));
}

function computeTargetLineLengthSim(nActive: number, spacing: number): number {
  if (nActive <= 1) return 0;
  return Number((nActive - 1) * spacing);
}

function solveLineContractionSlotsSim(
  activeDrones: SimDroneInternal[],
  lineAxis: 'X' | 'Y',
  spacing: number
): {
  orderedIds: string[];
  slotOffsets: Map<string, number>;
  targetXY: Map<string, { x: number; y: number }>;
  phaseOffsets: Map<string, number>;
} {
  const n = activeDrones.length;
  const slotOffsets = new Map<string, number>();
  const targetXY = new Map<string, { x: number; y: number }>();
  const phaseOffsets = new Map<string, number>();
  if (n === 0) {
    return { orderedIds: [], slotOffsets, targetXY, phaseOffsets };
  }
  if (n === 1) {
    const only = activeDrones[0];
    slotOffsets.set(only.namespace, 0);
    targetXY.set(only.namespace, { x: 0, y: 0 });
    phaseOffsets.set(only.namespace, 0);
    return { orderedIds: [only.namespace], slotOffsets, targetXY, phaseOffsets };
  }
  const ux = lineAxis === 'X' ? 1 : 0;
  const uy = lineAxis === 'Y' ? 1 : 0;
  const nx = -uy;
  const ny = ux;
  const items = activeDrones.map((d) => ({
    ns: d.namespace,
    projU: d.cmdPos.x * ux + d.cmdPos.y * uy,
    projN: d.cmdPos.x * nx + d.cmdPos.y * ny,
  }));
  items.sort((a, b) => {
    if (Math.abs(a.projU - b.projU) > 1e-6) return a.projU - b.projU;
    if (Math.abs(a.projN - b.projN) > 1e-6) return a.projN - b.projN;
    return a.ns.localeCompare(b.ns);
  });
  const orderedIds: string[] = [];
  const step = (2 * Math.PI) / n;
  items.forEach((it, k) => {
    orderedIds.push(it.ns);
    const sk = (k - (n - 1) * 0.5) * spacing;
    slotOffsets.set(it.ns, sk);
    targetXY.set(it.ns, { x: sk * ux, y: sk * uy });
    phaseOffsets.set(it.ns, -k * step);
  });
  return { orderedIds, slotOffsets, targetXY, phaseOffsets };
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
  lineOffset: number;
  phi: number;
  faultMode: 'none' | 'freeze_pose' | 'drop_odom' | 'tumble_kill' | 'ignore_kill';
  faultReason: string | null;
  faultStartSec: number | null;
  healthyStreakSec: number;
  lastOdomSec: number;
  levelZStart: number;
  polarRStart: number;
  polarPsiStart: number;
  polarPsiEnd: number;
  lineStartX: number;
  lineStartY: number;
  lineTargetX: number;
  lineTargetY: number;
  landStartZ: number;
  landStartVz: number;
  landDuration: number;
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
  private currentLineLength = 2.1;
  private targetLineLength = 2.1;
  private reconfigProgress = 1;
  private estopActive = false;
  private suspectDrone: string | null = null;
  private earlyProximityTriggered = false;
  private clearingDrone: string | null = null;
  private landingDrone: string | null = null;
  private landedDrones: Set<string> = new Set();
  private confirmedGroundedDrones: Set<string> = new Set();
  private obstacleHoldDrones: Set<string> = new Set();
  private speedScaleCurrent = 1.0;
  private speedScaleTarget = 1.0;
  private speedRampStartScale = 1.0;
  private speedRampElapsedSec = 0.6;
  private killIssuedSec: number | null = null;
  private floorConfirmTimerSec = 0;
  private singleLandTouchdownSec = 0;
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
  private readonly speedRampSec = 0.6;
  private readonly levelZDuration = 1.8;
  private readonly reconfigDuration = 2.8;
  private readonly clearanceMinSec = 0.8;
  private readonly floorZThresholdM = 0.12;
  private readonly floorVzThresholdMps = 0.08;
  private readonly floorConfirmSec = 0.25;
  private readonly killBallisticWaitSec = 1.5;
  private readonly killAirborneTimeoutSec = 2.0;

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
      next === 'WAITING_ODOM' || next === 'READY_TO_START'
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
    this.landingDrone = null;
    this.landedDrones.clear();
    this.confirmedGroundedDrones.clear();
    this.obstacleHoldDrones.clear();
    this.speedScaleCurrent = 1.0;
    this.speedScaleTarget = 1.0;
    this.speedRampStartScale = 1.0;
    this.speedRampElapsedSec = this.speedRampSec;
    this.killIssuedSec = null;
    this.floorConfirmTimerSec = 0;
    this.singleLandTouchdownSec = 0;
    this.estopActive = false;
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
    return this.drones.filter(
      (d) =>
        d.status !== 'EVICTED' &&
        d.status !== 'LANDED' &&
        d.status !== 'OBSTACLE_HOLD'
    );
  }

  private rebuildFleet(airborneReady: boolean): void {
    this.landingDrone = null;
    this.landedDrones.clear();
    this.confirmedGroundedDrones.clear();
    this.obstacleHoldDrones.clear();
    this.clearingDrone = null;
    this.killIssuedSec = null;
    this.floorConfirmTimerSec = 0;
    this.singleLandTouchdownSec = 0;
    this.speedScaleCurrent = 1.0;
    this.speedScaleTarget = 1.0;
    this.speedRampStartScale = 1.0;
    this.speedRampElapsedSec = this.speedRampSec;
    const n = this.config.drones.length;
    const spacing = computeLineSpacingSim(
      this.params.lineSpacing,
      this.params.dSafe
    );
    this.targetRadius = computeTargetRadiusSim(
      n,
      this.params.dSafe,
      this.params.circleRadius,
      n
    );
    this.currentRadius = this.targetRadius;
    this.targetLineLength = computeTargetLineLengthSim(n, spacing);
    this.currentLineLength = this.targetLineLength;
    this.reconfigProgress = 1;
    this.estopActive = false;
    this.shState = this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE';
    this.fsmStage = 'WAVE';

    this.drones = this.config.drones.map((slot, i) => {
      const psi = (2 * Math.PI * i) / Math.max(1, n);
      const phi = -(2 * Math.PI * i) / Math.max(1, n);
      const coord = n <= 1 ? 0 : (i - (n - 1) * 0.5) * spacing;
      const lineX = this.params.lineAxis === 'X' ? coord : 0;
      const lineY = this.params.lineAxis === 'Y' ? coord : 0;
      let x = this.targetRadius * Math.cos(psi);
      let y = this.targetRadius * Math.sin(psi);
      let z = this.params.zBase + this.params.amplitude * Math.sin(phi);
      if (this.mode === 'line_wave') {
        x = lineX;
        y = lineY;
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
        lineOffset: coord,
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
        lineStartX: lineX,
        lineStartY: lineY,
        lineTargetX: lineX,
        lineTargetY: lineY,
        landStartZ: z,
        landStartVz: 0,
        landDuration: computeSafeLandDurationSim(z, 0.04),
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
    if (
      drone.status === 'EVICTED' ||
      drone.status === 'OBSTACLE_HOLD' ||
      drone.status === 'LANDED'
    ) {
      return;
    }
    const isIgnoredKill = drone.faultMode === 'ignore_kill';
    if (!isIgnoredKill) {
      drone.status = 'EVICTED';
      drone.armed = false;
      this.evictedRecords.push({
        drone_id: drone.namespace,
        reason,
        evicted_at: Number((1795810000 + this.simClockSec).toFixed(3)),
      });
    }
    drone.faultStartSec = null;
    this.clearingDrone = drone.namespace;
    this.killIssuedSec = this.simClockSec;
    this.floorConfirmTimerSec = 0;
    this.suspectDrone = null;
    this.earlyProximityTriggered = false;
    const remaining = this.activeDronesList().length;
    this.pushEvent(
      'DRONE_KILLED',
      drone.namespace,
      `Killing ${drone.namespace} (${reason}); verifying floor clearance`
    );
    if (remaining === 0 && !isIgnoredKill) {
      this.confirmedGroundedDrones.add(drone.namespace);
      this.setShState('COMPLETED', 'Evicted final drone -> COMPLETED');
    } else {
      this.setShState(
        'KILL_AND_CLEAR',
        `${this.shState} -> KILL_AND_CLEAR (verifying ${drone.namespace})`
      );
    }
    this.emitSwarmStateJson();
  }

  public dispatchSwarmCommand(payload: {
    cmd_id: string;
    action: string;
    drone_id?: string;
    reason?: string;
    scale?: number;
    speed_scale?: number;
  }): { ok: boolean; detail: string } {
    const action = payload.action.toUpperCase();
    const nowTs = Number((1795810000 + this.simClockSec).toFixed(3));

    if (action === 'START_SWARM') {
      const missing = this.activeDronesList()
        .filter((d) => d.faultMode === 'drop_odom')
        .map((d) => d.namespace);
      if (missing.length > 0) {
        const msg = `Blocked: missing odometry from [${missing.join(', ')}]`;
        this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: false, message: msg, timestamp: nowTs };
        this.emitSwarmStateJson();
        return { ok: false, detail: msg };
      }
      if (this.shState === 'GLOBAL_FAILSAFE' || this.shState === 'COMPLETED') {
        const msg = `Swarm halted in ${this.shState}`;
        this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: false, message: msg, timestamp: nowTs };
        this.emitSwarmStateJson();
        return { ok: false, detail: msg };
      }
      if (this.shState !== 'WAITING_ODOM' && this.shState !== 'READY_TO_START') {
        const msg = `Swarm already active in ${this.shState}`;
        this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: false, message: msg, timestamp: nowTs };
        this.emitSwarmStateJson();
        return { ok: false, detail: msg };
      }
      this.drones.forEach((d) => {
        if (d.status !== 'EVICTED' && d.status !== 'LANDED') d.armed = true;
      });
      this.frozen = false;
      this.estopActive = false;
      this.lastCmdAck = {
        cmd_id: payload.cmd_id,
        action,
        ok: true,
        message: 'Entering TAKEOFF',
        timestamp: nowTs,
      };
      this.pushEvent('START_SWARM', null, 'Operator START_SWARM -> TAKEOFF');
      this.setShState('TAKEOFF', 'READY_TO_START -> TAKEOFF');
      this.emitSwarmStateJson();
      return { ok: true, detail: 'Entering TAKEOFF' };
    }

    if (action === 'SET_SPEED') {
      const rawScale =
        typeof payload.scale === 'number'
          ? payload.scale
          : typeof payload.speed_scale === 'number'
            ? payload.speed_scale
            : 1.0;
      const clamped = Math.max(0.25, Math.min(1.5, rawScale));
      this.speedRampStartScale = this.speedScaleCurrent;
      this.speedScaleTarget = clamped;
      this.speedRampElapsedSec = 0;
      const msg = `Wave speed -> ${clamped.toFixed(2)}x (0.60s smooth ramp)`;
      this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: true, message: msg, timestamp: nowTs };
      this.pushEvent('SET_SPEED', null, msg);
      this.emitSwarmStateJson();
      return { ok: true, detail: msg };
    }

    if (action === 'LAND_DRONE') {
      if (
        this.shState === 'SINGLE_LAND_HOLD' ||
        this.shState === 'LAND' ||
        this.shState === 'GLOBAL_FAILSAFE' ||
        this.shState === 'COMPLETED' ||
        this.shState === 'WAITING_ODOM' ||
        this.shState === 'READY_TO_START' ||
        this.shState === 'OBSTACLE_HOLD'
      ) {
        const msg = `Cannot LAND_DRONE while FSM is in ${this.shState}`;
        this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: false, message: msg, timestamp: nowTs };
        this.emitSwarmStateJson();
        return { ok: false, detail: msg };
      }
      const target = this.drones.find(
        (d) =>
          d.namespace === payload.drone_id &&
          d.status !== 'EVICTED' &&
          d.status !== 'LANDED' &&
          d.status !== 'OBSTACLE_HOLD'
      );
      if (!target) {
        const msg = `Drone ${payload.drone_id ?? ''} is not active`;
        this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: false, message: msg, timestamp: nowTs };
        this.emitSwarmStateJson();
        return { ok: false, detail: msg };
      }
      this.landingDrone = target.namespace;
      this.singleLandTouchdownSec = 0;
      target.status = 'LANDING';
      target.faultMode = 'none';
      target.faultReason = null;
      target.faultStartSec = null;
      this.suspectDrone = null;
      this.earlyProximityTriggered = false;
      target.cmdPos = { x: target.pos.x, y: target.pos.y, z: target.pos.z };
      target.landStartZ = target.pos.z;
      target.landStartVz = Math.min(0, target.vel.z);
      target.landDuration = computeSafeLandDurationSim(target.pos.z, 0.04);
      this.drones.forEach((d) => {
        if (d.namespace !== target.namespace && d.status !== 'EVICTED' && d.status !== 'LANDED') {
          d.cmdPos = { x: d.pos.x, y: d.pos.y, z: d.pos.z };
          d.cmdVel = { x: 0, y: 0, z: 0 };
        }
      });
      const msg = `Soft-landing ${target.namespace}; survivors holding stationary hover`;
      this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: true, message: msg, timestamp: nowTs };
      this.pushEvent('LAND_DRONE', target.namespace, msg);
      this.setShState('SINGLE_LAND_HOLD', `${this.shState} -> SINGLE_LAND_HOLD (${target.namespace})`);
      this.emitSwarmStateJson();
      return { ok: true, detail: msg };
    }

    if (action === 'CONFIRM_FLOOR_CLEAR') {
      const targetNsList = payload.drone_id
        ? [payload.drone_id]
        : Array.from(this.obstacleHoldDrones);
      const cleared: string[] = [];
      for (const ns of targetNsList) {
        if (this.obstacleHoldDrones.has(ns) || ns === this.clearingDrone) {
          this.obstacleHoldDrones.delete(ns);
          this.confirmedGroundedDrones.add(ns);
          const obj = this.drones.find((d) => d.namespace === ns);
          if (obj) {
            obj.status = 'EVICTED';
            obj.armed = false;
            obj.faultMode = 'none';
            obj.pos.z = 0.04;
            obj.vel = { x: 0, y: 0, z: 0 };
          }
          if (!this.evictedRecords.some((r) => r.drone_id === ns)) {
            this.evictedRecords.push({
              drone_id: ns,
              reason: 'operator_confirmed_clear',
              evicted_at: nowTs,
            });
          }
          cleared.push(ns);
        }
      }
      const msg =
        cleared.length > 0
          ? `Operator confirmed floor clear for ${cleared.join(', ')}`
          : 'No obstacle-hold drones awaiting clearance';
      this.lastCmdAck = { cmd_id: payload.cmd_id, action, ok: true, message: msg, timestamp: nowTs };
      this.pushEvent('CONFIRM_FLOOR_CLEAR', cleared[0] ?? null, msg);
      if (this.obstacleHoldDrones.size === 0 && (this.shState === 'OBSTACLE_HOLD' || this.shState === 'KILL_AND_CLEAR')) {
        this.clearingDrone = null;
        const active = this.activeDronesList();
        if (active.length === 0) {
          this.setShState('COMPLETED', 'CONFIRM_FLOOR_CLEAR -> COMPLETED');
        } else {
          active.forEach((d) => {
            d.levelZStart = d.cmdPos.z;
          });
          this.waveAmpGain = 0;
          this.orbitGain = 0;
          this.waveVelGain = 0;
          this.reconfigProgress = 0;
          this.setShState('LEVEL_Z', 'OBSTACLE_HOLD -> LEVEL_Z');
        }
      }
      this.emitSwarmStateJson();
      return { ok: true, detail: msg };
    }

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
        timestamp: nowTs,
      };
      this.evictDroneNow(target, reason);
      return { ok: true, detail: `Evicting ${target.namespace} (${reason})` };
    }

    if (action === 'CANCEL_FAULT') {
      const cleared: string[] = [];
      for (const d of this.drones) {
        if (
          d.status !== 'EVICTED' &&
          d.status !== 'LANDED' &&
          d.status !== 'OBSTACLE_HOLD' &&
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
        const nextWave: SelfHealingFsmState =
          this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE';
        this.suspectDrone = null;
        this.earlyProximityTriggered = false;
        this.waveAmpGain = 1;
        this.orbitGain = this.mode === 'line_wave' ? 0 : 1;
        this.waveVelGain = 1;
        this.setShState(nextWave, `Operator CANCEL_FAULT -> ${nextWave}`);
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
        timestamp: nowTs,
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

  public injectMockTumbleKill(): string {
    const active = this.activeDronesList();
    if (active.length === 0) return 'No active drones remaining.';
    const pick = active.length >= 2 ? active[1] : active[0];
    pick.faultMode = 'tumble_kill';
    this.dispatchSwarmCommand({
      cmd_id: `mock_tumble_${Date.now()}`,
      action: 'KILL_DRONE',
      drone_id: pick.namespace,
      reason: 'tumble_kill_branch_b',
    });
    return `Triggered Branch B (tumble_kill) on ${pick.namespace} -> drop + odom vanish -> 1.5s ballistic wait -> N-1`;
  }

  public injectMockIgnoreKill(): string {
    const active = this.activeDronesList();
    if (active.length === 0) return 'No active drones remaining.';
    const pick = active.length >= 2 ? active[1] : active[0];
    pick.faultMode = 'ignore_kill';
    this.dispatchSwarmCommand({
      cmd_id: `mock_ignore_${Date.now()}`,
      action: 'KILL_DRONE',
      drone_id: pick.namespace,
      reason: 'ignore_kill_branch_c',
    });
    return `Triggered Branch C (ignore_kill) on ${pick.namespace} -> hovers after 2.0s -> OBSTACLE_HOLD`;
  }

  public freezeNextActiveDrone(): string {
    const active = this.activeDronesList();
    if (active.length === 0) return 'No active drones remaining to freeze.';
    const pick = active.length >= 2 ? active[1] : active[0];
    pick.faultMode = 'freeze_pose';
    pick.vel = { x: 0, y: 0, z: 0 };
    if (this.mode === 'line_wave') {
      if (this.params.lineAxis === 'X') {
        pick.pos = { x: pick.pos.x, y: pick.pos.y + 0.52, z: pick.pos.z };
      } else {
        pick.pos = { x: pick.pos.x + 0.52, y: pick.pos.y, z: pick.pos.z };
      }
    }
    const shrinkLabel =
      this.mode === 'line_wave' ? 'Line Length Shrink' : 'Ring Radius Shrink';
    return `Froze ${pick.namespace} off-setpoint -> 3.0s Fly-Grace (+0.45m proximity guard) + 3.0s Hover-Wait -> Auto-Evict & ${shrinkLabel}`;
  }

  public dropNextActiveDroneOdom(): string {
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
        this.estopActive = false;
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
        if (
          this.evictedRecords.length > 0 ||
          this.shState === 'COMPLETED' ||
          this.shState === 'GLOBAL_FAILSAFE'
        ) {
          this.evictedRecords = [];
          this.suspectDrone = null;
          this.earlyProximityTriggered = false;
          this.rebuildFleet(false);
        }
        this.estopActive = false;
        this.drones.forEach((d) => {
          if (d.status !== 'EVICTED') d.armed = true;
        });
        this.frozen = false;
        this.setShState('TAKEOFF', 'WAITING_ODOM -> TAKEOFF');
        return { ok: true, detail: 'Transitioned FSM -> TAKEOFF' };

      case 'align':
        this.frozen = false;
        this.estopActive = false;
        if (this.mode === 'line_wave') {
          this.seedLineReconfig();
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
          this.estopActive = false;
          this.rebuildFleet(true);
          this.pushEvent(
            'SWARM_RESET',
            null,
            `Reset mock fleet to full nominal ${this.mode === 'line_wave' ? 'line' : 'ring'}`
          );
        } else {
          this.frozen = false;
          this.estopActive = false;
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
        this.suspectDrone = null;
        this.earlyProximityTriggered = false;
        this.drones.forEach((d) => {
          if (d.status !== 'EVICTED') {
            d.cmdPos = { x: d.pos.x, y: d.pos.y, z: d.pos.z };
            d.landStartZ = d.pos.z;
            d.landStartVz = Math.min(0, d.vel.z);
            d.landDuration = computeSafeLandDurationSim(d.pos.z, 0.04);
          }
        });
        this.setShState('LAND', `${this.shState} -> LAND (monotonic zero-bounce descent)`);
        this.emitSwarmStateJson();
        return {
          ok: true,
          detail: 'Monotonic velocity-limited zero-bounce Safe Land initiated (<= 0.32 m/s)',
        };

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
        this.estopActive = true;
        this.suspectDrone = null;
        this.earlyProximityTriggered = false;
        this.drones.forEach((d) => {
          d.armed = false;
          d.pos.z = 0.03;
          d.vel = { x: 0, y: 0, z: 0 };
          d.cmdVel = { x: 0, y: 0, z: 0 };
        });
        this.frozen = false;
        this.pushEvent(
          'REMOTE_ESTOP',
          null,
          'Remote E-Stop latched; halted active setpoints across all drones'
        );
        this.setShState('GLOBAL_FAILSAFE', 'REMOTE_ESTOP -> GLOBAL_FAILSAFE');
        this.emitSwarmStateJson();
        return {
          ok: true,
          detail: 'REMOTE E-STOP LATCHED — Immediate motor kill & setpoint halt across all drones',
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

  private seedLineReconfig(): void {
    const active = this.activeDronesList();
    const spacing = computeLineSpacingSim(
      this.params.lineSpacing,
      this.params.dSafe
    );
    this.targetLineLength = computeTargetLineLengthSim(active.length, spacing);
    const { slotOffsets, targetXY, phaseOffsets } = solveLineContractionSlotsSim(
      active,
      this.params.lineAxis,
      spacing
    );
    active.forEach((d) => {
      const tgt = targetXY.get(d.namespace) ?? { x: 0, y: 0 };
      d.lineStartX = d.cmdPos.x;
      d.lineStartY = d.cmdPos.y;
      d.lineTargetX = tgt.x;
      d.lineTargetY = tgt.y;
      d.lineOffset = slotOffsets.get(d.namespace) ?? 0;
      d.phi = phaseOffsets.get(d.namespace) ?? 0;
    });
    this.reconfigProgress = 0;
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

    const spacing = computeLineSpacingSim(
      this.params.lineSpacing,
      this.params.dSafe
    );
    const dronesDict: Record<string, SwarmDroneReportItem> = {};
    for (const d of this.drones) {
      const ageMs = Math.round(Math.max(0, this.simClockSec - d.lastOdomSec) * 1000);
      if (
        d.status === 'EVICTED' ||
        d.status === 'LANDED' ||
        d.status === 'OBSTACLE_HOLD'
      ) {
        dronesDict[d.namespace] = {
          status: d.status,
          slot_angle_deg: null,
          slot_line_offset_m: null,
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
          slot_angle_deg:
            this.mode === 'circle_wave' ? Number(deg.toFixed(2)) : null,
          slot_line_offset_m:
            this.mode === 'line_wave' ? Number(d.lineOffset.toFixed(4)) : null,
          wave_phase_deg: Number(((d.phi * 180) / Math.PI).toFixed(2)),
          tracking_error_m: Number(err.toFixed(4)),
          odom_age_ms: ageMs,
        };
      }
    }

    const missingOdom = this.drones
      .filter((d) => d.faultMode === 'drop_odom' && d.status !== 'EVICTED')
      .map((d) => d.namespace);
    const effTWave = this.params.tWave / Math.max(0.25, this.speedScaleCurrent);
    const effTRot = this.params.tRot / Math.max(0.25, this.speedScaleCurrent);

    return {
      timestamp: Number((1795810000 + this.simClockSec).toFixed(3)),
      fsm_state: this.shState,
      estop_active: this.estopActive,
      task_mode: this.mode,
      hover_frozen: this.frozen,
      enable_self_healing: true,
      wait_for_start_cmd: true,
      missing_odom_drones: missingOdom,
      landing_drone: this.landingDrone,
      landed_drones: Array.from(this.landedDrones),
      confirmed_grounded_drones: Array.from(this.confirmedGroundedDrones),
      obstacle_hold_drones: Array.from(this.obstacleHoldDrones),
      proximity_mode: this.mode === 'circle_wave' ? '2d_xy' : '3d_euclidean',
      d_safe_active_m: Number(Math.max(0.35, this.params.dSafe).toFixed(3)),
      floor_z_threshold_m: this.floorZThresholdM,
      active_drones: active.map((d) => d.namespace),
      evicted_drones: [...this.evictedRecords],
      formation: {
        formation_type:
          this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE',
        center_xy: [0, 0],
        z_base: Number(this.params.zBase.toFixed(3)),
        amplitude: Number(this.params.amplitude.toFixed(3)),
        current_radius:
          this.mode === 'circle_wave'
            ? Number(this.currentRadius.toFixed(4))
            : 0,
        target_radius:
          this.mode === 'circle_wave'
            ? Number(this.targetRadius.toFixed(4))
            : 0,
        line_spacing_m: Number(spacing.toFixed(4)),
        current_line_length_m:
          this.mode === 'line_wave'
            ? Number(this.currentLineLength.toFixed(4))
            : 0,
        target_line_length_m:
          this.mode === 'line_wave'
            ? Number(this.targetLineLength.toFixed(4))
            : 0,
        line_axis_deg: this.params.lineAxis === 'Y' ? 90 : 0,
        angular_spacing_deg: Number(spacingDeg.toFixed(2)),
        wave_envelope: Number(this.waveAmpGain.toFixed(4)),
        orbit_envelope: Number(this.orbitGain.toFixed(4)),
        reconfig_progress: Number(this.reconfigProgress.toFixed(4)),
        speed_scale_current: Number(this.speedScaleCurrent.toFixed(4)),
        speed_scale_target: Number(this.speedScaleTarget.toFixed(4)),
        effective_t_wave: Number(effTWave.toFixed(3)),
        effective_t_rot: Number(effTRot.toFixed(3)),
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
      (this.params.tWave > 0.1 ? (2 * Math.PI) / this.params.tWave : 1.0) *
      this.speedScaleCurrent;
    const omegaR =
      (this.params.tRot > 0.1 ? (2 * Math.PI) / this.params.tRot : 0.52) *
      this.speedScaleCurrent;

    if (this.speedRampElapsedSec < this.speedRampSec) {
      this.speedRampElapsedSec = Math.min(
        this.speedRampSec,
        this.speedRampElapsedSec + dt
      );
      const { s } = quinticProfile(
        this.speedRampElapsedSec / this.speedRampSec,
        this.speedRampSec
      );
      this.speedScaleCurrent =
        this.speedRampStartScale +
        (this.speedScaleTarget - this.speedRampStartScale) * s;
    } else {
      this.speedScaleCurrent = this.speedScaleTarget;
    }

    const active = this.activeDronesList();
    const activeWaveState: SelfHealingFsmState =
      this.mode === 'line_wave' ? 'LINE_WAVE' : 'CIRCULAR_WAVE';

    // 1. Evaluate per-drone fault detection identically across BOTH Line Wave and Circular Wave
    // (exempting WAITING_ODOM, READY_TO_START, SINGLE_LAND_HOLD, OBSTACLE_HOLD, LAND, COMPLETED, GLOBAL_FAILSAFE)
    if (
      this.shState !== 'WAITING_ODOM' &&
      this.shState !== 'READY_TO_START' &&
      this.shState !== 'SINGLE_LAND_HOLD' &&
      this.shState !== 'OBSTACLE_HOLD' &&
      this.shState !== 'KILL_AND_CLEAR' &&
      this.shState !== 'LAND' &&
      this.shState !== 'COMPLETED' &&
      this.shState !== 'GLOBAL_FAILSAFE'
    ) {
      for (const d of active) {
        if (d.namespace === this.landingDrone) continue;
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

    // 2. Step deterministic unified self-healing FSM
    if (this.shState === 'WAITING_ODOM') {
      active.forEach((d) => {
        d.cmdPos = { x: d.pos.x, y: d.pos.y, z: 0.05 };
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
      if (stageElapsed >= 0.4) {
        this.setShState('READY_TO_START', 'WAITING_ODOM -> READY_TO_START');
      }
    } else if (this.shState === 'READY_TO_START') {
      active.forEach((d) => {
        d.cmdPos = { x: d.pos.x, y: d.pos.y, z: 0.05 };
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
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
          this.seedLineReconfig();
          this.setShState('ALIGN_LINE', 'TAKEOFF -> ALIGN_LINE');
        } else {
          this.seedPolarReconfig(2.2);
          this.setShState('ALIGN_CIRCLE', 'TAKEOFF -> ALIGN_CIRCLE');
        }
      }
    } else if (this.shState === 'ALIGN_LINE') {
      const { s, dsDt } = quinticProfile(stageElapsed / 2.2, 2.2);
      this.reconfigProgress = Math.min(1, stageElapsed / 2.2);
      const ux = this.params.lineAxis === 'X' ? 1 : 0;
      const uy = this.params.lineAxis === 'Y' ? 1 : 0;
      let minProj = Infinity;
      let maxProj = -Infinity;
      active.forEach((d) => {
        const dx = d.lineTargetX - d.lineStartX;
        const dy = d.lineTargetY - d.lineStartY;
        const xNow = d.lineStartX + dx * s;
        const yNow = d.lineStartY + dy * s;
        const proj = xNow * ux + yNow * uy;
        if (proj < minProj) minProj = proj;
        if (proj > maxProj) maxProj = proj;
        d.cmdPos = { x: xNow, y: yNow, z: this.params.zBase };
        d.cmdVel = { x: dx * dsDt, y: dy * dsDt, z: 0 };
      });
      this.currentLineLength =
        active.length >= 2 && Number.isFinite(maxProj - minProj)
          ? Math.max(0, maxProj - minProj)
          : 0;
      if (stageElapsed >= 2.2) {
        this.currentLineLength = this.targetLineLength;
        this.reconfigProgress = 1;
        this.wavePhaseRad = 0;
        this.rampInElapsedSec = 0;
        this.setShState('LINE_WAVE', 'ALIGN_LINE -> LINE_WAVE');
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
        this.reconfigProgress = 1;
        this.wavePhaseRad = 0;
        this.rampInElapsedSec = 0;
        this.setShState('CIRCULAR_WAVE', 'ALIGN_CIRCLE -> CIRCULAR_WAVE');
      }
    } else if (
      this.shState === 'CIRCULAR_WAVE' ||
      this.shState === 'LINE_WAVE' ||
      this.shState === 'FAULT_FLY_GRACE'
    ) {
      if (
        (this.shState === 'CIRCULAR_WAVE' || this.shState === 'LINE_WAVE') &&
        suspects.length > 0
      ) {
        this.suspectDrone = suspects[0].namespace;
        this.earlyProximityTriggered = false;
        this.pushEvent(
          'FAULT_DETECTED',
          this.suspectDrone,
          `${this.suspectDrone} entered FAULT_FLY_GRACE (${suspects[0].faultReason})`
        );
        this.setShState(
          'FAULT_FLY_GRACE',
          `${this.shState} -> FAULT_FLY_GRACE (suspect=${this.suspectDrone})`
        );
      }

      if (this.shState === 'FAULT_FLY_GRACE') {
        if (suspects.length === 0) {
          this.suspectDrone = null;
          this.setShState(
            activeWaveState,
            `FAULT_FLY_GRACE -> ${activeWaveState}`
          );
        } else {
          const sus =
            suspects.find((s) => s.namespace === this.suspectDrone) ?? suspects[0];
          this.suspectDrone = sus.namespace;
          const fElapsed =
            sus.faultStartSec !== null
              ? this.simClockSec - sus.faultStartSec
              : stageElapsed;
          const proximityRisk = active.some((other) => {
            if (other.namespace === sus.namespace) return false;
            if (this.confirmedGroundedDrones.has(other.namespace)) return false;
            if (this.mode === 'circle_wave') {
              return (
                Math.hypot(other.pos.x - sus.pos.x, other.pos.y - sus.pos.y) <
                0.45
              );
            }
            return (
              sus.pos.z >= 0.35 &&
              Math.hypot(
                other.pos.x - sus.pos.x,
                other.pos.y - sus.pos.y,
                other.pos.z - sus.pos.z
              ) < 0.45
            );
          });
          if (proximityRisk) {
            this.earlyProximityTriggered = true;
            this.brakeAlphaStart = this.waveAmpGain;
            this.brakeBetaStart = this.orbitGain;
            this.brakeGammaStart = this.waveVelGain;
            this.pushEvent(
              'EARLY_PROXIMITY_HOLD',
              sus.namespace,
              `Active drone < 0.45m of ${sus.namespace}; cutting FAULT_FLY_GRACE short`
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
        this.shState === 'LINE_WAVE' ||
        this.shState === 'FAULT_FLY_GRACE'
      ) {
        let dAlphaDt = 0;
        if (this.rampInElapsedSec < 2.0) {
          if (!this.frozen) {
            this.rampInElapsedSec = Math.min(2.0, this.rampInElapsedSec + dt);
          }
          const { s, dsDt } = quinticProfile(this.rampInElapsedSec / 2.0, 2.0);
          this.waveAmpGain = s;
          this.orbitGain = this.mode === 'line_wave' ? 0 : s;
          this.waveVelGain = s;
          dAlphaDt = this.frozen ? 0 : dsDt;
        } else {
          this.waveAmpGain = 1;
          this.orbitGain = this.mode === 'line_wave' ? 0 : 1;
          this.waveVelGain = 1;
        }
        const effRot =
          this.mode === 'line_wave' || this.frozen ? 0 : this.orbitGain * omegaR;
        const effWave = this.frozen ? 0 : this.waveVelGain * omegaW;
        this.wavePhaseRad += effWave * dt;
        active.forEach((d) => {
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
          if (this.mode === 'line_wave') {
            d.cmdPos = {
              x: d.lineTargetX,
              y: d.lineTargetY,
              z,
            };
            d.cmdVel = { x: 0, y: 0, z: vz };
          } else {
            d.psi += effRot * dt;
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
          }
        });
      }
    } else if (this.shState === 'FAULT_HOVER_WAIT') {
      if (suspects.length === 0) {
        this.suspectDrone = null;
        this.setShState(
          activeWaveState,
          `FAULT_HOVER_WAIT -> ${activeWaveState}`
        );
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
          this.orbitGain =
            this.mode === 'line_wave' ? 0 : this.brakeBetaStart * (1 - s);
          this.waveVelGain = this.brakeGammaStart * (1 - s);
        } else {
          this.waveAmpGain = this.brakeAlphaStart;
          this.orbitGain = 0;
          this.waveVelGain = 0;
        }
        const effRot = this.mode === 'line_wave' ? 0 : this.orbitGain * omegaR;
        const effWave = this.waveVelGain * omegaW;
        this.wavePhaseRad += effWave * dt;
        active.forEach((d) => {
          const arg = this.wavePhaseRad + d.phi;
          const z =
            this.params.zBase +
            this.waveAmpGain * this.params.amplitude * Math.sin(arg);
          const vz =
            this.waveAmpGain *
            this.params.amplitude *
            effWave *
            Math.cos(arg);
          if (this.mode === 'line_wave') {
            d.cmdPos = { x: d.lineTargetX, y: d.lineTargetY, z };
            d.cmdVel = { x: 0, y: 0, z: vz };
          } else {
            d.psi += effRot * dt;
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
          }
        });
      }
    } else if (this.shState === 'KILL_AND_CLEAR') {
      active.forEach((d) => {
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
      const clearedObj = this.drones.find(
        (d) => d.namespace === this.clearingDrone
      );
      const killElapsed =
        this.killIssuedSec !== null
          ? Math.max(0, this.simClockSec - this.killIssuedSec)
          : stageElapsed;

      if (!clearedObj) {
        if (stageElapsed >= this.clearanceMinSec) {
          active.forEach((d) => {
            d.levelZStart = d.cmdPos.z;
          });
          this.waveAmpGain = 0;
          this.orbitGain = 0;
          this.waveVelGain = 0;
          this.reconfigProgress = 0;
          this.setShState('LEVEL_Z', 'KILL_AND_CLEAR -> LEVEL_Z');
        }
      } else if (clearedObj.faultMode === 'ignore_kill') {
        if (
          clearedObj.pos.z <= this.floorZThresholdM &&
          Math.abs(clearedObj.vel.z) <= this.floorVzThresholdMps
        ) {
          this.floorConfirmTimerSec += dt;
        } else {
          this.floorConfirmTimerSec = 0;
        }
        if (this.floorConfirmTimerSec >= this.floorConfirmSec) {
          this.confirmedGroundedDrones.add(clearedObj.namespace);
          clearedObj.status = 'EVICTED';
          clearedObj.armed = false;
          this.pushEvent(
            'KILL_BRANCH_A',
            clearedObj.namespace,
            `Branch A confirmed floor clearance for ${clearedObj.namespace}`
          );
          active.forEach((d) => {
            d.levelZStart = d.cmdPos.z;
          });
          this.waveAmpGain = 0;
          this.orbitGain = 0;
          this.waveVelGain = 0;
          this.reconfigProgress = 0;
          this.setShState('LEVEL_Z', 'KILL_AND_CLEAR (Branch A) -> LEVEL_Z');
        } else if (killElapsed >= this.killAirborneTimeoutSec) {
          clearedObj.status = 'OBSTACLE_HOLD';
          this.obstacleHoldDrones.add(clearedObj.namespace);
          this.pushEvent(
            'OBSTACLE_HOLD',
            clearedObj.namespace,
            `Branch C: ${clearedObj.namespace} ignored KILL (> ${this.floorZThresholdM.toFixed(2)}m) — 2D XY pillar active`
          );
          this.setShState(
            'OBSTACLE_HOLD',
            `KILL_AND_CLEAR (Branch C) -> OBSTACLE_HOLD (${clearedObj.namespace})`
          );
        }
      } else if (
        clearedObj.faultMode === 'tumble_kill' ||
        clearedObj.faultMode === 'drop_odom'
      ) {
        if (killElapsed >= this.killBallisticWaitSec) {
          this.confirmedGroundedDrones.add(clearedObj.namespace);
          this.pushEvent(
            'KILL_BRANCH_B',
            clearedObj.namespace,
            `Branch B ballistic impact wait (${this.killBallisticWaitSec.toFixed(2)}s) complete for ${clearedObj.namespace}`
          );
          active.forEach((d) => {
            d.levelZStart = d.cmdPos.z;
          });
          this.waveAmpGain = 0;
          this.orbitGain = 0;
          this.waveVelGain = 0;
          this.reconfigProgress = 0;
          this.setShState('LEVEL_Z', 'KILL_AND_CLEAR (Branch B) -> LEVEL_Z');
        }
      } else {
        if (
          clearedObj.pos.z <= this.floorZThresholdM &&
          Math.abs(clearedObj.vel.z) <= this.floorVzThresholdMps
        ) {
          this.floorConfirmTimerSec += dt;
        } else {
          this.floorConfirmTimerSec = 0;
        }
        if (
          stageElapsed >= this.clearanceMinSec &&
          this.floorConfirmTimerSec >= this.floorConfirmSec
        ) {
          this.confirmedGroundedDrones.add(clearedObj.namespace);
          this.pushEvent(
            'KILL_BRANCH_A',
            clearedObj.namespace,
            `Branch A confirmed floor touchdown (z<=${this.floorZThresholdM.toFixed(2)}m) for ${clearedObj.namespace}`
          );
          active.forEach((d) => {
            d.levelZStart = d.cmdPos.z;
          });
          this.waveAmpGain = 0;
          this.orbitGain = 0;
          this.waveVelGain = 0;
          this.reconfigProgress = 0;
          this.setShState('LEVEL_Z', 'KILL_AND_CLEAR (Branch A) -> LEVEL_Z');
        }
      }
    } else if (this.shState === 'OBSTACLE_HOLD') {
      active.forEach((d) => {
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
    } else if (this.shState === 'SINGLE_LAND_HOLD') {
      const target = this.drones.find(
        (d) => d.namespace === this.landingDrone
      );
      if (!target) {
        this.landingDrone = null;
        this.setShState('LEVEL_Z', 'SINGLE_LAND_HOLD -> LEVEL_Z');
      } else {
        const survivors = active.filter((d) => d.namespace !== target.namespace);
        survivors.forEach((d) => {
          d.cmdVel = { x: 0, y: 0, z: 0 };
        });
        const { z, vz } = evalSafeLandZVzSim(
          target.landStartZ,
          target.landStartVz,
          0.04,
          stageElapsed,
          target.landDuration
        );
        target.cmdPos = {
          x: target.cmdPos.x,
          y: target.cmdPos.y,
          z,
        };
        target.cmdVel = { x: 0, y: 0, z: vz };

        if (
          target.pos.z <= this.floorZThresholdM &&
          Math.abs(target.vel.z) <= this.floorVzThresholdMps
        ) {
          this.singleLandTouchdownSec += dt;
        } else {
          this.singleLandTouchdownSec = 0;
        }

        if (
          this.singleLandTouchdownSec >= this.floorConfirmSec ||
          stageElapsed >= target.landDuration + 0.35
        ) {
          target.status = 'LANDED';
          target.armed = false;
          target.pos.z = 0.04;
          target.vel = { x: 0, y: 0, z: 0 };
          this.landedDrones.add(target.namespace);
          this.confirmedGroundedDrones.add(target.namespace);
          this.landingDrone = null;
          this.pushEvent(
            'DRONE_LANDED',
            target.namespace,
            `${target.namespace} landed safely on floor pad; reconfiguring survivors`
          );
          if (survivors.length === 0) {
            this.setShState('COMPLETED', 'SINGLE_LAND_HOLD -> COMPLETED');
          } else {
            survivors.forEach((d) => {
              d.levelZStart = d.cmdPos.z;
            });
            this.waveAmpGain = 0;
            this.orbitGain = 0;
            this.waveVelGain = 0;
            this.reconfigProgress = 0;
            this.setShState(
              'LEVEL_Z',
              `SINGLE_LAND_HOLD (${target.namespace} LANDED) -> LEVEL_Z`
            );
          }
        }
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
        if (this.mode === 'line_wave') {
          this.seedLineReconfig();
          this.setShState(
            'RECONFIG_XY',
            `LEVEL_Z -> RECONFIG_XY (L_target=${this.targetLineLength.toFixed(2)}m, N=${active.length})`
          );
        } else {
          this.seedPolarReconfig(this.reconfigDuration);
          this.setShState(
            'RECONFIG_XY',
            `LEVEL_Z -> RECONFIG_XY (R_target=${this.targetRadius.toFixed(2)}m, N=${active.length})`
          );
        }
      }
    } else if (this.shState === 'RECONFIG_XY') {
      const { s, dsDt } = quinticProfile(
        stageElapsed / this.reconfigDuration,
        this.reconfigDuration
      );
      this.reconfigProgress = Math.min(1, stageElapsed / this.reconfigDuration);
      if (this.mode === 'line_wave') {
        const ux = this.params.lineAxis === 'X' ? 1 : 0;
        const uy = this.params.lineAxis === 'Y' ? 1 : 0;
        let minProj = Infinity;
        let maxProj = -Infinity;
        active.forEach((d) => {
          const dx = d.lineTargetX - d.lineStartX;
          const dy = d.lineTargetY - d.lineStartY;
          const xNow = d.lineStartX + dx * s;
          const yNow = d.lineStartY + dy * s;
          const proj = xNow * ux + yNow * uy;
          if (proj < minProj) minProj = proj;
          if (proj > maxProj) maxProj = proj;
          d.cmdPos = { x: xNow, y: yNow, z: this.params.zBase };
          d.cmdVel = { x: dx * dsDt, y: dy * dsDt, z: 0 };
        });
        this.currentLineLength =
          active.length >= 2 && Number.isFinite(maxProj - minProj)
            ? Math.max(0, maxProj - minProj)
            : 0;
        if (stageElapsed >= this.reconfigDuration) {
          this.currentLineLength = this.targetLineLength;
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
              `Synchronized ${active.length}-drone line wave at L=${this.currentLineLength.toFixed(2)}m`
            );
            this.setShState(
              'LINE_WAVE',
              `RECONFIG_XY -> LINE_WAVE (N=${active.length}, L=${this.currentLineLength.toFixed(2)}m)`
            );
          }
        }
      } else {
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
      }
    } else if (this.shState === 'DEGRADED_HOVER') {
      active.forEach((d) => {
        d.cmdPos = { x: 0, y: 0, z: this.params.zBase };
        d.cmdVel = { x: 0, y: 0, z: 0 };
      });
    } else if (this.shState === 'LAND') {
      let maxDur = 2.5;
      active.forEach((d) => {
        if (d.landDuration > maxDur) maxDur = d.landDuration;
        const { z, vz } = evalSafeLandZVzSim(
          d.landStartZ,
          d.landStartVz,
          0.04,
          stageElapsed,
          d.landDuration
        );
        d.cmdPos = {
          x: d.cmdPos.x,
          y: d.cmdPos.y,
          z,
        };
        d.cmdVel = { x: 0, y: 0, z: vz };
      });
      if (stageElapsed >= maxDur) {
        active.forEach((d) => {
          d.armed = false;
          d.status = 'LANDED';
          d.pos.z = 0.04;
          d.vel = { x: 0, y: 0, z: 0 };
          this.landedDrones.add(d.namespace);
          this.confirmedGroundedDrones.add(d.namespace);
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

      if (sim.faultMode === 'tumble_kill') {
        if (sim.pos.z > 0.9) {
          const prevZ = sim.pos.z;
          sim.pos.z = Math.max(0.88, prevZ - 1.2 * dt);
          sim.vel = { x: 0, y: 0, z: -1.2 };
        } else {
          sim.faultMode = 'drop_odom';
          sim.vel = { x: 0, y: 0, z: -1.2 };
          sim.pos.z = Math.max(0.04, sim.pos.z - 1.5 * dt);
        }
      } else if (
        sim.status === 'OBSTACLE_HOLD' ||
        (sim.faultMode === 'ignore_kill' && this.clearingDrone === sim.namespace)
      ) {
        // Unverified airborne obstacle ignores kill and stays hovering with gentle noise
        const seed = now * 0.002 + i;
        sim.pos = {
          x: sim.pos.x + 0.0002 * Math.sin(seed),
          y: sim.pos.y + 0.0002 * Math.cos(seed),
          z: Math.max(1.25, sim.pos.z),
        };
        sim.vel = { x: 0, y: 0, z: 0 };
      } else if (sim.status === 'LANDED') {
        sim.pos.z = 0.04;
        sim.vel = { x: 0, y: 0, z: 0 };
      } else if (sim.status === 'EVICTED') {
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

      // Publish target pose & cmd_vel ONLY when not in E-Stop, Waiting/Ready, or dead/landed/obstacle state
      if (
        !this.estopActive &&
        this.shState !== 'WAITING_ODOM' &&
        this.shState !== 'READY_TO_START' &&
        sim.status !== 'EVICTED' &&
        sim.status !== 'LANDED' &&
        sim.status !== 'OBSTACLE_HOLD'
      ) {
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
