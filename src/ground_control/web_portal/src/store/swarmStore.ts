import { create } from 'zustand';
import {
  DEFAULT_FORMATION_PARAMS,
  MAX_EVENT_LOGS,
  SAFETY_THRESHOLDS,
} from '../config/constants';
import {
  buildVideoHealthUrl,
  buildVideoTopicsUrl,
  clearPersistedTopicConfig,
  getPresetConfig,
  loadPersistedTopicConfig,
  resolveTopicTemplate,
  savePersistedTopicConfig,
  scaleDroneSlotsInConfig,
} from '../config/topicConfig';
import { FlightTelemetryRecorder } from '../services/flightRecorder';
import { MockSwarmSimulator } from '../services/mockSimulator';
import { ConfigurableTopicAdapter } from '../services/topicAdapter';
import { RosWebSocketClient } from '../services/wsClient';
import {
  computeRecommendedMinRadius,
  evaluateSwarmTelemetry,
  runPreFlightValidation,
} from './analytics';
import { telemetryBuffer } from './telemetryBuffer';
import type {
  ArmedSafetyGuardState,
  CommandActionKey,
  CommandBannerFeedback,
  DataSourceMode,
  DroneLiveSnapshot,
  EventCategory,
  EventSeverity,
  FlightSampleRow,
  FormationParams,
  FsmStage,
  GuardedTransitionIntent,
  LineProjectionPlane,
  OverlayVisibility,
  PostFlightSummary,
  PreFlightReport,
  ProfileId,
  SwarmKpiSummary,
  SwarmSelfHealingSnapshot,
  SwarmTaskMode,
  SystemEventLog,
  TopicConfig,
  TopicRuntimeStats,
  TransitionState,
  VideoHealthSnapshot,
  VideoTopicEntry,
  VizTabMode,
  WsServiceEntry,
  WsTopicEntry,
} from '../types/swarm';

function formatClockNow(): string {
  const d = new Date();
  const hh = String(d.getHours()).padStart(2, '0');
  const mm = String(d.getMinutes()).padStart(2, '0');
  const ss = String(d.getSeconds()).padStart(2, '0');
  const ms = String(d.getMilliseconds()).padStart(3, '0').slice(0, 2);
  return `${hh}:${mm}:${ss}.${ms}`;
}

function sleepMs(ms: number): Promise<void> {
  return new Promise((resolve) => window.setTimeout(resolve, Math.max(0, ms)));
}

let eventCounter = 1;

function createEventItem(
  category: EventCategory,
  severity: EventSeverity,
  title: string,
  detail: string
): SystemEventLog {
  return {
    id: `evt_${eventCounter++}`,
    timestampMs: Date.now(),
    timeFormatted: formatClockNow(),
    category,
    severity,
    title,
    detail,
  };
}

const IDLE_TRANSITION_STATE: TransitionState = {
  active: false,
  phase: 'idle',
  title: '',
  detail: '',
  progressPct: 0,
  startedAtMs: 0,
};

const CLOSED_SAFETY_GUARD: ArmedSafetyGuardState = {
  open: false,
  armedDroneLabels: [],
  targetSummary: '',
  intent: null,
};

function describeTransitionTarget(
  intent: GuardedTransitionIntent,
  currentMode: SwarmTaskMode
): string {
  if (intent.kind === 'switch_formation') {
    return intent.nextMode === 'line_wave'
      ? 'Task 1: Line Wave'
      : 'Task 2: Circular Wave';
  }
  if (intent.kind === 'switch_source') {
    return intent.nextSource === 'mock' ? 'Mock Simulator Mode' : 'Live ROS 2 WebSocket Mode';
  }
  return `Clean Session Restart (${currentMode === 'line_wave' ? 'Task 1: Line Wave' : 'Task 2: Circular Wave'})`;
}

export interface SwarmStoreState {
  sourceMode: DataSourceMode;
  activeMode: SwarmTaskMode;
  vizTab: VizTabMode;
  linePlane: LineProjectionPlane;
  fleetViewOverride: 'auto' | 'cards' | 'table';
  overlays: OverlayVisibility;

  topicConfig: TopicConfig;
  formationParams: FormationParams;

  wsConnected: boolean;
  wsReconnecting: boolean;
  wsHz: number;
  discoveredTopics: WsTopicEntry[];
  discoveredServices: WsServiceEntry[];
  videoTopics: VideoTopicEntry[];
  videoHealth: VideoHealthSnapshot | null;
  selectedCameraTopic: string;
  cameraFps: 15 | 24 | 30;
  cameraReconnectNonce: number;

  fsmStage: FsmStage | null;
  rawFsmText: string | null;
  swarmState: SwarmSelfHealingSnapshot | null;
  hoverFrozen: boolean;
  cycleCurrent: number | null;
  flightElapsedSec: number | null;

  drones: DroneLiveSnapshot[];
  kpis: SwarmKpiSummary;
  preFlightReport: PreFlightReport;
  topicStats: TopicRuntimeStats[];
  inspectorPaused: boolean;

  events: SystemEventLog[];
  totalFaultAlertCount: number;
  commandBanner: CommandBannerFeedback | null;

  transitionState: TransitionState;
  safetyGuard: ArmedSafetyGuardState;

  isRecordingCsv: boolean;
  recordingElapsedSec: number;
  lastRecordedRows: FlightSampleRow[];
  postFlightSummary: PostFlightSummary | null;

  preFlightOpen: boolean;
  configDrawerOpen: boolean;
  topicsDrawerOpen: boolean;
  postFlightModalOpen: boolean;

  initializeRuntime: () => () => void;
  setSourceMode: (mode: DataSourceMode) => void;
  setActiveMode: (mode: SwarmTaskMode) => void;
  requestSourceSwitch: (mode: DataSourceMode) => void;
  requestModeSwitch: (mode: SwarmTaskMode) => void;
  requestSessionRestart: () => void;
  cancelSafetyGuard: () => void;
  confirmSafetyGuardAndSwitch: () => void;
  forceClearTransitionOverlay: () => void;

  setVizTab: (tab: VizTabMode) => void;
  setLinePlane: (plane: LineProjectionPlane) => void;
  setFleetViewOverride: (view: 'auto' | 'cards' | 'table') => void;
  toggleOverlay: (key: keyof OverlayVisibility) => void;

  setSelectedCameraTopic: (topic: string) => void;
  setCameraFps: (fps: 15 | 24 | 30) => void;
  reconnectCamera: () => void;

  selectProfilePreset: (profileId: Exclude<ProfileId, 'custom'>) => void;
  saveTopicConfig: (nextConfig: TopicConfig) => void;
  resetTopicConfigToDefault: () => void;

  updateFormationParams: (patch: Partial<FormationParams>) => void;
  applyParamsToMockSim: () => void;

  executeCommand: (action: CommandActionKey, droneIndex?: number) => Promise<void>;
  killOrEvictDrone: (droneNamespace: string, reason?: string) => Promise<void>;
  cancelActiveFault: (droneNamespace?: string) => Promise<void>;
  dismissCommandBanner: () => void;

  injectMockDriftSpike: () => void;
  triggerMockProximityBreach: () => void;
  simulateMockLocLoss: () => void;
  injectMockFreezeDrone: () => void;
  injectMockDropOdom: () => void;
  injectMockInstantKill: () => void;

  toggleCsvRecording: () => void;
  clearEvents: () => void;
  setInspectorPaused: (paused: boolean) => void;

  setPreFlightOpen: (open: boolean) => void;
  setConfigDrawerOpen: (open: boolean) => void;
  setTopicsDrawerOpen: (open: boolean) => void;
  setPostFlightModalOpen: (open: boolean) => void;
  getWavePhaseRad: () => number;
}

const initialConfig = loadPersistedTopicConfig();
const initialParams: FormationParams = {
  ...DEFAULT_FORMATION_PARAMS,
  numDrones: initialConfig.drones.length,
};

telemetryBuffer.resetAllForCleanSession(initialConfig.drones);

let runtimeAdapter: ConfigurableTopicAdapter | null = null;
let runtimeWsClient: RosWebSocketClient | null = null;
let runtimeMockSim: MockSwarmSimulator | null = null;
let armedFlightAnchorMs: number | null = null;
let ingestSuspended = false;
let sessionEpoch = 1;
let transitionSeq = 0;
const flightRecorder = new FlightTelemetryRecorder();

const alertLatch = {
  driftIds: new Set<string>(),
  proxPairs: new Set<string>(),
  locLostIds: new Set<string>(),
  seenSwarmEvents: new Set<string>(),
  lastAckCmdId: '',
  geofence: false,
  fov: false,
};

function clearAlertLatches(): void {
  alertLatch.driftIds.clear();
  alertLatch.proxPairs.clear();
  alertLatch.locLostIds.clear();
  alertLatch.seenSwarmEvents.clear();
  alertLatch.lastAckCmdId = '';
  alertLatch.geofence = false;
  alertLatch.fov = false;
}

export const useSwarmStore = create<SwarmStoreState>((set, get) => {
  const pushLog = (
    category: EventCategory,
    severity: EventSeverity,
    title: string,
    detail: string
  ) => {
    const item = createEventItem(category, severity, title, detail);
    set((s) => ({
      events: [item, ...s.events].slice(0, MAX_EVENT_LOGS),
      totalFaultAlertCount:
        category === 'ALERTS' && (severity === 'warn' || severity === 'error')
          ? s.totalFaultAlertCount + 1
          : s.totalFaultAlertCount,
    }));
  };

  /**
   * Deterministic Stop -> Flush -> Restart transition sequence with click-lock
   * concurrency protection and hard failsafe timeout so UI can never deadlock.
   */
  const runAtomicTransition = async (
    intent: GuardedTransitionIntent,
    confirmedArmedEStop: boolean
  ): Promise<void> => {
    const startSnap = get();
    if (startSnap.transitionState.active) return;

    const prevSource = startSnap.sourceMode;
    const nextSource: DataSourceMode =
      intent.kind === 'switch_source' ? intent.nextSource : startSnap.sourceMode;
    const nextMode: SwarmTaskMode =
      intent.kind === 'switch_formation' ? intent.nextMode : startSnap.activeMode;
    const targetDesc = describeTransitionTarget(intent, startSnap.activeMode);

    const mySeq = ++transitionSeq;
    const myEpoch = ++sessionEpoch;
    const startedAtMs = performance.now();

    set({
      safetyGuard: CLOSED_SAFETY_GUARD,
      transitionState: {
        active: true,
        phase: 'stopping',
        title: 'Please wait a few seconds...',
        detail:
          prevSource === 'live' && confirmedArmedEStop
            ? 'Dispatching global E-Stop & halting active swarm...'
            : 'Stopping active swarm & preparing clean transition...',
        progressPct: 24,
        startedAtMs,
      },
    });

    const failsafeTimer = window.setTimeout(() => {
      if (transitionSeq === mySeq) {
        ingestSuspended = false;
        set({ transitionState: IDLE_TRANSITION_STATE });
      }
    }, 3900);

    try {
      // ---------------- PHASE 1: STOP OUTGOING STREAM / SWARM ----------------
      if (prevSource === 'mock') {
        runtimeMockSim?.executeMockCommand('estop');
        runtimeMockSim?.stop();
      } else {
        if (confirmedArmedEStop && runtimeWsClient?.isConnected()) {
          const estopBinding = get().topicConfig.commands.estop;
          const estopTarget = resolveTopicTemplate(estopBinding.targetTemplate);
          const estopPublishable = get().discoveredTopics.some(
            (t) => t.name === estopTarget && t.publishable
          );
          if (estopPublishable) {
            const estopRes = await runtimeWsClient.dispatchCommand(
              estopBinding,
              estopTarget,
              750
            );
            pushLog(
              'COMMANDS',
              estopRes.ok ? 'warn' : 'error',
              estopRes.ok
                ? 'Transition Safety E-Stop ACK'
                : 'Transition E-Stop Error',
              estopRes.message
            );
          }
        }
        if (nextSource === 'mock' || intent.kind === 'restart_session') {
          runtimeWsClient?.stop();
        }
      }

      await sleepMs(460);
      if (transitionSeq !== mySeq) return;

      // ---------------- PHASE 2: ATOMIC STATE & BUFFER FLUSH ----------------
      ingestSuspended = true;
      set({
        transitionState: {
          active: true,
          phase: 'flushing',
          title: 'Please wait a few seconds...',
          detail: 'Flushing trajectory rings, Z(t) history & stale error latches...',
          progressPct: 58,
          startedAtMs,
        },
      });

      clearAlertLatches();
      armedFlightAnchorMs = null;
      const curCfg = get().topicConfig;
      const preservedTopics =
        prevSource === 'live' &&
        nextSource === 'live' &&
        intent.kind !== 'restart_session'
          ? get().discoveredTopics
          : [];
      const preservedServices =
        prevSource === 'live' &&
        nextSource === 'live' &&
        intent.kind !== 'restart_session'
          ? get().discoveredServices
          : [];

      telemetryBuffer.resetAllForCleanSession(curCfg.drones);
      if (preservedTopics.length > 0) {
        telemetryBuffer.syncTopicDirectory(preservedTopics);
      }

      const wsStillConnected =
        nextSource === 'live' &&
        intent.kind !== 'restart_session' &&
        Boolean(runtimeWsClient?.isConnected());

      const cleanEval = evaluateSwarmTelemetry(
        telemetryBuffer.orderedIds,
        telemetryBuffer.drones,
        nextSource === 'mock' ? true : null,
        nextMode,
        get().formationParams,
        performance.now(),
        {
          sourceMode: nextSource,
          wsConnected: wsStillConnected,
          rawFsmState: null,
        }
      );

      set({
        sourceMode: nextSource,
        activeMode: nextMode,
        wsConnected: wsStillConnected,
        wsReconnecting: false,
        wsHz: wsStillConnected ? get().wsHz : 0,
        discoveredTopics: preservedTopics,
        discoveredServices: preservedServices,
        videoHealth: nextSource === 'live' ? get().videoHealth : null,
        videoTopics: nextSource === 'live' ? get().videoTopics : [],
        fsmStage: nextSource === 'mock' ? 'WAVE' : null,
        rawFsmText: null,
        swarmState: null,
        hoverFrozen: false,
        cycleCurrent: nextSource === 'mock' ? 1 : null,
        flightElapsedSec: nextSource === 'mock' ? 0 : null,
        commandBanner: null,
        drones: cleanEval.drones,
        kpis: cleanEval.kpis,
        topicStats: [],
      });

      await sleepMs(340);
      if (transitionSeq !== mySeq) return;

      // ---------------- PHASE 3: CLEAN RESTART IN TARGET MODE ----------------
      set({
        transitionState: {
          active: true,
          phase: 'restarting',
          title: 'Please wait a few seconds...',
          detail: `Restarting cleanly in ${targetDesc}...`,
          progressPct: 86,
          startedAtMs,
        },
      });

      ingestSuspended = false;

      if (nextSource === 'mock') {
        telemetryBuffer.originTagLocked = true;
        runtimeMockSim?.resetForCleanRestart(
          nextMode,
          get().topicConfig,
          get().formationParams
        );
        runtimeMockSim?.start();
        telemetryBuffer.setAllArmed(true, performance.now());
      } else {
        if (
          prevSource === 'mock' ||
          intent.kind === 'restart_session' ||
          !runtimeWsClient?.isConnected()
        ) {
          runtimeWsClient?.start(get().topicConfig.wsUrl);
          await runtimeWsClient?.waitForInitialSync(950);
        }

        if (transitionSeq !== mySeq || sessionEpoch !== myEpoch) return;

        // Notify live ROS 2 swarm generator of requested task mode & clean restart if allowlisted
        if (runtimeWsClient?.isConnected()) {
          const latestTopics = get().discoveredTopics;
          const canSetTask = latestTopics.some(
            (t) => t.name === '/swarm/set_task' && t.publishable
          );
          if (canSetTask) {
            await runtimeWsClient.dispatchRawPublish(
              '/swarm/set_task',
              'std_msgs/msg/String',
              { data: nextMode },
              700
            );
          }

          if (
            intent.kind === 'switch_formation' ||
            intent.kind === 'restart_session'
          ) {
            const canReset = latestTopics.some(
              (t) => t.name === '/swarm/reset' && t.publishable
            );
            if (canReset) {
              await runtimeWsClient.dispatchRawPublish(
                '/swarm/reset',
                'std_msgs/msg/Empty',
                {},
                700
              );
            }
          }
        }
      }

      // Hold overlay for clean settle window (~1.95s total) so initial frames populate smoothly
      const elapsedMs = performance.now() - startedAtMs;
      if (elapsedMs < 1820) {
        await sleepMs(1820 - elapsedMs);
      }
      if (transitionSeq !== mySeq) return;

      set((s) => ({
        transitionState: {
          ...s.transitionState,
          progressPct: 100,
          detail: `Ready — ${targetDesc}`,
        },
        cameraReconnectNonce: s.cameraReconnectNonce + 1,
      }));

      await sleepMs(160);

      pushLog(
        'FSM',
        'success',
        `Transition Complete -> ${targetDesc}`,
        'Executed Stop -> Flush -> Restart lifecycle with clean telemetry buffers.'
      );
    } finally {
      window.clearTimeout(failsafeTimer);
      if (transitionSeq === mySeq) {
        ingestSuspended = false;
        set({ transitionState: IDLE_TRANSITION_STATE });
      }
    }
  };

  /**
   * Checks Armed-Drone Safety Guard before dispatching any disruptive transition in Live ROS Mode.
   */
  const interceptOrRunTransition = (intent: GuardedTransitionIntent) => {
    const cur = get();
    if (cur.transitionState.active || cur.safetyGuard.open) return;

    if (intent.kind === 'switch_formation' && intent.nextMode === cur.activeMode) {
      return;
    }
    if (intent.kind === 'switch_source' && intent.nextSource === cur.sourceMode) {
      return;
    }

    if (cur.sourceMode === 'live') {
      const armedDrones = cur.drones.filter((d) => d.armed === true);
      if (armedDrones.length > 0) {
        set({
          safetyGuard: {
            open: true,
            armedDroneLabels: armedDrones.map((d) => d.namespace),
            targetSummary: describeTransitionTarget(intent, cur.activeMode),
            intent,
          },
        });
        return;
      }
    }

    void runAtomicTransition(intent, false);
  };

  const initialEval = evaluateSwarmTelemetry(
    telemetryBuffer.orderedIds,
    telemetryBuffer.drones,
    null,
    'circle_wave',
    initialParams,
    performance.now(),
    { sourceMode: 'live', wsConnected: false, rawFsmState: null }
  );

  const initialPreFlight = runPreFlightValidation('circle_wave', initialParams, {
    sourceMode: 'live',
    wsConnected: false,
    videoHealthy: false,
    drones: initialEval.drones,
    estopPublishable: false,
  });

  return {
    sourceMode: 'live',
    activeMode: 'circle_wave',
    vizTab: '3d',
    linePlane: initialParams.lineAxis === 'X' ? 'XZ' : 'YZ',
    fleetViewOverride: 'auto',
    overlays: {
      expectedPath: true,
      actualTrails: true,
      driftTethers: true,
      cameraFovCone: true,
      geofenceBox: true,
    },

    topicConfig: initialConfig,
    formationParams: initialParams,

    wsConnected: false,
    wsReconnecting: false,
    wsHz: 0,
    discoveredTopics: [],
    discoveredServices: [],
    videoTopics: [],
    videoHealth: null,
    selectedCameraTopic: initialConfig.defaultCameraTopic,
    cameraFps: 24,
    cameraReconnectNonce: 1,

    fsmStage: null,
    rawFsmText: null,
    swarmState: null,
    hoverFrozen: false,
    cycleCurrent: null,
    flightElapsedSec: null,

    drones: initialEval.drones,
    kpis: initialEval.kpis,
    preFlightReport: initialPreFlight,
    topicStats: [],
    inspectorPaused: false,

    events: [
      createEventItem(
        'FSM',
        'info',
        'Live ROS 2 Mode Active',
        `Awaiting real telemetry from ${initialConfig.wsUrl}. All unreceived fields display N/A.`
      ),
    ],
    totalFaultAlertCount: 0,
    commandBanner: null,

    transitionState: IDLE_TRANSITION_STATE,
    safetyGuard: CLOSED_SAFETY_GUARD,

    isRecordingCsv: false,
    recordingElapsedSec: 0,
    lastRecordedRows: [],
    postFlightSummary: null,

    preFlightOpen: false,
    configDrawerOpen: false,
    topicsDrawerOpen: false,
    postFlightModalOpen: false,

    initializeRuntime: () => {
      const state = get();
      telemetryBuffer.resetAllForCleanSession(state.topicConfig.drones);
      armedFlightAnchorMs = null;
      ingestSuspended = false;

      runtimeAdapter = new ConfigurableTopicAdapter(
        state.topicConfig,
        (detectedStage, rawText) => {
          if (ingestSuspended) return;
          const prev = get().fsmStage;
          set({ fsmStage: detectedStage, rawFsmText: rawText.trim() });
          if (detectedStage !== prev && !telemetryBuffer.swarmState) {
            pushLog(
              'FSM',
              'info',
              `FSM -> ${detectedStage}`,
              `ROS state transition: ${rawText}`
            );
          }
        },
        (snap) => {
          if (ingestSuspended) return;
          if (typeof snap.hover_frozen === 'boolean') {
            set({ hoverFrozen: snap.hover_frozen });
          }
          if (snap.estop_active === true) {
            telemetryBuffer.setAllArmed(false, performance.now());
            set({ hoverFrozen: false });
          }
          if (Array.isArray(snap.recent_events)) {
            for (const ev of snap.recent_events) {
              const dedupKey = `${ev.ts}_${ev.type}_${ev.drone_id ?? ''}_${ev.detail}`;
              if (alertLatch.seenSwarmEvents.has(dedupKey)) continue;
              alertLatch.seenSwarmEvents.add(dedupKey);
              const cat: EventCategory =
                ev.type === 'DRONE_KILLED' ||
                ev.type === 'FAULT_DETECTED' ||
                ev.type === 'EARLY_PROXIMITY_HOLD' ||
                ev.type === 'CORRELATED_FAULT' ||
                ev.type === 'REMOTE_ESTOP'
                  ? 'ALERTS'
                  : 'FSM';
              const sev: EventSeverity =
                ev.type === 'DRONE_KILLED' ||
                ev.type === 'CORRELATED_FAULT' ||
                ev.type === 'REMOTE_ESTOP'
                  ? 'error'
                  : ev.type === 'FAULT_DETECTED' ||
                      ev.type === 'EARLY_PROXIMITY_HOLD'
                    ? 'warn'
                    : ev.type === 'WAVE_RESYNC' || ev.type === 'FAULT_RECOVERED'
                      ? 'success'
                      : 'info';
              pushLog(
                cat,
                sev,
                `${ev.type}${ev.drone_id ? ` (${ev.drone_id})` : ''}`,
                ev.detail
              );
            }
          }
          if (
            snap.last_cmd_ack &&
            snap.last_cmd_ack.cmd_id &&
            snap.last_cmd_ack.cmd_id !== alertLatch.lastAckCmdId
          ) {
            alertLatch.lastAckCmdId = snap.last_cmd_ack.cmd_id;
            pushLog(
              'COMMANDS',
              snap.last_cmd_ack.ok ? 'success' : 'error',
              `/swarm/command ACK (${snap.last_cmd_ack.action})`,
              snap.last_cmd_ack.message
            );
          }
        }
      );

      runtimeWsClient = new RosWebSocketClient({
        onStatusChange: (connected, reconnecting) => {
          if (get().sourceMode !== 'live') return;
          const wasConnected = get().wsConnected;
          set({ wsConnected: connected, wsReconnecting: reconnecting });
          if (connected && !wasConnected) {
            pushLog(
              'FSM',
              'success',
              'WebSocket Connected',
              `Connected to ${get().topicConfig.wsUrl}`
            );
          } else if (!connected && wasConnected && !get().transitionState.active) {
            pushLog(
              'ALERTS',
              'error',
              'WebSocket Disconnected',
              reconnecting
                ? 'Connection lost; attempting automatic exponential reconnect...'
                : 'Live WebSocket closed.'
            );
          }
        },
        onTopicsUpdate: (topics, services) => {
          if (get().sourceMode !== 'live') return;
          telemetryBuffer.syncTopicDirectory(topics);
          const curCam = get().selectedCameraTopic;
          const imgTopics = topics.filter((t) => t.is_image);
          const nextCam =
            imgTopics.length > 0 &&
            !imgTopics.some((t) => t.name === curCam)
              ? imgTopics[0].name
              : curCam;
          set({
            discoveredTopics: topics,
            discoveredServices: services,
            selectedCameraTopic: nextCam,
          });
        },
        onMessage: (env) => {
          if (get().sourceMode !== 'live' || ingestSuspended) return;
          runtimeAdapter?.ingestEnvelope(
            env,
            performance.now(),
            get().inspectorPaused
          );
        },
        onRateUpdate: (hz) => {
          if (get().sourceMode === 'live') {
            set({ wsHz: hz });
          }
        },
      });

      runtimeMockSim = new MockSwarmSimulator(
        state.topicConfig,
        state.formationParams,
        state.activeMode,
        {
          onTopics: (topics) => {
            if (get().sourceMode !== 'mock') return;
            telemetryBuffer.syncTopicDirectory(topics);
            set({ discoveredTopics: topics, discoveredServices: [] });
          },
          onMessage: (env) => {
            if (get().sourceMode !== 'mock' || ingestSuspended) return;
            runtimeAdapter?.ingestEnvelope(
              env,
              performance.now(),
              get().inspectorPaused
            );
          },
          onRate: (hz) => {
            if (get().sourceMode === 'mock') {
              set({ wsHz: hz });
            }
          },
          onCycleState: (stage, cycleCurrent, frozen) => {
            if (get().sourceMode !== 'mock' || ingestSuspended) return;
            const prevStage = get().fsmStage;
            set({ fsmStage: stage, cycleCurrent, hoverFrozen: frozen });
            if (stage !== prevStage) {
              pushLog(
                'FSM',
                'info',
                `FSM Stage -> ${stage}`,
                `Active formation: ${get().activeMode === 'line_wave' ? 'Task 1 Line Wave' : 'Task 2 Circular Wave'}`
              );
            }
          },
        }
      );

      if (state.sourceMode === 'mock') {
        runtimeMockSim.start();
        telemetryBuffer.setAllArmed(true, performance.now());
      } else {
        runtimeWsClient.start(state.topicConfig.wsUrl);
      }

      // 10 Hz Throttled React UI & Safety Analytics Tick
      const uiTimer = window.setInterval(() => {
        const cur = get();
        if (ingestSuspended) return;

        const nowMs = performance.now();
        const latestSwarmSnap = telemetryBuffer.swarmState;
        const { drones, kpis } = evaluateSwarmTelemetry(
          telemetryBuffer.orderedIds,
          telemetryBuffer.drones,
          telemetryBuffer.originTagLocked,
          cur.activeMode,
          cur.formationParams,
          nowMs,
          {
            sourceMode: cur.sourceMode,
            wsConnected: cur.wsConnected,
            rawFsmState: telemetryBuffer.rawFsmState,
            swarmState: latestSwarmSnap,
          }
        );

        // Edge-triggered fault logging ONLY when active mode is valid and not mid-transition
        if (!cur.transitionState.active && kpis.modeAvailable) {
          for (const d of drones) {
            if (
              d.drift3dM !== null &&
              d.drift3dM > SAFETY_THRESHOLDS.driftWarnMaxM
            ) {
              if (!alertLatch.driftIds.has(d.id)) {
                alertLatch.driftIds.add(d.id);
                pushLog(
                  'ALERTS',
                  'warn',
                  `Trajectory Drift Spike (${d.namespace})`,
                  `3D tracking error ${(d.drift3dM * 100).toFixed(1)} cm exceeds 15.0 cm threshold.`
                );
              }
            } else if (
              d.drift3dM !== null &&
              d.drift3dM < SAFETY_THRESHOLDS.driftWarnMaxM * 0.75
            ) {
              alertLatch.driftIds.delete(d.id);
            }

            if (d.hasOdom && d.locLost) {
              if (!alertLatch.locLostIds.has(d.id)) {
                alertLatch.locLostIds.add(d.id);
                pushLog(
                  'ALERTS',
                  'error',
                  `Localization Timeout (${d.namespace})`,
                  `ArUco odometry stale > ${SAFETY_THRESHOLDS.locStaleTimeoutMs} ms — marker flagged LOC LOST.`
                );
              }
            } else if (d.hasOdom && !d.locLost && alertLatch.locLostIds.has(d.id)) {
              alertLatch.locLostIds.delete(d.id);
              pushLog(
                'FSM',
                'success',
                `Localization Restored (${d.namespace})`,
                `Fresh odometry lock resumed (${(d.locHz ?? 0).toFixed(0)} Hz).`
              );
            }
          }

          const activeBreachKeys = new Set<string>();
          for (const pair of kpis.proximityPairs) {
            if (pair.breached) {
              const key = `${pair.droneA}:${pair.droneB}`;
              activeBreachKeys.add(key);
              if (!alertLatch.proxPairs.has(key)) {
                alertLatch.proxPairs.add(key);
                pushLog(
                  'ALERTS',
                  'error',
                  `Proximity Violation (${pair.labelA} <-> ${pair.labelB})`,
                  `Separation ${pair.distanceM.toFixed(2)} m < d_safe (${cur.formationParams.dSafe.toFixed(2)} m)!`
                );
              }
            }
          }
          for (const oldKey of Array.from(alertLatch.proxPairs)) {
            if (!activeBreachKeys.has(oldKey)) {
              alertLatch.proxPairs.delete(oldKey);
            }
          }

          if (kpis.geofenceBreached && !alertLatch.geofence) {
            alertLatch.geofence = true;
            pushLog(
              'ALERTS',
              'error',
              'Geofence Boundary Breach',
              kpis.breachReason ?? 'Drone exceeded operating volume.'
            );
          } else if (!kpis.geofenceBreached) {
            alertLatch.geofence = false;
          }

          if (kpis.fovBreached && !alertLatch.fov) {
            alertLatch.fov = true;
            pushLog(
              'ALERTS',
              'warn',
              'Overhead Camera FOV Warning',
              kpis.breachReason ?? 'Drone approaching 10 ft camera frustum edge.'
            );
          } else if (!kpis.fovBreached) {
            alertLatch.fov = false;
          }
        }

        const estopTarget = cur.topicConfig.commands.estop.targetTemplate;
        const estopPublishable =
          cur.sourceMode === 'mock' ||
          cur.discoveredTopics.some(
            (t) => t.name === estopTarget && t.publishable
          );

        const preFlightReport = runPreFlightValidation(
          cur.activeMode,
          cur.formationParams,
          {
            sourceMode: cur.sourceMode,
            wsConnected: cur.wsConnected,
            videoHealthy: Boolean(cur.videoHealth?.ok),
            drones,
            estopPublishable,
          }
        );

        if (flightRecorder.isRecording()) {
          flightRecorder.sampleTick(
            cur.activeMode,
            latestSwarmSnap?.fsm_state ?? cur.fsmStage,
            drones,
            kpis,
            latestSwarmSnap?.formation?.target_radius ?? null,
            latestSwarmSnap?.formation?.target_line_length_m ?? null
          );
        }

        const anyActiveFlight = drones.some(
          (d) => d.armed === true || (d.hasOdom && (d.position?.z ?? 0) > 0.15)
        );
        if (anyActiveFlight && armedFlightAnchorMs === null) {
          armedFlightAnchorMs = nowMs;
        } else if (
          !anyActiveFlight &&
          cur.sourceMode === 'live' &&
          drones.every((d) => !d.hasOdom)
        ) {
          armedFlightAnchorMs = null;
        }

        const nextFlightSec =
          armedFlightAnchorMs !== null
            ? Math.floor((nowMs - armedFlightAnchorMs) * 0.001)
            : null;

        set({
          drones,
          kpis,
          rawFsmText: telemetryBuffer.rawFsmState,
          swarmState: latestSwarmSnap,
          preFlightReport,
          flightElapsedSec: nextFlightSec,
          recordingElapsedSec: flightRecorder.elapsedSec(),
          topicStats: cur.topicsDrawerOpen
            ? telemetryBuffer.getTopicStatsSnapshot(nowMs)
            : cur.topicStats,
        });
      }, 100);

      // Poll localhost MJPEG video_server health & topics every 2.5s in Live Mode
      const videoPollTimer = window.setInterval(async () => {
        const cur = get();
        if (cur.sourceMode !== 'live' || cur.transitionState.active) return;
        const reqEpoch = sessionEpoch;
        try {
          const [healthRes, topicsRes] = await Promise.all([
            fetch(buildVideoHealthUrl(cur.topicConfig.videoUrl)),
            fetch(buildVideoTopicsUrl(cur.topicConfig.videoUrl)),
          ]);
          if (reqEpoch !== sessionEpoch || get().sourceMode !== 'live') return;
          if (healthRes.ok) {
            const health = (await healthRes.json()) as VideoHealthSnapshot;
            const vTopics = topicsRes.ok
              ? ((await topicsRes.json()) as VideoTopicEntry[])
              : [];
            if (reqEpoch !== sessionEpoch || get().sourceMode !== 'live') return;
            set({ videoHealth: health, videoTopics: vTopics });
          } else {
            set({ videoHealth: null });
          }
        } catch {
          if (reqEpoch === sessionEpoch && get().sourceMode === 'live') {
            set({ videoHealth: null });
          }
        }
      }, 2500);

      return () => {
        window.clearInterval(uiTimer);
        window.clearInterval(videoPollTimer);
        runtimeMockSim?.stop();
        runtimeWsClient?.stop();
      };
    },

    requestSourceSwitch: (mode) => interceptOrRunTransition({ kind: 'switch_source', nextSource: mode }),
    requestModeSwitch: (mode) => interceptOrRunTransition({ kind: 'switch_formation', nextMode: mode }),
    requestSessionRestart: () => interceptOrRunTransition({ kind: 'restart_session' }),

    setSourceMode: (mode) => interceptOrRunTransition({ kind: 'switch_source', nextSource: mode }),
    setActiveMode: (mode) => interceptOrRunTransition({ kind: 'switch_formation', nextMode: mode }),

    cancelSafetyGuard: () => set({ safetyGuard: CLOSED_SAFETY_GUARD }),

    confirmSafetyGuardAndSwitch: () => {
      const pending = get().safetyGuard.intent;
      if (!pending) {
        set({ safetyGuard: CLOSED_SAFETY_GUARD });
        return;
      }
      set({ safetyGuard: CLOSED_SAFETY_GUARD });
      void runAtomicTransition(pending, true);
    },

    forceClearTransitionOverlay: () => {
      ingestSuspended = false;
      transitionSeq += 1;
      set({ transitionState: IDLE_TRANSITION_STATE });
    },

    setVizTab: (tab) => set({ vizTab: tab }),
    setLinePlane: (plane) => set({ linePlane: plane }),
    setFleetViewOverride: (view) => set({ fleetViewOverride: view }),

    toggleOverlay: (key) =>
      set((s) => ({
        overlays: { ...s.overlays, [key]: !s.overlays[key] },
      })),

    setSelectedCameraTopic: (topic) =>
      set((s) => ({
        selectedCameraTopic: topic,
        cameraReconnectNonce: s.cameraReconnectNonce + 1,
      })),

    setCameraFps: (fps) =>
      set((s) => ({
        cameraFps: fps,
        cameraReconnectNonce: s.cameraReconnectNonce + 1,
      })),

    reconnectCamera: () =>
      set((s) => ({ cameraReconnectNonce: s.cameraReconnectNonce + 1 })),

    selectProfilePreset: (profileId) => {
      const count = get().formationParams.numDrones;
      const nextCfg = getPresetConfig(profileId, count);
      get().saveTopicConfig(nextCfg);
      pushLog(
        'COMMANDS',
        'info',
        `Loaded Profile: ${profileId}`,
        `Applied topic mappings for ${nextCfg.drones.length} drones.`
      );
    },

    saveTopicConfig: (nextConfig) => {
      savePersistedTopicConfig(nextConfig);
      sessionEpoch += 1;
      clearAlertLatches();
      const isMock = get().sourceMode === 'mock';
      if (isMock) {
        telemetryBuffer.syncSlots(nextConfig.drones);
        telemetryBuffer.clearTrailsAndHistory();
      } else {
        telemetryBuffer.resetAllForCleanSession(nextConfig.drones);
      }
      const nextParams: FormationParams = {
        ...get().formationParams,
        numDrones: nextConfig.drones.length,
      };
      runtimeAdapter?.updateConfig(nextConfig);
      runtimeMockSim?.updateConfigAndParams(nextConfig, nextParams, true);

      if (!isMock) {
        runtimeWsClient?.start(nextConfig.wsUrl);
      }

      set({
        topicConfig: nextConfig,
        formationParams: nextParams,
        selectedCameraTopic: nextConfig.defaultCameraTopic,
      });
    },

    resetTopicConfigToDefault: () => {
      const defCfg = clearPersistedTopicConfig();
      get().saveTopicConfig(defCfg);
      pushLog(
        'COMMANDS',
        'info',
        'Reset Topic Configuration',
        'Restored default Simulation (Gazebo X3, 4 drones) topic mappings.'
      );
    },

    updateFormationParams: (patch) =>
      set((s) => {
        const next: FormationParams = { ...s.formationParams, ...patch };
        if (
          patch.numDrones !== undefined &&
          patch.circleRadius === undefined &&
          patch.numDrones !== s.formationParams.numDrones
        ) {
          const prevRec = computeRecommendedMinRadius(
            s.formationParams.numDrones,
            s.formationParams.dSafe
          );
          if (Math.abs(s.formationParams.circleRadius - prevRec) < 0.02) {
            next.circleRadius = computeRecommendedMinRadius(
              next.numDrones,
              next.dSafe
            );
          }
        }
        return {
          formationParams: next,
          linePlane:
            patch.lineAxis !== undefined
              ? patch.lineAxis === 'X'
                ? 'XZ'
                : 'YZ'
              : s.linePlane,
        };
      }),

    applyParamsToMockSim: () => {
      const cur = get();
      const scaledCfg = scaleDroneSlotsInConfig(
        cur.topicConfig,
        cur.formationParams.numDrones
      );
      savePersistedTopicConfig(scaledCfg);
      clearAlertLatches();
      if (cur.sourceMode === 'mock') {
        telemetryBuffer.syncSlots(scaledCfg.drones);
        telemetryBuffer.clearTrailsAndHistory();
      } else {
        telemetryBuffer.resetAllForCleanSession(scaledCfg.drones);
      }
      runtimeAdapter?.updateConfig(scaledCfg);
      runtimeMockSim?.updateConfigAndParams(
        scaledCfg,
        cur.formationParams,
        true
      );
      set({ topicConfig: scaledCfg });
      pushLog(
        'COMMANDS',
        'success',
        'Applied Parameters to Fleet',
        `N=${cur.formationParams.numDrones} drones | z_base=${cur.formationParams.zBase.toFixed(2)}m | A=${cur.formationParams.amplitude.toFixed(2)}m`
      );
    },

    executeCommand: async (action, droneIndex) => {
      const cur = get();
      const binding = cur.topicConfig.commands[action];
      const slot =
        typeof droneIndex === 'number'
          ? cur.topicConfig.drones[droneIndex]
          : undefined;
      const target = resolveTopicTemplate(
        binding.targetTemplate,
        slot,
        droneIndex
      );
      const isEStop = action === 'estop';

      if (cur.sourceMode === 'mock') {
        const res = runtimeMockSim?.executeMockCommand(action, droneIndex) ?? {
          ok: true,
          detail: `${binding.label} executed in Mock Mode`,
        };
        if (isEStop) {
          telemetryBuffer.setAllArmed(false, performance.now());
        } else if (action === 'disarm') {
          telemetryBuffer.setAllArmed(false, performance.now());
        } else if (action === 'arm' || action === 'takeoff' || action === 'start_wave') {
          telemetryBuffer.setAllArmed(true, performance.now());
        }
        const banner: CommandBannerFeedback = {
          id: `bnr_${Date.now()}`,
          isEStop,
          ok: res.ok,
          title: `${binding.label} — ACK (Mock Sim)`,
          detail: `${res.detail} [${target}]`,
          timestampMs: Date.now(),
        };
        set({ commandBanner: banner });
        pushLog(
          'COMMANDS',
          isEStop ? 'error' : 'success',
          `${binding.label} Dispatched`,
          `${res.detail} -> ${target}`
        );
        return;
      }

      if (!runtimeWsClient) return;
      const nextFrozen =
        action === 'hover_freeze' ? !cur.hoverFrozen : cur.hoverFrozen;
      const effectiveBinding =
        action === 'hover_freeze'
          ? { ...binding, payload: { data: nextFrozen } }
          : binding;
      const result = await runtimeWsClient.dispatchCommand(
        effectiveBinding,
        target
      );
      if (result.ok) {
        if (action === 'hover_freeze') {
          set({ hoverFrozen: nextFrozen });
        } else if (action === 'estop' || action === 'disarm') {
          telemetryBuffer.setAllArmed(false, performance.now());
          set({ hoverFrozen: false });
        } else if (action === 'per_drone_disarm' && slot) {
          telemetryBuffer.updateArmed(slot.id, false, performance.now());
        } else if (action === 'arm') {
          telemetryBuffer.setAllArmed(true, performance.now());
          set({ hoverFrozen: false });
        } else if (
          action === 'land' ||
          action === 'start_wave' ||
          action === 'takeoff'
        ) {
          set({ hoverFrozen: false });
        }

        // When starting wave in Live Mode, also sync requested formation mode if allowlisted
        if (action === 'start_wave' && runtimeWsClient.isConnected()) {
          const canSetTask = get().discoveredTopics.some(
            (t) => t.name === '/swarm/set_task' && t.publishable
          );
          if (canSetTask) {
            void runtimeWsClient.dispatchRawPublish(
              '/swarm/set_task',
              'std_msgs/msg/String',
              { data: get().activeMode },
              700
            );
          }
        }
      }
      const banner: CommandBannerFeedback = {
        id: `bnr_${Date.now()}`,
        isEStop,
        ok: result.ok,
        title: result.ok
          ? `${binding.label} — ROS ACK`
          : `${binding.label} — FAILED`,
        detail: result.message,
        timestampMs: Date.now(),
      };
      set({ commandBanner: banner });
      pushLog(
        'COMMANDS',
        result.ok ? (isEStop ? 'warn' : 'success') : 'error',
        `${binding.label} ${result.ok ? 'ACK' : 'ERROR'}`,
        result.message
      );
    },

    dismissCommandBanner: () => set({ commandBanner: null }),

    killOrEvictDrone: async (droneNamespace, reason = 'manual_disarm') => {
      const cur = get();
      const cmdTopic = cur.topicConfig.swarmCommandTopic || '/swarm/command';
      const cmdPayload = {
        cmd_id: `gcs_${Date.now()}`,
        action: 'KILL_DRONE',
        drone_id: droneNamespace,
        reason,
      };

      if (cur.sourceMode === 'mock') {
        const res = runtimeMockSim?.dispatchSwarmCommand(cmdPayload) ?? {
          ok: true,
          detail: `Evicted ${droneNamespace}`,
        };
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: res.ok,
            title: `KILL_DRONE (${droneNamespace}) — ACK (Mock)`,
            detail: res.detail,
            timestampMs: Date.now(),
          },
        });
        pushLog('COMMANDS', 'warn', `Kill / Evict ${droneNamespace}`, res.detail);
        return;
      }

      if (!runtimeWsClient) return;
      const canSwarmCmd = cur.discoveredTopics.some(
        (t) => t.name === cmdTopic && t.publishable
      );
      if (canSwarmCmd) {
        const res = await runtimeWsClient.dispatchRawPublish(
          cmdTopic,
          'std_msgs/msg/String',
          { data: JSON.stringify(cmdPayload) },
          900
        );
        const slot = cur.topicConfig.drones.find(
          (d) => d.namespace === droneNamespace
        );
        if (res.ok && slot) {
          telemetryBuffer.updateArmed(slot.id, false, performance.now());
        }
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: res.ok,
            title: res.ok
              ? `KILL_DRONE (${droneNamespace}) — ROS ACK`
              : `KILL_DRONE (${droneNamespace}) — FAILED`,
            detail: res.message,
            timestampMs: Date.now(),
          },
        });
        pushLog(
          'COMMANDS',
          res.ok ? 'warn' : 'error',
          `KILL_DRONE (${droneNamespace})`,
          res.message
        );
        return;
      }

      // Fallback for legacy non-self-healing profiles
      const idx = cur.topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      if (idx >= 0) {
        await get().executeCommand('per_drone_disarm', idx);
      }
    },

    cancelActiveFault: async (droneNamespace) => {
      const cur = get();
      const cmdTopic = cur.topicConfig.swarmCommandTopic || '/swarm/command';
      const cmdPayload = {
        cmd_id: `gcs_cancel_${Date.now()}`,
        action: 'CANCEL_FAULT',
        drone_id: droneNamespace ?? cur.swarmState?.fault?.suspect_drone ?? '',
      };

      if (cur.sourceMode === 'mock') {
        const res = runtimeMockSim?.dispatchSwarmCommand(cmdPayload) ?? {
          ok: true,
          detail: 'Cancelled active fault',
        };
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: res.ok,
            title: 'CANCEL_FAULT — ACK (Mock)',
            detail: res.detail,
            timestampMs: Date.now(),
          },
        });
        return;
      }

      if (!runtimeWsClient) return;
      const res = await runtimeWsClient.dispatchRawPublish(
        cmdTopic,
        'std_msgs/msg/String',
        { data: JSON.stringify(cmdPayload) },
        900
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: res.ok ? 'CANCEL_FAULT — ROS ACK' : 'CANCEL_FAULT — FAILED',
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog(
        'COMMANDS',
        res.ok ? 'info' : 'error',
        'Operator CANCEL_FAULT',
        res.message
      );
    },

    injectMockDriftSpike: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.injectDriftSpike();
      pushLog('COMMANDS', 'warn', 'Fault Injector: Drift Spike', msg);
    },

    triggerMockProximityBreach: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.triggerProximityBreach();
      pushLog('COMMANDS', 'warn', 'Fault Injector: Proximity Breach', msg);
    },

    simulateMockLocLoss: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.simulateLocLoss();
      pushLog('COMMANDS', 'warn', 'Fault Injector: Drop Odometry', msg);
    },

    injectMockFreezeDrone: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.freezeNextActiveDrone();
      pushLog('COMMANDS', 'warn', 'Self-Healing Test: Freeze Drone (3s+3s)', msg);
    },

    injectMockDropOdom: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.dropNextActiveDroneOdom();
      pushLog('COMMANDS', 'warn', 'Self-Healing Test: Drop Odom', msg);
    },

    injectMockInstantKill: () => {
      if (get().sourceMode !== 'mock' || !runtimeMockSim) return;
      const msg = runtimeMockSim.instantKillNextActiveDrone();
      pushLog('COMMANDS', 'warn', 'Self-Healing Test: Instant Kill Drone', msg);
    },

    toggleCsvRecording: () => {
      const cur = get();
      if (!cur.isRecordingCsv) {
        flightRecorder.start(cur.totalFaultAlertCount);
        set({ isRecordingCsv: true, recordingElapsedSec: 0 });
        pushLog(
          'COMMANDS',
          'info',
          'Telemetry CSV Recording Started',
          `Sampling ${cur.topicConfig.drones.length} drones at 10 Hz.`
        );
      } else {
        const { rows, summary } = flightRecorder.stop(
          cur.activeMode,
          cur.topicConfig.drones.length,
          cur.totalFaultAlertCount
        );
        set({
          isRecordingCsv: false,
          lastRecordedRows: rows,
          postFlightSummary: summary,
          postFlightModalOpen: true,
        });
        pushLog(
          'COMMANDS',
          'success',
          'Telemetry CSV Recording Complete',
          `Captured ${summary.sampleCount} samples (${summary.durationSec.toFixed(1)}s). Post-Flight Summary ready.`
        );
      }
    },

    clearEvents: () => set({ events: [] }),
    setInspectorPaused: (paused) => set({ inspectorPaused: paused }),

    setPreFlightOpen: (open) => set({ preFlightOpen: open }),
    setConfigDrawerOpen: (open) => set({ configDrawerOpen: open }),
    setTopicsDrawerOpen: (open) =>
      set({
        topicsDrawerOpen: open,
        topicStats: open
          ? telemetryBuffer.getTopicStatsSnapshot(performance.now())
          : get().topicStats,
      }),
    setPostFlightModalOpen: (open) => set({ postFlightModalOpen: open }),

    getWavePhaseRad: () =>
      get().sourceMode === 'mock' ? (runtimeMockSim?.getWavePhaseRad() ?? 0) : 0,
  };
});
