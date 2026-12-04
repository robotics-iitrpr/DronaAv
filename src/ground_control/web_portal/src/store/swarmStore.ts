import { create } from 'zustand';
import {
  DEFAULT_FORMATION_PARAMS,
  DEFAULT_PID_GAINS,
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
import {
  FlightTelemetryRecorder,
  triggerBrowserDownload,
} from '../services/flightRecorder';
import { MockSwarmSimulator } from '../services/mockSimulator';
import { ConfigurableTopicAdapter } from '../services/topicAdapter';
import { RosWebSocketClient } from '../services/wsClient';
import {
  MOTOR_TEST_LIMITS,
  PRIMUS_V5_MOTOR_LAYOUT,
  PROFILE_CAMERA_DEFAULTS,
  VALIDATOR_THRESHOLDS,
  VALIDATOR_TOPICS,
} from '../config/validatorConfig';
import {
  computeRecommendedMinRadius,
  evaluateSwarmTelemetry,
  formatTaskModeLabel,
  runPreFlightValidation,
} from './analytics';
import { telemetryBuffer } from './telemetryBuffer';
import {
  evaluateTopBarGateSummary,
  resolveUnifiedPreFlightStatus,
} from './validatorEngine';
import { TOUR_TRACKS } from '../config/tourConfig';
import type {
  TourAutoPanel,
  TourRuntimeState,
  TourStepConfig,
  TourTrackId,
} from '../types/tour';
import type {
  ArmedSafetyGuardState,
  ArucoFloorStatus,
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
  PidGainsMap,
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
import type {
  MockValidatorScenario,
  MotorClearanceStatus,
  MotorPulseState,
  MotorTestCommandPayload,
  OverrideRecord,
  PhysicalChecklistState,
  PreFlightAckPayload,
  PreFlightOverrideModalState,
  PreFlightStatusSnapshot,
  ValidatorWorkspaceTab,
} from '../types/validator';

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

const INITIAL_TOUR_STATE: TourRuntimeState = {
  active: false,
  trackId: 'cockpit',
  stepIndex: 0,
  openedPanel: null,
};

function computeTourPanelPatch(
  prevOpenedPanel: Exclude<TourAutoPanel, 'none'> | null,
  nextStep: TourStepConfig | undefined
): {
  openedPanel: Exclude<TourAutoPanel, 'none'> | null;
  preFlightOpen?: boolean;
  configDrawerOpen?: boolean;
} {
  const patch: {
    openedPanel: Exclude<TourAutoPanel, 'none'> | null;
    preFlightOpen?: boolean;
    configDrawerOpen?: boolean;
  } = { openedPanel: null };

  if (
    prevOpenedPanel === 'preflight' &&
    nextStep?.autoOpenPanel !== 'preflight'
  ) {
    patch.preFlightOpen = false;
  }
  if (prevOpenedPanel === 'config' && nextStep?.autoOpenPanel !== 'config') {
    patch.configDrawerOpen = false;
  }

  if (nextStep?.autoOpenPanel === 'preflight') {
    patch.preFlightOpen = true;
    patch.configDrawerOpen = false;
    patch.openedPanel = 'preflight';
  } else if (nextStep?.autoOpenPanel === 'config') {
    patch.configDrawerOpen = true;
    patch.preFlightOpen = false;
    patch.openedPanel = 'config';
  }

  return patch;
}

function describeTransitionTarget(
  intent: GuardedTransitionIntent,
  currentMode: SwarmTaskMode
): string {
  if (intent.kind === 'switch_formation') {
    return formatTaskModeLabel(intent.nextMode);
  }
  if (intent.kind === 'switch_source') {
    return intent.nextSource === 'mock' ? 'Mock Simulator Mode' : 'Live ROS 2 WebSocket Mode';
  }
  return `Clean Session Restart (${formatTaskModeLabel(currentMode)})`;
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
  arucoFloorStatus: ArucoFloorStatus;

  fsmStage: FsmStage | null;
  rawFsmText: string | null;
  swarmState: SwarmSelfHealingSnapshot | null;
  hoverFrozen: boolean;
  cycleCurrent: number | null;
  flightElapsedSec: number | null;

  drones: DroneLiveSnapshot[];
  kpis: SwarmKpiSummary;
  preFlightReport: PreFlightReport;
  preflightSnapshot: PreFlightStatusSnapshot;
  physicalChecks: PhysicalChecklistState;
  motorClearances: Record<string, MotorClearanceStatus>;
  pulsedMotors: Record<string, string[]>;
  motorPulse: MotorPulseState | null;
  configuredTagSizeM: number;
  originTagSizeM: number;
  bypassLocalization: boolean;
  mockValidatorScenario: MockValidatorScenario;
  overrideModal: PreFlightOverrideModalState;
  overrideHistory: OverrideRecord[];
  flightLaunchedWithOverride: boolean;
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
  preferredValidatorTab: ValidatorWorkspaceTab;
  validatorTabSyncNonce: number;
  liveGraphsModalOpen: boolean;
  configDrawerOpen: boolean;
  pidDrawerOpen: boolean;
  pidGains: PidGainsMap;
  pidLoading: boolean;
  pidOnlineControllers: string[];
  pidConfigPath: string | null;
  pidStatusMsg: string | null;
  topicsDrawerOpen: boolean;
  postFlightModalOpen: boolean;
  tour: TourRuntimeState;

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
  sendFloorCalCmd: (
    action:
      | 'add_point'
      | 'cancel_sample'
      | 'undo'
      | 'clear'
      | 'reset_tracks'
      | 'reset_center'
  ) => Promise<void>;
  setCameraCenterNorm: (nx: number, ny: number) => Promise<void>;

  selectProfilePreset: (profileId: Exclude<ProfileId, 'custom'>) => void;
  saveTopicConfig: (nextConfig: TopicConfig) => void;
  resetTopicConfigToDefault: () => void;

  updateFormationParams: (patch: Partial<FormationParams>) => void;
  applyParamsToMockSim: () => void;
  dispatchTaskWithParams: (
    nextMode?: SwarmTaskMode,
    paramPatch?: Partial<FormationParams>
  ) => Promise<void>;

  executeCommand: (action: CommandActionKey, droneIndex?: number) => Promise<void>;
  armDrone: (droneNamespace: string) => Promise<void>;
  landDrone: (droneNamespace: string) => Promise<void>;
  calibrateDroneAcc: (droneNamespace: string) => Promise<void>;
  alignDroneNosePlusX: (droneNamespace: string) => Promise<void>;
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
  openPreFlightToTab: (tab: ValidatorWorkspaceTab) => void;
  openPreFlightToFirstFailure: () => void;
  setLiveGraphsModalOpen: (open: boolean) => void;
  setConfigDrawerOpen: (open: boolean) => void;
  setPidDrawerOpen: (open: boolean) => void;
  loadPidGains: (source?: 'live' | 'yaml') => Promise<void>;
  applyPidGains: (
    gains: PidGainsMap,
    droneIds: number[],
    save: boolean
  ) => Promise<void>;
  setTopicsDrawerOpen: (open: boolean) => void;
  setPostFlightModalOpen: (open: boolean) => void;
  getWavePhaseRad: () => number;

  startTour: (trackId?: TourTrackId) => void;
  stopTour: () => void;
  jumpToTourStep: (index: number) => void;
  nextTourStep: () => void;
  prevTourStep: () => void;

  setPhysicalChecks: (
    patch: Partial<PhysicalChecklistState>,
    confirmAll?: boolean
  ) => Promise<void>;
  setMotorClearance: (
    droneIdOrAll: string | 'ALL',
    status: 'PASS' | 'FAIL' | 'PENDING'
  ) => Promise<void>;
  setConfiguredTagSizeM: (
    tagSizeM: number,
    originSizeM?: number
  ) => Promise<void>;
  setBypassLocalization: (enabled: boolean) => Promise<void>;
  dispatchMotorTest: (req: MotorTestCommandPayload) => Promise<void>;
  stopAllMotors: () => Promise<void>;
  resetPreFlightForNextFlight: (preservePhysical?: boolean) => Promise<void>;
  setMockValidatorScenario: (scenario: MockValidatorScenario) => Promise<void>;
  requestGuardedFlightAction: (action: 'arm' | 'takeoff') => Promise<void>;
  cancelPreFlightOverride: () => void;
  confirmPreFlightOverrideAndProceed: () => Promise<void>;
  exportPreFlightCertificateJson: () => void;
}

const initialConfig = loadPersistedTopicConfig();
const initialCamDef = PROFILE_CAMERA_DEFAULTS[initialConfig.profileId];
const initialParams: FormationParams = {
  ...DEFAULT_FORMATION_PARAMS,
  numDrones: initialConfig.drones.length,
  cameraHfovDeg: initialCamDef.hfovDeg,
  cameraAspectRatio: initialCamDef.aspectRatio,
};

const EMPTY_FLOOR_STATUS: ArucoFloorStatus = {
  hasDiagnostics: false,
  originLocked: null,
  floorPoints: null,
  floorRmsCm: null,
  floorSampling: false,
  floorSampleProgress: 0,
  floorSampleTarget: 30,
  circleCenterM: null,
  processFps: null,
  frameAgeMs: null,
};

function readArucoFloorStatus(
  diag: Record<string, unknown> | null
): ArucoFloorStatus {
  if (!diag) return EMPTY_FLOOR_STATUS;
  const rawCc = diag.circle_center_m;
  const ccValid =
    Array.isArray(rawCc) &&
    rawCc.length === 2 &&
    typeof rawCc[0] === 'number' &&
    typeof rawCc[1] === 'number' &&
    Number.isFinite(rawCc[0]) &&
    Number.isFinite(rawCc[1]);
  return {
    hasDiagnostics: true,
    originLocked:
      typeof diag.origin_locked === 'boolean' ? diag.origin_locked : null,
    floorPoints:
      typeof diag.floor_points === 'number' ? diag.floor_points : null,
    floorRmsCm:
      typeof diag.floor_rms_cm === 'number' ? diag.floor_rms_cm : null,
    floorSampling: Boolean(diag.floor_sampling),
    floorSampleProgress:
      typeof diag.floor_sample_progress === 'number'
        ? diag.floor_sample_progress
        : 0,
    floorSampleTarget:
      typeof diag.floor_sample_target === 'number'
        ? diag.floor_sample_target
        : 30,
    circleCenterM: ccValid ? [rawCc[0], rawCc[1]] : null,
    processFps:
      typeof diag.fps === 'number' && Number.isFinite(diag.fps)
        ? diag.fps
        : null,
    frameAgeMs:
      typeof diag.frame_age_ms === 'number' && Number.isFinite(diag.frame_age_ms)
        ? diag.frame_age_ms
        : null,
  };
}

telemetryBuffer.resetAllForCleanSession(initialConfig.drones);

let runtimeAdapter: ConfigurableTopicAdapter | null = null;
let runtimeWsClient: RosWebSocketClient | null = null;
let runtimeMockSim: MockSwarmSimulator | null = null;
let armedFlightAnchorMs: number | null = null;
let validatorWarmupAnchorMs: number = performance.now();
let localPulseStartedMs = 0;
let localPulseTimer: number | null = null;
let ingestSuspended = false;
let sessionEpoch = 1;
let transitionSeq = 0;
const flightRecorder = new FlightTelemetryRecorder();

const alertLatch = {
  driftIds: new Set<string>(),
  proxPairs: new Set<string>(),
  locLostIds: new Set<string>(),
  lowBatIds: new Set<string>(),
  seenSwarmEvents: new Set<string>(),
  lastAckCmdId: '',
  geofence: false,
  fov: false,
};

function clearAlertLatches(): void {
  alertLatch.driftIds.clear();
  alertLatch.proxPairs.clear();
  alertLatch.locLostIds.clear();
  alertLatch.lowBatIds.clear();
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
    if (startSnap.tour.active) {
      get().stopTour();
    }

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
    if (cur.tour.active) {
      get().stopTour();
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
    'hover',
    initialParams,
    performance.now(),
    { sourceMode: 'live', wsConnected: false, rawFsmState: null }
  );

  const initialPreFlight = runPreFlightValidation('hover', initialParams, {
    sourceMode: 'live',
    wsConnected: false,
    videoHealthy: false,
    drones: initialEval.drones,
    estopPublishable: false,
  });

  const initialPhysChecks: PhysicalChecklistState = {
    tags_mounted: false,
    tag_size_verified: false,
    tag_nose_orientation: false,
    arena_clear: false,
  };
  const initialTagSizeM =
    PROFILE_CAMERA_DEFAULTS[initialConfig.profileId].tagSizeM ??
    VALIDATOR_THRESHOLDS.defaultDroneTagSizeM;

  const initialPreflightSnapshot = resolveUnifiedPreFlightStatus({
    sourceMode: 'live',
    profileId: initialConfig.profileId,
    activeMode: 'hover',
    params: initialParams,
    drones: initialEval.drones,
    wsConnected: false,
    discoveredTopics: [],
    videoHealth: null,
    liveRosSnapshot: null,
    liveRosAgeMs: Infinity,
    physicalChecks: initialPhysChecks,
    motorClearances: {},
    motorPulse: null,
    pulsedMotors: {},
    topicConfig: initialConfig,
    configuredTagSizeM: initialTagSizeM,
    originTagSizeM: VALIDATOR_THRESHOLDS.defaultOriginTagSizeM,
    mockScenario: 'all_pass',
    warmupStartedMs: validatorWarmupAnchorMs,
    nowMs: performance.now(),
    overrideCount: 0,
  });

  const publishPreflightAckIfLive = async (payload: PreFlightAckPayload) => {
    const cur = get();
    if (cur.sourceMode !== 'live' || !runtimeWsClient?.isConnected()) return;
    const ackTopic =
      cur.topicConfig.validatorTopics?.preflightAck ||
      VALIDATOR_TOPICS.preflightAck;
    const canPub = cur.discoveredTopics.some(
      (t) => t.name === ackTopic && t.publishable
    );
    if (!canPub) return;
    await runtimeWsClient.dispatchRawPublish(
      ackTopic,
      'std_msgs/msg/String',
      { data: JSON.stringify(payload) },
      700
    );
  };

  return {
    sourceMode: 'live',
    activeMode: 'hover',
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
    arucoFloorStatus: EMPTY_FLOOR_STATUS,

    fsmStage: null,
    rawFsmText: null,
    swarmState: null,
    hoverFrozen: false,
    cycleCurrent: null,
    flightElapsedSec: null,

    drones: initialEval.drones,
    kpis: initialEval.kpis,
    preFlightReport: initialPreFlight,
    preflightSnapshot: initialPreflightSnapshot,
    physicalChecks: initialPhysChecks,
    motorClearances: {},
    pulsedMotors: {},
    motorPulse: null,
    configuredTagSizeM: initialTagSizeM,
    originTagSizeM: VALIDATOR_THRESHOLDS.defaultOriginTagSizeM,
    bypassLocalization: false,
    mockValidatorScenario: 'all_pass',
    overrideModal: { open: false, pendingCommand: null },
    overrideHistory: [],
    flightLaunchedWithOverride: false,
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
    preferredValidatorTab: 'sensors',
    validatorTabSyncNonce: 0,
    liveGraphsModalOpen: false,
    configDrawerOpen: false,
    pidDrawerOpen: false,
    pidGains: structuredClone(DEFAULT_PID_GAINS),
    pidLoading: false,
    pidOnlineControllers: [],
    pidConfigPath: null,
    pidStatusMsg: null,
    topicsDrawerOpen: false,
    postFlightModalOpen: false,
    tour: INITIAL_TOUR_STATE,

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
                `Active formation: ${formatTaskModeLabel(get().activeMode)}`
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

            if (!cur.bypassLocalization && d.hasOdom && d.locLost) {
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

            // Live mid-flight critical low-battery Safe Land alert!
            const inFlight =
              Boolean(d.armed) ||
              (d.rcPwm?.aux4 ?? 0) >= 1400 ||
              (d.hasOdom && (d.position?.z ?? 0) > 0.18);
            const critBat =
              d.batteryState === 2 ||
              (d.batteryV !== null &&
                d.batteryV <
                  (inFlight
                    ? VALIDATOR_THRESHOLDS.batteryInFlightCriticalV
                    : VALIDATOR_THRESHOLDS.batteryAdvisoryV));
            if (critBat && (d.batteryV !== null || d.batteryState === 2)) {
              const vStr = d.batteryV !== null ? `${d.batteryV.toFixed(2)} V` : 'State 2';
              if (!alertLatch.lowBatIds.has(d.id)) {
                alertLatch.lowBatIds.add(d.id);
                pushLog(
                  'ALERTS',
                  'error',
                  inFlight
                    ? `CRITICAL IN-FLIGHT BATTERY (${d.namespace}: ${vStr})`
                    : `Low Pre-Flight Battery (${d.namespace}: ${vStr})`,
                  inFlight
                    ? `1S LiPo critical (State=${d.batteryState ?? 'N/A'}, ${vStr}) — click SAFE LAND immediately!`
                    : `Replace 1S LiPo pack before arming.`
                );
              }
            } else if (
              d.batteryState !== 2 &&
              d.batteryV !== null &&
              d.batteryV > VALIDATOR_THRESHOLDS.batteryInFlightNominalV &&
              alertLatch.lowBatIds.has(d.id)
            ) {
              alertLatch.lowBatIds.delete(d.id);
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
            bypassLocalization: cur.bypassLocalization,
          }
        );

        let updatedPulse = cur.motorPulse;
        if (updatedPulse?.active && localPulseStartedMs > 0) {
          const remMs = Math.max(
            0,
            Math.round(updatedPulse.duration_ms - (nowMs - localPulseStartedMs))
          );
          updatedPulse = remMs > 0 ? { ...updatedPulse, remaining_ms: remMs } : null;
        }

        const liveRosSnap = telemetryBuffer.preflightStatus;
        const liveRosAgeMs =
          telemetryBuffer.lastPreflightMs > 0
            ? nowMs - telemetryBuffer.lastPreflightMs
            : Infinity;

        // Auto-clear motor clearance & pulsed badges if a grounded drone tilts beyond limit
        let nextMotorClearances = cur.motorClearances;
        let nextPulsedMotors = cur.pulsedMotors;
        let motorStateChanged = false;
        if (!cur.preflightSnapshot.latched) {
          for (const d of drones) {
            const tiltMag = Math.hypot(d.rollDeg ?? 0, d.pitchDeg ?? 0);
            if (tiltMag > MOTOR_TEST_LIMITS.invalidateTiltDeg) {
              if (
                nextMotorClearances[d.namespace] === 'PASS' ||
                (nextPulsedMotors[d.namespace]?.length ?? 0) > 0
              ) {
                if (!motorStateChanged) {
                  nextMotorClearances = { ...nextMotorClearances };
                  nextPulsedMotors = { ...nextPulsedMotors };
                  motorStateChanged = true;
                }
                nextMotorClearances[d.namespace] = 'PENDING';
                delete nextPulsedMotors[d.namespace];
              }
            }
          }
        }

        const preflightSnapshot = resolveUnifiedPreFlightStatus({
          sourceMode: cur.sourceMode,
          profileId: cur.topicConfig.profileId,
          activeMode: cur.activeMode,
          params: cur.formationParams,
          drones,
          wsConnected: cur.wsConnected,
          discoveredTopics: cur.discoveredTopics,
          videoHealth: cur.videoHealth,
          liveRosSnapshot: liveRosSnap,
          liveRosAgeMs,
          physicalChecks: cur.physicalChecks,
          motorClearances: nextMotorClearances,
          motorPulse: updatedPulse,
          pulsedMotors: nextPulsedMotors,
          topicConfig: cur.topicConfig,
          configuredTagSizeM: cur.configuredTagSizeM,
          originTagSizeM: cur.originTagSizeM,
          mockScenario: cur.mockValidatorScenario,
          warmupStartedMs: validatorWarmupAnchorMs,
          nowMs,
          overrideCount: cur.overrideHistory.length,
          bypassLocalization: cur.bypassLocalization,
        });

        telemetryBuffer.pushContinuousSample(drones, kpis, nowMs);

        if (flightRecorder.isRecording()) {
          flightRecorder.sampleTick(
            cur.activeMode,
            latestSwarmSnap?.fsm_state ?? cur.fsmStage,
            drones,
            kpis,
            latestSwarmSnap?.formation?.target_radius ?? null,
            latestSwarmSnap?.formation?.target_line_length_m ?? null,
            cur.flightLaunchedWithOverride,
            latestSwarmSnap?.fsm_state ?? null,
            preflightSnapshot.swarm_verdict,
            nowMs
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
          arucoFloorStatus:
            cur.sourceMode === 'live'
              ? readArucoFloorStatus(telemetryBuffer.arucoDiagnostics)
              : EMPTY_FLOOR_STATUS,
          preFlightReport,
          preflightSnapshot,
          ...(motorStateChanged
            ? {
                motorClearances: nextMotorClearances,
                pulsedMotors: nextPulsedMotors,
              }
            : {}),
          motorPulse: updatedPulse,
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
    requestModeSwitch: (mode) => {
      void get().dispatchTaskWithParams(mode);
    },
    requestSessionRestart: () => interceptOrRunTransition({ kind: 'restart_session' }),

    setSourceMode: (mode) => interceptOrRunTransition({ kind: 'switch_source', nextSource: mode }),
    setActiveMode: (mode) => {
      void get().dispatchTaskWithParams(mode);
    },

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
      const isExplicitPreset = nextConfig.profileId !== 'custom';
      const camDef = PROFILE_CAMERA_DEFAULTS[nextConfig.profileId];
      const nextParams: FormationParams = {
        ...get().formationParams,
        numDrones: nextConfig.drones.length,
        ...(isExplicitPreset
          ? {
              cameraHfovDeg: camDef.hfovDeg,
              cameraAspectRatio: camDef.aspectRatio,
            }
          : {}),
      };
      runtimeAdapter?.updateConfig(nextConfig);
      runtimeMockSim?.updateConfigAndParams(nextConfig, nextParams, true);

      if (!isMock) {
        runtimeWsClient?.start(nextConfig.wsUrl);
        void publishPreflightAckIfLive({
          action: 'SET_PROFILE',
          profile_id: nextConfig.profileId,
          num_drones: nextConfig.drones.length,
        });
      }

      set({
        topicConfig: nextConfig,
        formationParams: nextParams,
        ...(isExplicitPreset ? { configuredTagSizeM: camDef.tagSizeM } : {}),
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

    dispatchTaskWithParams: async (nextMode, paramPatch) => {
      const cur = get();
      const targetMode = nextMode ?? cur.activeMode;
      const nextParams: FormationParams = paramPatch
        ? { ...cur.formationParams, ...paramPatch }
        : cur.formationParams;
      if (paramPatch) {
        get().updateFormationParams(paramPatch);
      }
      const modeChanged = targetMode !== cur.activeMode;
      set({ activeMode: targetMode, hoverFrozen: false });

      if (cur.sourceMode === 'mock') {
        runtimeMockSim?.switchModeLive(targetMode, nextParams);
        const title = `${formatTaskModeLabel(targetMode)} — Live Switch (Mock Sim)`;
        const detail = `z_base=${nextParams.zBase.toFixed(2)}m, dx=${(nextParams.deltaX ?? 0.4).toFixed(2)}m, R=${nextParams.circleRadius.toFixed(2)}m, d=${nextParams.lineSpacing.toFixed(2)}m`;
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: true,
            title,
            detail,
            timestampMs: Date.now(),
          },
        });
        pushLog('COMMANDS', 'success', title, detail);
        return;
      }

      if (!runtimeWsClient?.isConnected()) {
        if (modeChanged || paramPatch) {
          pushLog(
            'COMMANDS',
            'info',
            `Selected ${formatTaskModeLabel(targetMode)}`,
            'WS offline — task & parameters queued locally.'
          );
        }
        return;
      }

      const rosTask = targetMode === 'circle_wave' ? 'circular_wave' : targetMode;
      const payload = {
        task: rosTask,
        z_base: nextParams.zBase,
        delta_x: nextParams.deltaX ?? 0.4,
        delta_y: nextParams.deltaY ?? 0.0,
        move_duration: nextParams.moveDurationSec ?? 2.5,
        radius: nextParams.circleRadius,
        line_spacing: nextParams.lineSpacing,
        amplitude: nextParams.amplitude,
        t_rot: nextParams.tRot,
        t_wave: nextParams.tWave,
        line_axis: nextParams.lineAxis,
        line_in_place: Boolean(nextParams.lineInPlace),
      };
      const res = await runtimeWsClient.dispatchRawPublish(
        '/swarm/set_task',
        'std_msgs/msg/String',
        { data: JSON.stringify(payload) },
        900
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `${formatTaskModeLabel(targetMode)} — ${res.ok ? 'ROS ACK' : 'FAILED'}`,
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog(
        'COMMANDS',
        res.ok ? 'success' : 'warn',
        `Set Task -> ${formatTaskModeLabel(targetMode)}`,
        res.message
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
      if (isEStop && cur.tour.active) {
        get().stopTour();
      }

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

      // Sync selected trajectory & parameters BEFORE triggering arm/takeoff/start_wave in Live WS
      if (
        (action === 'arm' ||
          action === 'per_drone_arm' ||
          action === 'takeoff' ||
          action === 'start_wave') &&
        runtimeWsClient.isConnected()
      ) {
        const canSetTask = cur.discoveredTopics.some(
          (t) => t.name === '/swarm/set_task' && t.publishable
        );
        if (canSetTask) {
          const p = cur.formationParams;
          const rosTask = cur.activeMode === 'circle_wave' ? 'circular_wave' : cur.activeMode;
          await runtimeWsClient.dispatchRawPublish(
            '/swarm/set_task',
            'std_msgs/msg/String',
            {
              data: JSON.stringify({
                task: rosTask,
                z_base: p.zBase,
                delta_x: p.deltaX ?? 0.4,
                delta_y: p.deltaY ?? 0.0,
                move_duration: p.moveDurationSec ?? 2.5,
                radius: p.circleRadius,
                line_spacing: p.lineSpacing,
                amplitude: p.amplitude,
                t_rot: p.tRot,
                t_wave: p.tWave,
                line_axis: p.lineAxis,
                line_in_place: Boolean(p.lineInPlace),
              }),
            },
            700
          );
        }
      }

      // Hardware Pluto fan-out: trigger per-drone /d{id}_arm SetBool services whenever configured
      // (preserve even if user customized fleet size/tag IDs in ConfigMapperDrawer).
      const usesSetBoolArm =
        cur.topicConfig.profileId === 'hardware_pluto' ||
        (cur.topicConfig.commands.per_drone_arm?.transport === 'service' &&
          cur.topicConfig.commands.per_drone_arm?.interfaceType === 'std_srvs/srv/SetBool');
      if (usesSetBoolArm && (action === 'arm' || action === 'disarm')) {
        const wantArm = action === 'arm';
        const targetSlots = wantArm
          ? cur.topicConfig.drones
          : cur.topicConfig.drones.filter((_, idx) => {
              const liveD = cur.drones[idx];
              return !liveD || liveD.selfHealingStatus !== 'EVICTED';
            });
        const srvTemplate =
          cur.topicConfig.commands.per_drone_arm?.targetTemplate || '/{ns}_arm';
        const srvTargets = targetSlots
          .map((s, idx) => resolveTopicTemplate(srvTemplate, s, idx))
          .filter((srvName) =>
            cur.discoveredServices.some(
              (srv) => srv.name === srvName && srv.callable
            )
          );
        if (srvTargets.length > 0) {
          const results = await Promise.all(
            srvTargets.map((srvName) =>
              runtimeWsClient!.dispatchCommand(
                {
                  label: wantArm ? 'Hardware Arm' : 'Hardware Disarm',
                  transport: 'service',
                  targetTemplate: srvName,
                  interfaceType: 'std_srvs/srv/SetBool',
                  payload: { data: wantArm },
                },
                srvName,
                1500
              )
            )
          );
          const allOk = results.every((r) => r.ok);
          const canSwarmArm = cur.discoveredTopics.some(
            (t) => t.name === '/swarm/arm' && t.publishable
          );
          if (canSwarmArm) {
            void runtimeWsClient!.dispatchRawPublish(
              '/swarm/arm',
              'std_msgs/msg/Bool',
              { data: wantArm },
              700
            );
          }
          if (wantArm) {
            telemetryBuffer.clearEvictionsForReset();
            set({
              hoverFrozen: false,
              swarmState: telemetryBuffer.swarmState,
            });
          } else {
            set({ flightLaunchedWithOverride: false });
          }
          telemetryBuffer.setAllArmed(wantArm, performance.now());
          set({
            commandBanner: {
              id: `bnr_${Date.now()}`,
              isEStop: false,
              ok: allOk,
              title: `${binding.label} Fan-Out — ${allOk ? 'ROS ACK' : 'PARTIAL'}`,
              detail: `Dispatched SetBool(${wantArm}) across ${srvTargets.join(', ')}`,
              timestampMs: Date.now(),
            },
          });
          pushLog(
            'COMMANDS',
            allOk ? 'success' : 'warn',
            `${binding.label} Per-Drone SetBool`,
            `Called ${srvTargets.join(', ')} -> ok=${allOk}`
          );
          return;
        }
      }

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
        } else if (action === 'per_drone_arm' && slot) {
          telemetryBuffer.updateArmed(slot.id, true, performance.now());
        } else if (action === 'arm') {
          telemetryBuffer.clearEvictionsForReset();
          telemetryBuffer.setAllArmed(true, performance.now());
          set({ hoverFrozen: false, swarmState: telemetryBuffer.swarmState });
        } else if (
          action === 'land' ||
          action === 'per_drone_land' ||
          action === 'start_wave' ||
          action === 'takeoff'
        ) {
          set({ hoverFrozen: false });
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

    armDrone: async (droneNamespace) => {
      const idx = get().topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      if (idx >= 0) {
        await get().executeCommand('per_drone_arm', idx);
      }
    },

    landDrone: async (droneNamespace) => {
      const idx = get().topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      if (idx >= 0) {
        await get().executeCommand('per_drone_land', idx);
      }
    },

    calibrateDroneAcc: async (droneNamespace) => {
      const cur = get();
      const idx = cur.topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      const srvName = `/${idx >= 0 ? `d${idx + 1}` : droneNamespace}_calibrate_acc`;
      if (cur.sourceMode === 'mock') {
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: true,
            title: `ACC Calibration (${droneNamespace}) — ACK (Mock)`,
            detail: `MSP_ACC_CALIBRATION (205) simulated for ${droneNamespace}`,
            timestampMs: Date.now(),
          },
        });
        pushLog('COMMANDS', 'success', `Calibrate ACC (${droneNamespace})`, `Simulated ${srvName}`);
        return;
      }
      if (!runtimeWsClient) return;
      const res = await runtimeWsClient.dispatchCommand(
        {
          label: `Calibrate ACC (${droneNamespace})`,
          transport: 'service',
          targetTemplate: srvName,
          interfaceType: 'std_srvs/srv/Trigger',
          payload: {},
        },
        srvName,
        2000
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `Calibrate ACC (${droneNamespace}) — ${res.ok ? 'ROS ACK' : 'REFUSED'}`,
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog('COMMANDS', res.ok ? 'success' : 'warn', `Calibrate ACC (${droneNamespace})`, res.message);
    },

    alignDroneNosePlusX: async (droneNamespace) => {
      const cur = get();
      const idx = cur.topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      const topic = `/${idx >= 0 ? `d${idx + 1}` : droneNamespace}_align_nose`;
      if (cur.sourceMode === 'mock' || !runtimeWsClient) {
        set({
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: true,
            title: `Align Nose +X (${droneNamespace}) — ACK`,
            detail: `Calibrated marker_nose_deg along floor +X (${topic})`,
            timestampMs: Date.now(),
          },
        });
        pushLog('COMMANDS', 'success', `Align Nose +X (${droneNamespace})`, `Published align_plus_x -> ${topic}`);
        return;
      }
      const res = await runtimeWsClient.dispatchRawPublish(
        topic,
        'std_msgs/msg/String',
        { data: JSON.stringify({ mode: 'align_plus_x' }) },
        900
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `Align Nose +X (${droneNamespace}) — ${res.ok ? 'ROS ACK' : 'FAILED'}`,
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog('COMMANDS', res.ok ? 'success' : 'warn', `Align Nose +X (${droneNamespace})`, res.message);
    },

    sendFloorCalCmd: async (action) => {
      const cur = get();
      const labels: Record<typeof action, string> = {
        add_point: 'Sample Floor Point',
        cancel_sample: 'Cancel Floor Sample',
        undo: 'Undo Floor Point',
        clear: 'Clear Floor Calibration',
        reset_tracks: 'Reset Marker KF Tracks',
        reset_center: 'Reset Circle Center (0, 0)',
      };
      if (cur.sourceMode === 'mock' || !runtimeWsClient) {
        pushLog('COMMANDS', 'info', labels[action], 'Floor calibration is only used in LIVE WS camera mode.');
        return;
      }
      const res = await runtimeWsClient.dispatchRawPublish(
        '/aruco/floor_cal_cmd',
        'std_msgs/msg/String',
        { data: action },
        900
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `${labels[action]} — ${res.ok ? 'ROS ACK' : 'FAILED'}`,
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog('COMMANDS', res.ok ? 'success' : 'warn', labels[action], res.message);
    },

    setCameraCenterNorm: async (nx, ny) => {
      const cur = get();
      if (cur.sourceMode === 'mock' || !runtimeWsClient) {
        pushLog('COMMANDS', 'info', 'Set Circle Center', 'Mouse center picking is used in LIVE WS camera mode.');
        return;
      }
      const cnx = Math.min(1, Math.max(0, Number(nx)));
      const cny = Math.min(1, Math.max(0, Number(ny)));
      const res = await runtimeWsClient.dispatchRawPublish(
        '/aruco/floor_cal_cmd',
        'std_msgs/msg/String',
        {
          data: JSON.stringify({
            cmd: 'set_center_norm',
            nx: Number(cnx.toFixed(4)),
            ny: Number(cny.toFixed(4)),
          }),
        },
        900
      );
      set({
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `Set Circle Center — ${res.ok ? 'SENT' : 'FAILED'}`,
          detail: `Camera click (${(cnx * 100).toFixed(1)}%, ${(cny * 100).toFixed(1)}%) -> /aruco/floor_cal_cmd`,
          timestampMs: Date.now(),
        },
      });
      pushLog(
        'COMMANDS',
        res.ok ? 'success' : 'warn',
        'Set Circle Center',
        `Image click (${(cnx * 100).toFixed(1)}%, ${(cny * 100).toFixed(1)}%) -> /aruco/floor_cal_cmd`
      );
    },

    killOrEvictDrone: async (droneNamespace, reason = 'manual_disarm') => {
      const cur = get();
      const idx = cur.topicConfig.drones.findIndex(
        (d) => d.namespace === droneNamespace
      );
      // On physical Pluto hardware (or custom SetBool arm mapping), send direct /dN_arm SetBool(false)
      const usesSetBoolDisarm =
        cur.topicConfig.profileId === 'hardware_pluto' ||
        (cur.topicConfig.commands.per_drone_disarm?.transport === 'service' &&
          cur.topicConfig.commands.per_drone_disarm?.interfaceType === 'std_srvs/srv/SetBool');
      if (cur.sourceMode === 'live' && usesSetBoolDisarm && idx >= 0) {
        await get().executeCommand('per_drone_disarm', idx);
      }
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
    openPreFlightToTab: (tab) =>
      set((s) => ({
        preFlightOpen: true,
        preferredValidatorTab: tab,
        validatorTabSyncNonce: s.validatorTabSyncNonce + 1,
      })),
    openPreFlightToFirstFailure: () => {
      const cur = get();
      const summary = evaluateTopBarGateSummary(
        cur.preflightSnapshot,
        cur.topicConfig.profileId
      );
      set((s) => ({
        preFlightOpen: true,
        preferredValidatorTab: summary.firstFailingTab,
        validatorTabSyncNonce: s.validatorTabSyncNonce + 1,
      }));
    },
    setLiveGraphsModalOpen: (open) => set({ liveGraphsModalOpen: open }),
    setConfigDrawerOpen: (open) => set({ configDrawerOpen: open }),
    setPidDrawerOpen: (open) => set({ pidDrawerOpen: open }),
    loadPidGains: async (source = 'live') => {
      const cur = get();
      if (cur.sourceMode === 'mock') {
        set({
          pidGains: source === 'yaml' ? structuredClone(DEFAULT_PID_GAINS) : cur.pidGains,
          pidOnlineControllers: cur.topicConfig.drones.map((_, idx) => `d${idx + 1}`),
          pidConfigPath: '~/.ros/pluto_trajectory_controller/pid_gains.yaml (Mock)',
          pidStatusMsg:
            source === 'yaml'
              ? 'Reset to default Mock gains.'
              : 'Synced live Mock gains.',
        });
        return;
      }
      if (!runtimeWsClient?.isConnected()) {
        set({ pidStatusMsg: 'WebSocket offline — editing local draft gains.' });
        return;
      }
      set({ pidLoading: true });
      const res = await runtimeWsClient.dispatchCustomRequest(
        { op: 'pid_get', source },
        'pid_tuner',
        2500
      );
      const data = res.data as Record<string, unknown> | undefined;
      const loadedGains = data?.gains as PidGainsMap | undefined;
      const controllers = Array.isArray(data?.controllers)
        ? (data.controllers as unknown[]).map((c) => String(c))
        : [];
      const cfgPath =
        typeof data?.config_path === 'string' ? data.config_path : null;
      set({
        pidLoading: false,
        pidGains: loadedGains ? structuredClone(loadedGains) : cur.pidGains,
        pidOnlineControllers: controllers,
        pidConfigPath: cfgPath,
        pidStatusMsg: res.message,
      });
    },
    applyPidGains: async (gains, droneIds, save) => {
      const cur = get();
      if (cur.sourceMode === 'mock') {
        set({
          pidGains: structuredClone(gains),
          pidStatusMsg: `Applied ${save ? '& saved ' : ''}PID gains to Mock drones [${droneIds.map((d) => `d${d}`).join(', ')}]`,
          commandBanner: {
            id: `bnr_${Date.now()}`,
            isEStop: false,
            ok: true,
            title: `PID Tuner ${save ? 'Apply & Save' : 'Live Apply'} — ACK (Mock)`,
            detail: `Controllers d${droneIds.join(', d')} updated cleanly`,
            timestampMs: Date.now(),
          },
        });
        pushLog('COMMANDS', 'success', 'PID Gains Updated (Mock)', `Target controllers: d${droneIds.join(', d')}`);
        return;
      }
      if (!runtimeWsClient?.isConnected()) {
        set({ pidStatusMsg: 'WebSocket offline — cannot push SetParameters.' });
        return;
      }
      set({ pidLoading: true });
      const res = await runtimeWsClient.dispatchCustomRequest(
        { op: 'pid_set', gains, drone_ids: droneIds, save },
        'pid_tuner',
        3200
      );
      const data = res.data as Record<string, unknown> | undefined;
      const controllers = Array.isArray(data?.controllers)
        ? (data.controllers as unknown[]).map((c) => String(c))
        : cur.pidOnlineControllers;
      const cfgPath =
        typeof data?.config_path === 'string'
          ? data.config_path
          : cur.pidConfigPath;
      set({
        pidLoading: false,
        pidGains: res.ok ? structuredClone(gains) : cur.pidGains,
        pidOnlineControllers: controllers,
        pidConfigPath: cfgPath,
        pidStatusMsg: res.message,
        commandBanner: {
          id: `bnr_${Date.now()}`,
          isEStop: false,
          ok: res.ok,
          title: `PID Tuner ${save ? 'Apply & Save' : 'Live Apply'} — ${res.ok ? 'ROS ACK' : 'FAILED'}`,
          detail: res.message,
          timestampMs: Date.now(),
        },
      });
      pushLog('COMMANDS', res.ok ? 'success' : 'error', 'PID Tuner Update', res.message);
    },
    setTopicsDrawerOpen: (open) =>
      set({
        topicsDrawerOpen: open,
        topicStats: open
          ? telemetryBuffer.getTopicStatsSnapshot(performance.now())
          : get().topicStats,
      }),
    setPostFlightModalOpen: (open) => set({ postFlightModalOpen: open }),

    startTour: (trackId = 'cockpit') => {
      const cur = get();
      if (
        cur.sourceMode !== 'mock' ||
        cur.transitionState.active ||
        cur.safetyGuard.open ||
        cur.overrideModal.open
      ) {
        return;
      }
      const track = TOUR_TRACKS[trackId];
      if (!track || track.steps.length === 0) return;

      const { openedPanel, ...panelPatch } = computeTourPanelPatch(
        cur.tour.openedPanel,
        track.steps[0]
      );
      set({
        preFlightOpen: false,
        configDrawerOpen: false,
        ...panelPatch,
        topicsDrawerOpen: false,
        postFlightModalOpen: false,
        liveGraphsModalOpen: false,
        tour: {
          active: true,
          trackId,
          stepIndex: 0,
          openedPanel,
        },
      });
    },

    stopTour: () => {
      const cur = get();
      if (!cur.tour.active) return;
      const closePatch: Partial<SwarmStoreState> = {};
      if (cur.tour.openedPanel === 'preflight') {
        closePatch.preFlightOpen = false;
      } else if (cur.tour.openedPanel === 'config') {
        closePatch.configDrawerOpen = false;
      }
      set({
        ...closePatch,
        tour: INITIAL_TOUR_STATE,
      });
    },

    jumpToTourStep: (index) => {
      const cur = get();
      if (!cur.tour.active) return;
      const track = TOUR_TRACKS[cur.tour.trackId];
      if (!track || track.steps.length === 0) {
        get().stopTour();
        return;
      }
      const clamped = Math.max(
        0,
        Math.min(track.steps.length - 1, Math.floor(index))
      );
      const nextStep = track.steps[clamped];
      const { openedPanel, ...panelPatch } = computeTourPanelPatch(
        cur.tour.openedPanel,
        nextStep
      );
      set({
        ...panelPatch,
        tour: {
          ...cur.tour,
          stepIndex: clamped,
          openedPanel,
        },
      });
    },

    nextTourStep: () => {
      const cur = get();
      if (!cur.tour.active) return;
      const track = TOUR_TRACKS[cur.tour.trackId];
      if (!track || cur.tour.stepIndex >= track.steps.length - 1) {
        get().stopTour();
        return;
      }
      get().jumpToTourStep(cur.tour.stepIndex + 1);
    },

    prevTourStep: () => {
      const cur = get();
      if (!cur.tour.active || cur.tour.stepIndex <= 0) return;
      get().jumpToTourStep(cur.tour.stepIndex - 1);
    },

    getWavePhaseRad: () =>
      get().sourceMode === 'mock' ? (runtimeMockSim?.getWavePhaseRad() ?? 0) : 0,

    setPhysicalChecks: async (patch, confirmAll = false) => {
      const next: PhysicalChecklistState = confirmAll
        ? {
            tags_mounted: true,
            tag_size_verified: true,
            tag_nose_orientation: true,
            arena_clear: true,
          }
        : { ...get().physicalChecks, ...patch };
      set({ physicalChecks: next });
      await publishPreflightAckIfLive({
        action: 'SET_PHYSICAL_CHECKS',
        checks: next,
        confirm_all: confirmAll,
      });
    },

    setMotorClearance: async (droneIdOrAll, status) => {
      const cur = get();
      const next = { ...cur.motorClearances };
      if (droneIdOrAll === 'ALL') {
        for (const d of cur.topicConfig.drones) {
          next[d.namespace] = status;
        }
      } else {
        next[droneIdOrAll] = status;
      }
      set({ motorClearances: next });
      await publishPreflightAckIfLive({
        action: 'SET_MOTOR_CLEARANCE',
        all_drones: droneIdOrAll === 'ALL',
        drone_id: droneIdOrAll === 'ALL' ? undefined : droneIdOrAll,
        status,
      });
    },

    setConfiguredTagSizeM: async (tagSizeM, originSizeM) => {
      const clamped = Math.max(0.015, Math.min(0.5, tagSizeM));
      const origClamped =
        originSizeM !== undefined
          ? Math.max(0.015, Math.min(0.5, originSizeM))
          : get().originTagSizeM;
      set({ configuredTagSizeM: clamped, originTagSizeM: origClamped });
      await publishPreflightAckIfLive({
        action: 'SET_TAG_SIZE',
        drone_tag_size_m: clamped,
        origin_tag_size_m: origClamped,
      });
    },

    setBypassLocalization: async (enabled) => {
      const next = Boolean(enabled);
      set({ bypassLocalization: next });
      const cur = get();
      if (cur.sourceMode === 'live' && runtimeWsClient?.isConnected()) {
        const canBypassTopic = cur.discoveredTopics.some(
          (t) => t.name === '/swarm/bypass_localization' && t.publishable
        );
        if (canBypassTopic) {
          await runtimeWsClient.dispatchRawPublish(
            '/swarm/bypass_localization',
            'std_msgs/msg/Bool',
            { data: next },
            700
          );
        }
      }
      await publishPreflightAckIfLive({
        action: 'SET_BYPASS_LOCALIZATION',
        enabled: next,
      });
      pushLog(
        'COMMANDS',
        next ? 'warn' : 'info',
        next
          ? 'Bypass Localization ENABLED (No-Cam Arm)'
          : 'Bypass Localization DISABLED (Full Odom Mode)',
        next
          ? 'Localization matrix errors masked and trajectory_controller unlocked for in-place arming (IMU still required).'
          : 'Restored overhead camera & odometry pre-flight requirements.'
      );
    },

    dispatchMotorTest: async (req) => {
      const cur = get();
      if (req.scope === 'stop_all' || req.action === 'STOP_ALL' || req.stop) {
        await get().stopAllMotors();
        return;
      }
      const anyArmed = cur.drones.some(
        (d) => d.armed === true && cur.sourceMode === 'live'
      );
      if (anyArmed) {
        pushLog(
          'ALERTS',
          'error',
          'Motor Spin Rejected (ARMED)',
          'Bench motor spin test is strictly locked while any drone is ARMED.'
        );
        return;
      }

      const safePwm = Math.max(
        MOTOR_TEST_LIMITS.minSpinPwm,
        Math.min(
          MOTOR_TEST_LIMITS.hardBackendCeilingPwm,
          Math.round(req.pwm ?? MOTOR_TEST_LIMITS.defaultPwm)
        )
      );
      const safeDur = Math.max(
        MOTOR_TEST_LIMITS.minDurationMs,
        Math.min(
          MOTOR_TEST_LIMITS.maxDurationMs,
          Math.round(req.duration_ms ?? MOTOR_TEST_LIMITS.defaultDurationMs)
        )
      );
      const activeIds = cur.drones
        .filter((d) => d.selfHealingStatus !== 'EVICTED')
        .map((d) => d.namespace);
      const fallbackNs = cur.topicConfig.drones[0]?.namespace ?? '';
      const targetDrones =
        req.scope === 'swarm'
          ? activeIds
          : [req.drone_id ?? activeIds[0] ?? fallbackNs].filter(Boolean);
      if (targetDrones.length === 0) return;

      const layoutMotorIds = (
        cur.preflightSnapshot.motor_layout ?? PRIMUS_V5_MOTOR_LAYOUT
      ).map((m) => m.id);
      const targetMotors =
        req.scope === 'motor'
          ? [req.motor_id ?? layoutMotorIds[0] ?? 'M5']
          : req.motors && req.motors.length > 0
            ? req.motors
            : [...layoutMotorIds];

      if (localPulseTimer !== null) {
        window.clearTimeout(localPulseTimer);
        localPulseTimer = null;
      }
      localPulseStartedMs = performance.now();
      const totalUiMs =
        req.scope === 'swarm' && (req.mode ?? 'sequential') === 'sequential'
          ? safeDur * targetDrones.length + 200 * Math.max(0, targetDrones.length - 1)
          : safeDur;

      const nextPulsed: Record<string, string[]> = { ...cur.pulsedMotors };
      for (const ns of targetDrones) {
        const existing = new Set(nextPulsed[ns] ?? []);
        for (const mId of targetMotors) existing.add(mId);
        nextPulsed[ns] = Array.from(existing);
      }

      set({
        pulsedMotors: nextPulsed,
        motorPulse: {
          active: true,
          scope: req.scope,
          mode: req.mode ?? 'sequential',
          drones: targetDrones,
          motors: targetMotors,
          pwm: safePwm,
          duration_ms: totalUiMs,
          remaining_ms: totalUiMs,
        },
      });
      localPulseTimer = window.setTimeout(() => {
        set({ motorPulse: null });
        localPulseTimer = null;
      }, totalUiMs + 60);

      const motorTestTopic =
        cur.topicConfig.validatorTopics?.motorTest || VALIDATOR_TOPICS.motorTest;
      if (cur.sourceMode === 'live' && runtimeWsClient?.isConnected()) {
        const canMotorTopic = cur.discoveredTopics.some(
          (t) => t.name === motorTestTopic && t.publishable
        );
        if (canMotorTopic) {
          await runtimeWsClient.dispatchRawPublish(
            motorTestTopic,
            'std_msgs/msg/String',
            {
              data: JSON.stringify({
                ...req,
                pwm: safePwm,
                duration_ms: safeDur,
              }),
            },
            700
          );
        }
        if (!cur.preflightSnapshot.validator_node_online || !canMotorTopic) {
          const directTargets =
            req.scope === 'swarm' && (req.mode ?? 'sequential') === 'sequential'
              ? targetDrones.slice(0, 1)
              : targetDrones;
          for (const ns of directTargets) {
            const droneMotorTopic = `/${ns}_motor_test`;
            const canDroneMotorTopic = cur.discoveredTopics.some(
              (t) => t.name === droneMotorTopic && t.publishable
            );
            if (!canDroneMotorTopic) continue;
            await runtimeWsClient.dispatchRawPublish(
              droneMotorTopic,
              'std_msgs/msg/String',
              {
                data: JSON.stringify({
                  action: 'SPIN',
                  motors: targetMotors,
                  pwm: safePwm,
                  duration_ms: safeDur,
                }),
              },
              700
            );
          }
        }
      }

      pushLog(
        'COMMANDS',
        'info',
        `Motor Test (${req.scope.toUpperCase()})`,
        `Spinning ${targetMotors.join(',')} on ${targetDrones.join(',')} @ ${safePwm} us (${safeDur} ms).`
      );
    },

    stopAllMotors: async () => {
      if (localPulseTimer !== null) {
        window.clearTimeout(localPulseTimer);
        localPulseTimer = null;
      }
      set({ motorPulse: null });
      const cur = get();
      const motorTestTopic =
        cur.topicConfig.validatorTopics?.motorTest || VALIDATOR_TOPICS.motorTest;
      if (cur.sourceMode === 'live' && runtimeWsClient?.isConnected()) {
        const canMotorTopic = cur.discoveredTopics.some(
          (t) => t.name === motorTestTopic && t.publishable
        );
        if (canMotorTopic) {
          await runtimeWsClient.dispatchRawPublish(
            motorTestTopic,
            'std_msgs/msg/String',
            {
              data: JSON.stringify({
                scope: 'stop_all',
                action: 'STOP_ALL',
                stop: true,
                pwm: MOTOR_TEST_LIMITS.idlePwm,
              }),
            },
            700
          );
        }
        const droneNamespaces = new Set([
          ...cur.topicConfig.drones.map((d) => d.namespace),
          ...cur.drones.map((d) => d.namespace),
        ]);
        for (const namespace of droneNamespaces) {
          const droneMotorTopic = `/${namespace}_motor_test`;
          const canDroneMotorTopic = cur.discoveredTopics.some(
            (t) => t.name === droneMotorTopic && t.publishable
          );
          if (!canDroneMotorTopic) continue;
          await runtimeWsClient.dispatchRawPublish(
            droneMotorTopic,
            'std_msgs/msg/String',
            {
              data: JSON.stringify({
                action: 'STOP',
                pwm: MOTOR_TEST_LIMITS.idlePwm,
                duration_ms: 0,
              }),
            },
            700
          );
        }
      }
      pushLog(
        'COMMANDS',
        'warn',
        'STOP ALL MOTORS Dispatched',
        `Zeroed all 8 MSP motor slots (${MOTOR_TEST_LIMITS.idlePwm} us) across fleet.`
      );
    },

    resetPreFlightForNextFlight: async (preservePhysical = false) => {
      validatorWarmupAnchorMs = performance.now();
      const resetPhys: PhysicalChecklistState = preservePhysical
        ? get().physicalChecks
        : {
            tags_mounted: false,
            tag_size_verified: false,
            tag_nose_orientation: false,
            arena_clear: false,
          };
      set({
        physicalChecks: resetPhys,
        motorClearances: {},
        pulsedMotors: {},
        motorPulse: null,
        flightLaunchedWithOverride: false,
      });
      await publishPreflightAckIfLive({
        action: 'RESET_FLIGHT',
        preserve_physical: preservePhysical,
      });
      pushLog(
        'FSM',
        'info',
        'Pre-Flight Reset for Next Flight',
        'Unlatched ground checks, cleared motor clearances, and restarted 2.5 s sensor warmup.'
      );
    },

    setMockValidatorScenario: async (scenario) => {
      if (scenario === 'warmup') {
        validatorWarmupAnchorMs = performance.now();
      } else {
        validatorWarmupAnchorMs = performance.now() - 4000;
      }
      set({
        mockValidatorScenario: scenario,
        ...(scenario === 'all_pass'
          ? {
              physicalChecks: {
                tags_mounted: true,
                tag_size_verified: true,
                tag_nose_orientation: true,
                arena_clear: true,
              },
            }
          : {}),
      });
      await publishPreflightAckIfLive({
        action: 'SET_MOCK_SCENARIO',
        scenario,
      });
      pushLog(
        'FSM',
        'info',
        `Validator Scenario -> ${scenario}`,
        `Switched Pre-Flight test scenario to '${scenario}'.`
      );
    },

    requestGuardedFlightAction: async (action) => {
      const cur = get();
      const snap = cur.preflightSnapshot;
      const summary = evaluateTopBarGateSummary(snap, cur.topicConfig.profileId);
      if (summary.tone === 'GREEN') {
        set({ flightLaunchedWithOverride: false });
        await get().executeCommand(action);
        return;
      }
      set({
        overrideModal: {
          open: true,
          pendingCommand: action,
        },
      });
    },

    cancelPreFlightOverride: () =>
      set({ overrideModal: { open: false, pendingCommand: null } }),

    confirmPreFlightOverrideAndProceed: async () => {
      const cur = get();
      const pending = cur.overrideModal.pendingCommand;
      if (!pending) {
        set({ overrideModal: { open: false, pendingCommand: null } });
        return;
      }
      const snap = cur.preflightSnapshot;
      const rec: OverrideRecord = {
        id: `ovr_${Date.now()}`,
        timestampIso: new Date().toISOString(),
        command: pending,
        verdictAtOverride: snap.swarm_verdict,
        warningCount: snap.warnings.length,
        warnings: [...snap.warnings],
      };
      set((s) => ({
        overrideModal: { open: false, pendingCommand: null },
        overrideHistory: [rec, ...s.overrideHistory],
        flightLaunchedWithOverride: true,
      }));

      const summaryReasons = snap.warnings
        .slice(0, 4)
        .map((w) => `[${w.status}] ${w.scope}.${w.check_id}: ${w.reason}`)
        .join(' | ');
      pushLog(
        'ALERTS',
        'warn',
        `PREFLIGHT_OVERRIDE (${pending.toUpperCase()} — ${snap.swarm_verdict})`,
        `Operator acknowledged ${snap.warnings.length} active warning(s) and proceeded: ${summaryReasons}`
      );

      await publishPreflightAckIfLive({
        action: 'RECORD_OVERRIDE',
        command: pending,
        warnings: snap.warnings,
        acknowledged: true,
      });

      await get().executeCommand(pending);
    },

    exportPreFlightCertificateJson: () => {
      const cur = get();
      const stamp = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19);
      const cert = {
        certificate_type: 'SWARM_PREFLIGHT_READINESS_CERTIFICATE',
        generated_at_iso: new Date().toISOString(),
        source_mode: cur.sourceMode,
        snapshot: cur.preflightSnapshot,
        formation_params: cur.formationParams,
        override_audit_log: cur.overrideHistory,
      };
      triggerBrowserDownload(
        `preflight_certificate_${cur.activeMode}_${stamp}.json`,
        JSON.stringify(cert, null, 2),
        'application/json;charset=utf-8;'
      );
      pushLog(
        'COMMANDS',
        'success',
        'Exported Pre-Flight Certificate',
        `Downloaded JSON certificate (verdict=${cur.preflightSnapshot.swarm_verdict}).`
      );
    },
  };
});
