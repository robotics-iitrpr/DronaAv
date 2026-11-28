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
  CommandActionKey,
  CommandBannerFeedback,
  DataSourceMode,
  DroneLiveSnapshot,
  EventCategory,
  EventSeverity,
  FlightSampleRow,
  FormationParams,
  FsmStage,
  LineProjectionPlane,
  OverlayVisibility,
  PostFlightSummary,
  PreFlightReport,
  ProfileId,
  SwarmKpiSummary,
  SwarmTaskMode,
  SystemEventLog,
  TopicConfig,
  TopicRuntimeStats,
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
  dismissCommandBanner: () => void;

  injectMockDriftSpike: () => void;
  triggerMockProximityBreach: () => void;
  simulateMockLocLoss: () => void;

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
const flightRecorder = new FlightTelemetryRecorder();

const alertLatch = {
  driftIds: new Set<string>(),
  proxPairs: new Set<string>(),
  locLostIds: new Set<string>(),
  geofence: false,
  fov: false,
};

function clearAlertLatches(): void {
  alertLatch.driftIds.clear();
  alertLatch.proxPairs.clear();
  alertLatch.locLostIds.clear();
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

  const initialEval = evaluateSwarmTelemetry(
    telemetryBuffer.orderedIds,
    telemetryBuffer.drones,
    null,
    'circle_wave',
    initialParams,
    performance.now()
  );

  const initialPreFlight = runPreFlightValidation('circle_wave', initialParams, {
    sourceMode: 'live',
    wsConnected: false,
    videoHealthy: false,
    drones: initialEval.drones,
    estopPublishable: false,
  });

  return {
    // Boot strictly into LIVE WS mode linked to Circular Wave ROS 2 stack
    sourceMode: 'live',
    activeMode: 'circle_wave',
    vizTab: '3d',
    linePlane: 'YZ',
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

      runtimeAdapter = new ConfigurableTopicAdapter(
        state.topicConfig,
        (detectedStage, rawText) => {
          const prev = get().fsmStage;
          if (detectedStage !== prev) {
            set({ fsmStage: detectedStage });
            pushLog(
              'FSM',
              'info',
              `FSM -> ${detectedStage}`,
              `ROS state transition: ${rawText}`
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
          } else if (!connected && wasConnected) {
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
          if (get().sourceMode !== 'live') return;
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
        {
          onTopics: (topics) => {
            if (get().sourceMode !== 'mock') return;
            telemetryBuffer.syncTopicDirectory(topics);
            set({ discoveredTopics: topics, discoveredServices: [] });
          },
          onMessage: (env) => {
            if (get().sourceMode !== 'mock') return;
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
            if (get().sourceMode !== 'mock') return;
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
        const nowMs = performance.now();
        const cur = get();
        const { drones, kpis } = evaluateSwarmTelemetry(
          telemetryBuffer.orderedIds,
          telemetryBuffer.drones,
          telemetryBuffer.originTagLocked,
          cur.activeMode,
          cur.formationParams,
          nowMs
        );

        // Edge-triggered fault logging ONLY on drones with real received telemetry
        for (const d of drones) {
          if (d.drift3dM !== null && d.drift3dM > SAFETY_THRESHOLDS.driftWarnMaxM) {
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
          flightRecorder.sampleTick(cur.activeMode, cur.fsmStage, drones, kpis);
        }

        const anyActiveFlight = drones.some(
          (d) => d.armed === true || (d.hasOdom && (d.position?.z ?? 0) > 0.15)
        );
        if (anyActiveFlight && armedFlightAnchorMs === null) {
          armedFlightAnchorMs = nowMs;
        } else if (!anyActiveFlight && cur.sourceMode === 'live' && drones.every((d) => !d.hasOdom)) {
          armedFlightAnchorMs = null;
        }

        const nextFlightSec =
          armedFlightAnchorMs !== null
            ? Math.floor((nowMs - armedFlightAnchorMs) * 0.001)
            : null;

        set({
          drones,
          kpis,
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
        if (cur.sourceMode !== 'live') return;
        try {
          const [healthRes, topicsRes] = await Promise.all([
            fetch(buildVideoHealthUrl(cur.topicConfig.videoUrl)),
            fetch(buildVideoTopicsUrl(cur.topicConfig.videoUrl)),
          ]);
          if (healthRes.ok) {
            const health = (await healthRes.json()) as VideoHealthSnapshot;
            const vTopics = topicsRes.ok
              ? ((await topicsRes.json()) as VideoTopicEntry[])
              : [];
            set({ videoHealth: health, videoTopics: vTopics });
          } else {
            set({ videoHealth: null });
          }
        } catch {
          set({ videoHealth: null });
        }
      }, 2500);

      return () => {
        window.clearInterval(uiTimer);
        window.clearInterval(videoPollTimer);
        runtimeMockSim?.stop();
        runtimeWsClient?.stop();
      };
    },

    setSourceMode: (mode) => {
      const cur = get();
      if (cur.sourceMode === mode) return;

      // HARD ISOLATION: Stop both engines first and completely wipe telemetryBuffer & topic lists
      runtimeMockSim?.stop();
      runtimeWsClient?.stop();
      clearAlertLatches();
      armedFlightAnchorMs = null;
      telemetryBuffer.resetAllForCleanSession(cur.topicConfig.drones);

      const cleanEval = evaluateSwarmTelemetry(
        telemetryBuffer.orderedIds,
        telemetryBuffer.drones,
        null,
        cur.activeMode,
        cur.formationParams,
        performance.now()
      );

      if (mode === 'mock') {
        telemetryBuffer.originTagLocked = true;
        set({
          sourceMode: 'mock',
          wsConnected: false,
          wsReconnecting: false,
          wsHz: 0,
          discoveredTopics: [],
          discoveredServices: [],
          videoHealth: null,
          videoTopics: [],
          fsmStage: 'WAVE',
          cycleCurrent: 1,
          hoverFrozen: false,
          flightElapsedSec: 0,
          drones: cleanEval.drones,
          kpis: cleanEval.kpis,
          topicStats: [],
        });
        runtimeMockSim?.start();
        telemetryBuffer.setAllArmed(true, performance.now());
        pushLog(
          'FSM',
          'info',
          'Switched to MOCK SIM Mode',
          'Isolated offline 30 Hz swarm simulator enabled.'
        );
      } else {
        set({
          sourceMode: 'live',
          wsConnected: false,
          wsReconnecting: false,
          wsHz: 0,
          discoveredTopics: [],
          discoveredServices: [],
          videoHealth: null,
          videoTopics: [],
          fsmStage: null,
          cycleCurrent: null,
          hoverFrozen: false,
          flightElapsedSec: null,
          drones: cleanEval.drones,
          kpis: cleanEval.kpis,
          topicStats: [],
        });
        runtimeWsClient?.start(cur.topicConfig.wsUrl);
        pushLog(
          'FSM',
          'info',
          'Switched to LIVE ROS WS Mode (Buffer Purged)',
          `All mock values cleared to N/A. Connecting to ${cur.topicConfig.wsUrl}...`
        );
      }
    },

    setActiveMode: (mode) => {
      const cur = get();
      if (cur.activeMode === mode) return;
      telemetryBuffer.clearTrailsAndHistory();
      runtimeMockSim?.setMode(mode);
      set({
        activeMode: mode,
        cycleCurrent: cur.sourceMode === 'mock' ? 1 : null,
      });
      pushLog(
        'FSM',
        'info',
        `Selected ${mode === 'line_wave' ? 'Task 1: Line Wave' : 'Task 2: Circular Wave'}`,
        'Updated active mode projection, accuracy strip, and pre-flight parameters.'
      );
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
        return { formationParams: next };
      }),

    applyParamsToMockSim: () => {
      const cur = get();
      const scaledCfg = scaleDroneSlotsInConfig(
        cur.topicConfig,
        cur.formationParams.numDrones
      );
      savePersistedTopicConfig(scaledCfg);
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
      const nextFrozen = action === 'hover_freeze' ? !cur.hoverFrozen : cur.hoverFrozen;
      const effectiveBinding =
        action === 'hover_freeze'
          ? { ...binding, payload: { data: nextFrozen } }
          : binding;
      const result = await runtimeWsClient.dispatchCommand(effectiveBinding, target);
      if (result.ok) {
        if (action === 'hover_freeze') {
          set({ hoverFrozen: nextFrozen });
        } else if (
          action === 'estop' ||
          action === 'disarm' ||
          action === 'land' ||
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
      pushLog('COMMANDS', 'warn', 'Fault Injector: Localization Loss', msg);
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
