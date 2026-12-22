export type DataSourceMode = 'mock' | 'live';

export type SwarmTaskMode = 'hover' | 'move_x' | 'line_wave' | 'circle_wave';

export type VizTabMode = '3d' | '2d';

export type LineProjectionPlane = 'XZ' | 'YZ';

export type FsmStage = 'WAITING_ODOM' | 'TAKEOFF' | 'ALIGN' | 'WAVE' | 'LAND';

export type SelfHealingFsmState =
  | 'WAITING_ODOM'
  | 'TAKEOFF'
  | 'HOVER'
  | 'MOVE_X'
  | 'ALIGN_CIRCLE'
  | 'CIRCULAR_WAVE'
  | 'FAULT_FLY_GRACE'
  | 'FAULT_HOVER_WAIT'
  | 'KILL_AND_CLEAR'
  | 'LEVEL_Z'
  | 'RECONFIG_XY'
  | 'DEGRADED_HOVER'
  | 'GLOBAL_FAILSAFE'
  | 'ALIGN_LINE'
  | 'LINE_WAVE'
  | 'LAND'
  | 'COMPLETED';

export type DroneSelfHealingStatus = 'ACTIVE' | 'SUSPECT' | 'EVICTED';

export interface EvictedDroneRecord {
  drone_id: string;
  reason: string;
  evicted_at: number;
}

export interface SwarmFormationSnapshot {
  formation_type?: 'HOVER' | 'MOVE_X' | 'LINE_WAVE' | 'CIRCULAR_WAVE';
  center_xy: [number, number];
  z_base: number;
  amplitude: number;
  delta_x?: number;
  delta_y?: number;
  move_duration?: number;
  current_radius: number;
  target_radius: number;
  line_spacing_m?: number;
  current_line_length_m?: number;
  target_line_length_m?: number;
  line_axis_deg?: number;
  line_in_place?: boolean;
  angular_spacing_deg: number;
  wave_envelope: number;
  orbit_envelope: number;
  reconfig_progress: number;
}

export interface SwarmFaultSnapshot {
  suspect_drone: string | null;
  stage: string;
  reason: string | null;
  elapsed_sec: number;
  remaining_to_hover_sec: number;
  remaining_to_kill_sec: number;
  early_proximity_triggered: boolean;
}

export interface SwarmDroneReportItem {
  status: DroneSelfHealingStatus;
  slot_angle_deg: number | null;
  slot_line_offset_m?: number | null;
  wave_phase_deg: number | null;
  tracking_error_m: number | null;
  odom_age_ms: number | null;
}

export interface SwarmCommandAck {
  cmd_id: string;
  action: string;
  ok: boolean;
  message: string;
}

export interface SwarmRecentEvent {
  ts: number;
  type: string;
  drone_id: string | null;
  detail: string;
}

export interface SwarmSelfHealingSnapshot {
  timestamp: number;
  fsm_state: string;
  estop_active?: boolean;
  task_mode?: SwarmTaskMode;
  hover_frozen?: boolean;
  enable_self_healing: boolean;
  active_drones: string[];
  evicted_drones: EvictedDroneRecord[];
  formation: SwarmFormationSnapshot;
  fault: SwarmFaultSnapshot;
  drones: Record<string, SwarmDroneReportItem>;
  last_cmd_ack: SwarmCommandAck | null;
  recent_events: SwarmRecentEvent[];
}

export type ProfileId =
  | 'sim_circular_x3'
  | 'sim_aruco_line'
  | 'hardware_pluto'
  | 'custom';

export type CommandActionKey =
  | 'arm'
  | 'disarm'
  | 'takeoff'
  | 'align'
  | 'start_wave'
  | 'hover_freeze'
  | 'land'
  | 'per_drone_arm'
  | 'per_drone_land'
  | 'per_drone_disarm'
  | 'estop';

export type CommandTransport = 'topic' | 'service';

export interface CommandBinding {
  label: string;
  transport: CommandTransport;
  targetTemplate: string;
  interfaceType: string;
  payload: Record<string, unknown>;
}

export interface DroneSlotConfig {
  id: string;
  namespace: string;
  arucoId: number;
  label: string;
  color: string;
}

export interface TelemetryTopicTemplates {
  odometry: string;
  targetPose: string;
  plannedPath?: string;
  cmdVel: string;
  rcCommand: string;
  battery: string;
  armed: string;
  fsmState: string;
  originLocked: string;
}

export interface FieldPathMapping {
  posX: string;
  posY: string;
  posZ: string;
  velX: string;
  velY: string;
  velZ: string;
  quatX: string;
  quatY: string;
  quatZ: string;
  quatW: string;
  targetX: string;
  targetY: string;
  targetZ: string;
  targetQuatX: string;
  targetQuatY: string;
  targetQuatZ: string;
  targetQuatW: string;
  cmdLinearX: string;
  cmdLinearY: string;
  cmdLinearZ: string;
  cmdAngularZ: string;
  rcArrayPath: string;
  rcRoll: string;
  rcPitch: string;
  rcThrottle: string;
  rcYaw: string;
  batteryVoltage: string;
  sensorYawDeg: string;
  armedBool: string;
  fsmStateText: string;
}

export interface ValidatorTopicConfig {
  preflightStatus: string;
  preflightAck: string;
  preflightDryrun: string;
  motorTest: string;
  arucoDiagnostics: string;
  fcStatusTemplate: string;
}

export interface TopicConfig {
  profileId: ProfileId;
  wsUrl: string;
  videoUrl: string;
  defaultCameraTopic: string;
  swarmCommandTopic: string;
  mockFaultTopic: string;
  drones: DroneSlotConfig[];
  telemetryTemplates: TelemetryTopicTemplates;
  validatorTopics: ValidatorTopicConfig;
  fieldPaths: FieldPathMapping;
  commands: Record<CommandActionKey, CommandBinding>;
}

export interface WsTopicEntry {
  name: string;
  type: string;
  publishable: boolean;
  is_image?: boolean;
}

export interface WsServiceEntry {
  name: string;
  type: string;
  callable: boolean;
}

export interface WsTopicsEnvelope {
  op: 'topics';
  topics: WsTopicEntry[];
  services?: WsServiceEntry[];
}

export interface WsMessageEnvelope {
  op: 'message';
  topic: string;
  type: string;
  msg: Record<string, unknown>;
}

export interface WsPublishResultEnvelope {
  op: 'publish_result';
  ok: boolean;
  topic: string;
  id?: string;
}

export interface WsServiceResultEnvelope {
  op: 'service_result';
  ok: boolean;
  service: string;
  result: Record<string, unknown>;
  id?: string;
}

export interface WsErrorEnvelope {
  op: 'error';
  error: string;
  topic?: string;
  service?: string;
  id?: string;
}

export interface WsPidResultEnvelope {
  op: 'pid_result';
  ok: boolean;
  action: 'get' | 'set';
  gains?: PidGainsMap;
  defaults?: PidGainsMap;
  config_path?: string;
  controllers?: string[];
  applied_controllers?: string[];
  saved?: boolean;
  message?: string;
  error?: string;
  id?: string;
}

export type WsIncomingEnvelope =
  | WsTopicsEnvelope
  | WsMessageEnvelope
  | WsPublishResultEnvelope
  | WsServiceResultEnvelope
  | WsPidResultEnvelope
  | WsErrorEnvelope;

export interface VideoTopicEntry {
  name: string;
  type: string;
}

export interface VideoHealthSnapshot {
  ok: boolean;
  status: string;
  host: string;
  port: number;
  active_topic: string | null;
  active_topics: string[];
  measured_fps: number;
  active_clients: number;
  discovered_topic_count: number;
}

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface RcPwmReadout {
  roll: number;
  pitch: number;
  throttle: number;
  yaw: number;
  aux4?: number;
}

export interface DroneFcDiagnostics {
  ipAddress: string | null;
  uid: string | null;
  variant: string | null;
  buildDate: string | null;
  cycleTimeUs: number | null;
  i2cErrors: number | null;
  trimRoll: number | null;
  trimPitch: number | null;
  socPct: number | null;
  currentMa: number | null;
  mahDrawn: number | null;
  mahRemaining: number | null;
  batteryWarning: number | null;
  activeModes: string[];
  motorsPwm: number[];
}

export interface DroneLiveSnapshot {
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
  position: Vec3 | null;
  velocity: Vec3 | null;
  rollDeg?: number | null;
  pitchDeg?: number | null;
  yawDeg: number | null;
  gyroDps?: Vec3 | null;
  accNormMps2?: number | null;
  fcDiag?: DroneFcDiagnostics | null;
  targetPosition: Vec3 | null;
  targetYawDeg: number | null;
  driftDelta: Vec3 | null;
  drift3dM: number | null;
  cmdVel: Vec3 | null;
  cmdYawRate: number | null;
  rcPwm: RcPwmReadout | null;
  hasCmdFeedback: boolean;
  batteryV: number | null;
  batteryPct: number | null;
  batteryState: 0 | 1 | 2 | null;
  mahConsumedSinceArm: number | null;
  mahDrawnTotal: number | null;
  currentMa: number | null;
  flightRemainingSec: number | null;
  locHz: number | null;
  lastOdomMs: number;
  locLost: boolean;
  selfHealingStatus: DroneSelfHealingStatus;
  evictedReason: string | null;
  slotAngleDeg: number | null;
  slotLineOffsetM: number | null;
  wavePhaseDeg: number | null;
}

export interface ProximityPairAlert {
  droneA: string;
  droneB: string;
  labelA: string;
  labelB: string;
  posA: Vec3;
  posB: Vec3;
  distanceM: number;
  breached: boolean;
}

export interface LineAccuracyMetrics {
  collinearityErrorM: number | null;
  spacingErrorM: number | null;
  targetSpacingM: number;
  currentLineLengthM: number | null;
  targetLineLengthM: number | null;
  perDroneDeltaZ: {
    droneId: string;
    label: string;
    color: string;
    dzM: number | null;
  }[];
}

export interface CircleAccuracyMetrics {
  meanRadialErrorM: number | null;
  maxRadialErrorM: number | null;
  angularSpacingErrorDeg: number | null;
  phaseSyncPct: number | null;
}

export interface SwarmKpiSummary {
  rmsDriftCm: number | null;
  peakDriftCm: number | null;
  minSeparationM: number | null;
  closestPairLabel: string;
  hasBoundaryData: boolean;
  geofenceBreached: boolean;
  fovBreached: boolean;
  breachReason: string | null;
  trackedCount: number;
  receivedAnyOdomCount: number;
  totalDrones: number;
  activeDroneCount: number;
  evictedCount: number;
  originTagLocked: boolean | null;
  localizationUptimePct: number | null;
  proximityPairs: ProximityPairAlert[];
  lineMetrics: LineAccuracyMetrics;
  circleMetrics: CircleAccuracyMetrics;
  modeAvailable: boolean;
  modeUnavailableTitle: string | null;
  modeUnavailableDetail: string | null;
  meanFormationZ: number | null;
}

export interface FormationParams {
  numDrones: number;
  zBase: number;
  amplitude: number;
  tWave: number;
  dSafe: number;
  ceilingHeight: number;
  cameraHfovDeg: number;
  cameraAspectRatio?: number;
  geofenceHalfX: number;
  geofenceHalfY: number;
  geofenceMaxZ: number;
  minFloorZ: number;
  totalCycles: number;
  lineSpacing: number;
  lineAxis: 'Y' | 'X';
  lineInPlace?: boolean;
  circleRadius: number;
  tRot: number;
  deltaX?: number;
  deltaY?: number;
  moveDurationSec?: number;
}

export type ValidationSeverity = 'PASS' | 'WARN' | 'FAIL';

export interface ValidationAssertion {
  key: string;
  title: string;
  status: ValidationSeverity;
  measuredValue: string;
  limitText: string;
  detail: string;
}

export interface PreFlightReport {
  overall: ValidationSeverity;
  assertions: ValidationAssertion[];
  recommendedMinRadiusM: number;
  crestVisibleWidthM: number;
}

export type EventCategory = 'ALERTS' | 'COMMANDS' | 'FSM';

export type EventSeverity = 'info' | 'success' | 'warn' | 'error';

export interface SystemEventLog {
  id: string;
  timestampMs: number;
  timeFormatted: string;
  category: EventCategory;
  severity: EventSeverity;
  title: string;
  detail: string;
}

export interface OverlayVisibility {
  expectedPath: boolean;
  actualTrails: boolean;
  driftTethers: boolean;
  cameraFovCone: boolean;
  geofenceBox: boolean;
}

export interface TopicRuntimeStats {
  name: string;
  type: string;
  publishable: boolean;
  isImage: boolean;
  hz: number;
  lastMessageMs: number;
  lastPayload: Record<string, unknown> | null;
}

export interface ContinuousDronePoint {
  droneId: string;
  namespace: string;
  color: string;
  active: boolean;
  x: number | null;
  y: number | null;
  z: number | null;
  tx?: number | null;
  ty?: number | null;
  tz: number | null;
  driftCm: number | null;
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
  gyroXDps?: number | null;
  gyroYDps?: number | null;
  gyroZDps?: number | null;
  gyroNormDps?: number | null;
  accNormMps2?: number | null;
  speedMps: number | null;
  batteryV: number | null;
  locHz: number | null;
  rcThrottle: number | null;
}

export interface ContinuousTelemetrySample {
  tSec: number;
  minSepM: number | null;
  rmsDriftCm: number | null;
  drones: ContinuousDronePoint[];
}

export interface FlightSampleRow {
  tSec: number;
  mode: SwarmTaskMode;
  fsmStage: string;
  fsmShState: string | null;
  droneId: string;
  droneStatus: DroneSelfHealingStatus;
  targetRadiusM: number | null;
  targetLineLengthM: number | null;
  slotAngleDeg: number | null;
  slotLineOffsetM: number | null;
  wavePhaseDeg: number | null;
  x: number | null;
  y: number | null;
  z: number | null;
  tx: number | null;
  ty: number | null;
  tz: number | null;
  dx: number | null;
  dy: number | null;
  dz: number | null;
  err3d: number | null;
  swarmRmsDriftCm: number | null;
  vx: number | null;
  vy: number | null;
  vz: number | null;
  speedMps: number | null;
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
  cmdVx: number | null;
  cmdVy: number | null;
  cmdVz: number | null;
  rcRoll: number | null;
  rcPitch: number | null;
  rcThrottle: number | null;
  rcYaw: number | null;
  rcAux4: number | null;
  batteryV: number | null;
  batteryPct: number | null;
  locHz: number | null;
  odomAgeMs: number | null;
  minSepM: number | null;
  locOk: number;
  preflightVerdict: string | null;
  preflightOverride?: number;
}

export interface PostFlightSummary {
  startedAtIso: string;
  endedAtIso: string;
  durationSec: number;
  sampleCount: number;
  droneCount: number;
  mode: SwarmTaskMode;
  rmsDriftCm: number | null;
  peakDriftCm: number | null;
  minSeparationM: number | null;
  localizationUptimePct: number | null;
  totalFaultAlerts: number;
}

export interface ArucoFloorStatus {
  hasDiagnostics: boolean;
  originLocked: boolean | null;
  floorPoints: number | null;
  floorRmsCm: number | null;
  floorSampling: boolean;
  floorSampleProgress: number;
  floorSampleTarget: number;
  circleCenterM: [number, number] | null;
  processFps: number | null;
  frameAgeMs: number | null;
}

export interface CommandBannerFeedback {
  id: string;
  isEStop: boolean;
  ok: boolean;
  title: string;
  detail: string;
  timestampMs: number;
}

export type TransitionPhase = 'idle' | 'stopping' | 'flushing' | 'restarting';

export interface TransitionState {
  active: boolean;
  phase: TransitionPhase;
  title: string;
  detail: string;
  progressPct: number;
  startedAtMs: number;
}

export type GuardedTransitionIntent =
  | { kind: 'switch_formation'; nextMode: SwarmTaskMode }
  | { kind: 'switch_source'; nextSource: DataSourceMode }
  | { kind: 'restart_session' };

export interface PidGainsMap {
  kp_pos: [number, number, number];
  ki_pos: [number, number, number];
  kp_vel: [number, number, number];
  ki_vel: [number, number, number];
  kd_vel: [number, number, number];
}

export interface ArmedSafetyGuardState {
  open: boolean;
  armedDroneLabels: string[];
  targetSummary: string;
  intent: GuardedTransitionIntent | null;
}
