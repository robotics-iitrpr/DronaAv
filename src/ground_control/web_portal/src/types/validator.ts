import type { ProfileId, SwarmTaskMode } from './swarm';

export type SwarmVerdict =
  | 'INITIALIZING'
  | 'FLIGHT_READY'
  | 'CAUTION'
  | 'NO_GO'
  | 'OFFLINE';

export type CheckStatus =
  | 'NOMINAL'
  | 'ADVISORY'
  | 'CRITICAL'
  | 'PENDING'
  | 'N/A';

export type CheckImportance = 'REQUIRED' | 'OPTIONAL';

export type ValidatorWorkspaceTab = 'sensors' | 'motors' | 'algo';

export type MotorClearanceStatus = 'PASS' | 'FAIL' | 'PENDING' | 'N/A';

export type MockValidatorScenario =
  | 'all_pass'
  | 'imu_tilt'
  | 'low_battery'
  | 'too_close'
  | 'algo_fov_breach'
  | 'pipeline_broken'
  | 'warmup';

/** Uniform 7-key check contract matching preflight_validator_core.py (with client diagnostic enrichments) */
export interface ValidatorCheckItem {
  status: CheckStatus;
  value: string | number | boolean | null;
  unit: string;
  limit: string;
  source: string;
  reason: string;
  action: string;
  importance?: CheckImportance;
  possible_cause?: string;
}

export interface ValidatorWarningEntry {
  scope: string;
  check_id: string;
  status: CheckStatus;
  value: string | number | boolean | null;
  unit: string;
  limit: string;
  reason: string;
  action: string;
  importance?: CheckImportance;
  possible_cause?: string;
}

export interface PipelineHopReport {
  label: string;
  edge_type: 'continuous' | 'command' | 'dormant' | 'gcs';
  status: CheckStatus;
  topic: string;
  publisher_nodes: string[];
  subscriber_nodes: string[];
  pub_count: number;
  sub_count: number;
  qos_match: boolean;
  qos_summary: string;
  publishable: boolean;
  hz: number;
  age_ms: number | null;
  failure_code: string;
  check: ValidatorCheckItem;
}

export interface PipelineHealthSnapshot {
  overall_status: CheckStatus;
  hops: Record<string, PipelineHopReport>;
}

export interface DegradedFormationMetric {
  n_active: number;
  span_or_radius_m: number;
  min_sep_m: number | null;
  safe: boolean;
}

export interface AlgoValidationMetrics {
  num_drones: number;
  min_separation_m: number | null;
  offending_pair: string;
  recommended_min_radius_m: number;
  recommended_min_spacing_m: number;
  recommended_max_amplitude_m: number;
  z_min_m: number;
  z_max_m: number;
  fov_half_x_m: number;
  fov_half_y_m: number;
  fov_margin_x_m: number;
  fov_margin_y_m: number;
  hfov_deg: number;
  vfov_deg: number;
  aspect_ratio: number;
  geofence_margin_m: number;
  peak_v_horiz_mps: number;
  peak_v_vert_mps: number;
  peak_accel_mps2: number;
  bank_angle_deg: number;
  degraded_formations: DegradedFormationMetric[];
}

export interface AlgoValidationSnapshot {
  overall_status: CheckStatus;
  task_mode: SwarmTaskMode;
  metrics: AlgoValidationMetrics;
  checks: {
    separation: ValidatorCheckItem;
    vertical_envelope: ValidatorCheckItem;
    camera_frustum: ValidatorCheckItem;
    arena_geofence: ValidatorCheckItem;
    kinematics_bank: ValidatorCheckItem;
    slot_alignment: ValidatorCheckItem;
  };
}

export interface DroneValidationSnapshot {
  drone_id: string;
  evicted: boolean;
  armed: boolean;
  verdict: SwarmVerdict;
  yaw_offset_deg: number | null;
  motor_clearance: MotorClearanceStatus;
  checks: {
    comms_heartbeat: ValidatorCheckItem;
    imu_level: ValidatorCheckItem;
    imu_gravity_gyro: ValidatorCheckItem;
    cam_imu_skew: ValidatorCheckItem;
    yaw_stability: ValidatorCheckItem;
    battery_1s: ValidatorCheckItem;
    floor_fov_margin: ValidatorCheckItem;
    rc_neutral: ValidatorCheckItem;
    fc_modes?: ValidatorCheckItem;
    i2c_bus?: ValidatorCheckItem;
    fc_sensors_loop?: ValidatorCheckItem;
    bms_health?: ValidatorCheckItem;
    motors_idle?: ValidatorCheckItem;
    rc_loopback?: ValidatorCheckItem;
    floor_z_zero?: ValidatorCheckItem;
  };
}

export interface PhysicalChecklistState {
  tags_mounted: boolean;
  tag_size_verified: boolean;
  tag_nose_orientation: boolean;
  arena_clear: boolean;
}

export interface MotorPulseState {
  active: boolean;
  scope: 'motor' | 'drone' | 'swarm';
  mode: 'sequential' | 'simultaneous';
  drones: string[];
  motors: string[];
  pwm: number;
  duration_ms: number;
  remaining_ms: number;
}

export interface PreFlightStatusSnapshot {
  schema_version: '2.0';
  timestamp: number;
  profile_id: ProfileId;
  task_mode: SwarmTaskMode;
  swarm_verdict: SwarmVerdict;
  recommended_go: boolean;
  latched: boolean;
  bypass_localization?: boolean;
  warmup_pct: number;
  active_drone_ids: string[];
  evicted_drone_ids: string[];
  configured_tag_size_m: number;
  origin_tag_size_m: number;
  reported_tag_size_m: number | null;
  warnings: ValidatorWarningEntry[];
  pipeline_health: PipelineHealthSnapshot;
  algo_validation: AlgoValidationSnapshot;
  camera_checks: {
    stream_fps_age: ValidatorCheckItem;
    optics_exposure_sharpness: ValidatorCheckItem;
    origin_lock: ValidatorCheckItem;
    tag_size_sync: ValidatorCheckItem;
    frozen_frame: ValidatorCheckItem;
  };
  swarm_checks: {
    floor_spacing: ValidatorCheckItem;
    battery_spread: ValidatorCheckItem;
    fleet_readiness: ValidatorCheckItem;
    board_uid_parity?: ValidatorCheckItem;
  };
  operator_checks: {
    tags_mounted: ValidatorCheckItem;
    tag_size_verified: ValidatorCheckItem;
    tag_nose_orientation: ValidatorCheckItem;
    arena_clear: ValidatorCheckItem;
    motors_verified: ValidatorCheckItem;
  };
  operator_state: {
    physical_checks: PhysicalChecklistState;
    motor_clearances: Record<string, MotorClearanceStatus>;
    motor_active_pulse: MotorPulseState | null;
    override_count: number;
    pulsed_motors?: Record<string, string[]>;
    bypass_localization?: boolean;
  };
  motor_layout?: MotorLayoutItem[];
  drones: Record<string, DroneValidationSnapshot>;
  source?: 'live_ros' | 'client_fallback' | 'mock_sim';
  validator_node_online?: boolean;
  mock_mode?: boolean;
  mock_scenario?: MockValidatorScenario | null;
}

export interface TopBarGateSummary {
  tone: 'GREEN' | 'YELLOW' | 'RED';
  requiredIssues: number;
  optionalIssues: number;
  requiredPassed: number;
  requiredTotal: number;
  motorsVerified: number;
  motorsTotal: number;
  physicalVerified: number;
  physicalTotal: number;
  firstFailingTab: ValidatorWorkspaceTab;
}

export interface MotorLayoutItem {
  id: 'M5' | 'M6' | 'M7' | 'M8';
  position: string;
  quadrant: 'FL' | 'RL' | 'RR' | 'FR';
  direction: 'CW' | 'CCW';
  propType: 'Prop A' | 'Prop B';
  mspSlotIndex: number;
}

export interface MotorTestCommandPayload {
  scope: 'motor' | 'drone' | 'swarm' | 'stop_all';
  action?: 'SPIN' | 'STOP' | 'STOP_ALL';
  mode?: 'sequential' | 'simultaneous';
  drone_id?: string;
  motor_id?: string;
  motors?: string[];
  pwm?: number;
  duration_ms?: number;
  stop?: boolean;
}

export interface PreFlightAckPayload {
  action:
    | 'SET_MOTOR_CLEARANCE'
    | 'SET_PHYSICAL_CHECKS'
    | 'RESET_FLIGHT'
    | 'SET_TAG_SIZE'
    | 'UPDATE_ALGO_PARAMS'
    | 'RECORD_OVERRIDE'
    | 'SET_PROFILE'
    | 'SET_MOCK_SCENARIO'
    | 'SET_BYPASS_LOCALIZATION';
  enabled?: boolean;
  drone_id?: string;
  all_drones?: boolean;
  status?: 'PASS' | 'FAIL' | 'PENDING';
  checks?: Partial<PhysicalChecklistState>;
  confirm_all?: boolean;
  drone_tag_size_m?: number;
  origin_tag_size_m?: number;
  preserve_physical?: boolean;
  command?: 'arm' | 'takeoff';
  warnings?: ValidatorWarningEntry[];
  acknowledged?: boolean;
  profile_id?: string;
  num_drones?: number;
  scenario?: MockValidatorScenario;
  task_mode?: SwarmTaskMode;
  params?: Record<string, unknown>;
}

export interface OverrideRecord {
  id: string;
  timestampIso: string;
  command: 'arm' | 'takeoff';
  verdictAtOverride: SwarmVerdict;
  warningCount: number;
  warnings: ValidatorWarningEntry[];
}

export interface PreFlightOverrideModalState {
  open: boolean;
  pendingCommand: 'arm' | 'takeoff' | null;
}
