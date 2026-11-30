import type { ProfileId } from '../types/swarm';
import type {
  MockValidatorScenario,
  MotorLayoutItem,
} from '../types/validator';

export const VALIDATOR_TOPICS = {
  preflightStatus: '/swarm/preflight_status',
  preflightAck: '/swarm/preflight_ack',
  preflightDryrun: '/swarm/preflight_dryrun',
  motorTest: '/swarm/motor_test',
  arucoDiagnostics: '/aruco/diagnostics',
  arucoOriginLocked: '/aruco/origin_locked',
} as const;

export const PRIMUS_V5_MOTOR_LAYOUT: readonly MotorLayoutItem[] = [
  {
    id: 'M5',
    position: 'Front-Left',
    quadrant: 'FL',
    direction: 'CW',
    propType: 'Prop A',
    mspSlotIndex: 4,
  },
  {
    id: 'M6',
    position: 'Rear-Left',
    quadrant: 'RL',
    direction: 'CCW',
    propType: 'Prop B',
    mspSlotIndex: 5,
  },
  {
    id: 'M7',
    position: 'Rear-Right',
    quadrant: 'RR',
    direction: 'CW',
    propType: 'Prop A',
    mspSlotIndex: 6,
  },
  {
    id: 'M8',
    position: 'Front-Right',
    quadrant: 'FR',
    direction: 'CCW',
    propType: 'Prop B',
    mspSlotIndex: 7,
  },
] as const;

export const MOTOR_TEST_LIMITS = {
  idlePwm: 1000,
  minSpinPwm: 1080,
  defaultPwm: 1150,
  maxSafeUiPwm: 1250,
  hardBackendCeilingPwm: 1300,
  defaultDurationMs: 1400,
  minDurationMs: 300,
  maxDurationMs: 2000,
  invalidateTiltDeg: 25.0,
} as const;

export const VALIDATOR_THRESHOLDS = {
  liveStatusFreshMs: 2000,
  imuTiltNominalDeg: 3.0,
  imuTiltAdvisoryDeg: 7.0,
  accelNormTolNominalMps2: 0.30,
  accelNormTolAdvisoryMps2: 0.60,
  gyroBiasNominalDps: 1.5,
  gyroBiasAdvisoryDps: 5.0,
  camImuSkewNominalDeg: 10.0,
  camImuSkewAdvisoryDeg: 20.0,
  yawSigmaNominalDeg: 2.0,
  yawSigmaAdvisoryDeg: 5.0,
  batteryNominalV: 3.90,
  batteryAdvisoryV: 3.75,
  floorSpacingNominalM: 0.50,
  floorSpacingAdvisoryM: 0.40,
  fovMarginM: 0.10,
  dualCamMinDrones: 5,
  dualCamHalfOffsetM: 0.30,
  ceilingMarginM: 0.50,
  minFloorZM: 0.35,
  bankAdvisoryDeg: 12.0,
  bankCriticalDeg: 18.0,
  defaultDroneTagSizeM: 0.070,
  defaultOriginTagSizeM: 0.100,
} as const;

export const PROFILE_CAMERA_DEFAULTS: Record<
  ProfileId,
  { hfovDeg: number; aspectRatio: number; tagSizeM: number; batteryRequired: boolean }
> = {
  sim_circular_x3: {
    hfovDeg: 80,
    aspectRatio: 4 / 3,
    tagSizeM: 0.095319,
    batteryRequired: false,
  },
  hardware_pluto: {
    hfovDeg: 80,
    aspectRatio: 16 / 9,
    tagSizeM: 0.070,
    batteryRequired: true,
  },
  sim_aruco_line: {
    hfovDeg: 80,
    aspectRatio: 4 / 3,
    tagSizeM: 0.070,
    batteryRequired: false,
  },
  custom: {
    hfovDeg: 80,
    aspectRatio: 16 / 9,
    tagSizeM: 0.070,
    batteryRequired: false,
  },
};

export const MOCK_SCENARIO_OPTIONS: readonly {
  id: MockValidatorScenario;
  label: string;
  description: string;
}[] = [
  {
    id: 'all_pass',
    label: '1. All Nominal (FLIGHT_READY)',
    description: 'Flat floor, 4.08V cells, >=0.65m spacing, 2D FOV OK, physical & motor checks verified',
  },
  {
    id: 'imu_tilt',
    label: '2. Uneven Floor Tilt (>7 deg)',
    description: 'Drone 2 pitched/rolled 9.8 deg on landing pad -> CRITICAL surface fault',
  },
  {
    id: 'low_battery',
    label: '3. Low 1S LiPo Cell (<3.75 V)',
    description: 'Drone 3 resting voltage 3.64 V -> CRITICAL load-sag brownout risk',
  },
  {
    id: 'too_close',
    label: '4. Floor Spacing Breach (<0.40 m)',
    description: 'Drone 1 <-> Drone 2 placed 0.28 m apart on floor -> CRITICAL prop-wash risk',
  },
  {
    id: 'algo_fov_breach',
    label: '5. 16:9 VFOV Crest Frustum Clip',
    description: 'Orbit radius R=1.15 m under 16:9 camera clips vertical VFOV at wave crest',
  },
  {
    id: 'pipeline_broken',
    label: '6. Broken ROS 2 Pipeline Hop',
    description: 'Vision -> Traj publisher down (0 Hz / stale > 250 ms) -> CRITICAL hop fault',
  },
  {
    id: 'warmup',
    label: '7. Buffer Warmup (INITIALIZING)',
    description: '2.5 s rolling sensor buffer fill progress bar before locking ground verdicts',
  },
] as const;
