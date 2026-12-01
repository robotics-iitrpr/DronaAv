import { SAFETY_THRESHOLDS } from './constants';
import type { ProfileId } from '../types/swarm';
import type {
  CheckImportance,
  CheckStatus,
  MockValidatorScenario,
  MotorLayoutItem,
  PreFlightStatusSnapshot,
  ValidatorCheckItem,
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
  warmupSec: 2.5,
  gravityMps2: 9.80665,
  commsNominalMs: 150,
  commsCriticalMs: 300,
  imuTiltNominalDeg: 3.0,
  imuTiltAdvisoryDeg: 7.0,
  accelNormTolNominalMps2: 0.30,
  accelNormTolAdvisoryMps2: 0.60,
  gyroBiasNominalDps: 1.5,
  gyroBiasAdvisoryDps: 5.0,
  gyroStdNominalDps: 2.0,
  gyroStdAdvisoryDps: 6.0,
  camImuSkewNominalDeg: 10.0,
  camImuSkewAdvisoryDeg: 20.0,
  yawSigmaNominalDeg: 2.0,
  yawSigmaAdvisoryDeg: 5.0,
  batteryNominalV: 3.90,
  batteryAdvisoryV: 3.75,
  batteryInFlightNominalV: 3.68,
  batteryInFlightCriticalV: 3.52,
  batterySpreadNominalV: 0.15,
  batterySpreadAdvisoryV: 0.25,
  floorSpacingNominalM: 0.50,
  floorSpacingAdvisoryM: 0.40,
  rcNeutralPwm: 1500,
  rcMinPwm: 1000,
  rcMaxPwm: 2000,
  rcNeutralTolNominal: 10,
  rcNeutralTolAdvisory: 25,
  rcIdleThrottleMax: 1050,
  cameraFpsNominal: 25.0,
  cameraFpsAdvisory: 15.0,
  cameraFrameAgeNominalMs: 100.0,
  cameraFrameAgeCriticalMs: 250.0,
  originLockNominalPct: 90.0,
  visionHzNominal: 20.0,
  visionHzAdvisory: 10.0,
  swarmStateHzNominal: 8.0,
  swarmStateHzAdvisory: 4.0,
  swarmStateAgeCriticalMs: 500.0,
  tagSizeMismatchTolM: 0.004,
  floorFovInnerRatio: 0.80,
  fovMarginM: 0.10,
  dualCamMinDrones: 5,
  dualCamHalfOffsetM: 0.30,
  ceilingMarginM: 0.50,
  minFloorZM: 0.35,
  algoMaxHorizVelMps: 1.50,
  algoMaxVertVelMps: 1.00,
  algoMaxAccelMps2: 2.00,
  bankAdvisoryDeg: 12.0,
  bankCriticalDeg: 18.0,
  defaultDroneTagSizeM: 0.070,
  defaultOriginTagSizeM: 0.100,
} as const;

export interface ProfileValidatorDefaults {
  hfovDeg: number;
  aspectRatio: number;
  tagSizeM: number;
  batteryRequired: boolean;
  rcNeutralRequired: boolean;
  frozenFrameCheckEnabled: boolean;
}

export const PROFILE_CAMERA_DEFAULTS: Record<
  ProfileId,
  ProfileValidatorDefaults
> = {
  sim_circular_x3: {
    hfovDeg: 80,
    aspectRatio: 4 / 3,
    tagSizeM: 0.095319,
    batteryRequired: false,
    rcNeutralRequired: false,
    frozenFrameCheckEnabled: false,
  },
  hardware_pluto: {
    hfovDeg: 80,
    aspectRatio: 16 / 9,
    tagSizeM: 0.070,
    batteryRequired: true,
    rcNeutralRequired: true,
    frozenFrameCheckEnabled: true,
  },
  sim_aruco_line: {
    hfovDeg: 80,
    aspectRatio: 4 / 3,
    tagSizeM: 0.070,
    batteryRequired: false,
    rcNeutralRequired: false,
    frozenFrameCheckEnabled: false,
  },
  custom: {
    hfovDeg: 80,
    aspectRatio: 16 / 9,
    tagSizeM: 0.070,
    batteryRequired: false,
    rcNeutralRequired: false,
    frozenFrameCheckEnabled: false,
  },
};

export const CHECK_IMPORTANCE_MAP: Record<string, CheckImportance> = {
  comms_heartbeat: 'REQUIRED',
  imu_level: 'REQUIRED',
  imu_gravity_gyro: 'REQUIRED',
  battery_1s: 'OPTIONAL',
  rc_neutral: 'OPTIONAL',
  cam_imu_skew: 'OPTIONAL',
  yaw_stability: 'OPTIONAL',
  floor_fov_margin: 'OPTIONAL',
  fc_modes: 'OPTIONAL',
  i2c_bus: 'OPTIONAL',
  fc_sensors_loop: 'OPTIONAL',
  bms_health: 'OPTIONAL',
  motors_idle: 'OPTIONAL',
  rc_loopback: 'OPTIONAL',
  floor_z_zero: 'OPTIONAL',
  motor_clearance: 'REQUIRED',
  floor_spacing: 'REQUIRED',
  battery_spread: 'OPTIONAL',
  fleet_readiness: 'OPTIONAL',
  board_uid_parity: 'OPTIONAL',
  stream_fps_age: 'REQUIRED',
  origin_lock: 'REQUIRED',
  frozen_frame: 'OPTIONAL',
  optics_exposure_sharpness: 'OPTIONAL',
  tag_size_sync: 'OPTIONAL',
  separation: 'REQUIRED',
  vertical_envelope: 'REQUIRED',
  camera_frustum: 'REQUIRED',
  arena_geofence: 'REQUIRED',
  kinematics_bank: 'OPTIONAL',
  slot_alignment: 'OPTIONAL',
  tags_mounted: 'REQUIRED',
  tag_size_verified: 'REQUIRED',
  tag_nose_orientation: 'REQUIRED',
  arena_clear: 'REQUIRED',
  motors_verified: 'REQUIRED',
};

export function getCheckImportance(
  checkKey: string,
  profileDefaults: ProfileValidatorDefaults,
  status?: CheckStatus,
  isPipelineHop = false
): CheckImportance {
  if (isPipelineHop) return 'REQUIRED';
  if (checkKey === 'battery_1s') {
    return profileDefaults.batteryRequired || status === 'CRITICAL'
      ? 'REQUIRED'
      : 'OPTIONAL';
  }
  if (checkKey === 'rc_neutral') {
    return profileDefaults.rcNeutralRequired || status === 'CRITICAL'
      ? 'REQUIRED'
      : 'OPTIONAL';
  }
  if (checkKey === 'frozen_frame') {
    return profileDefaults.frozenFrameCheckEnabled || status === 'CRITICAL'
      ? 'REQUIRED'
      : 'OPTIONAL';
  }
  return CHECK_IMPORTANCE_MAP[checkKey] ?? 'REQUIRED';
}

export const POSSIBLE_CAUSE_CATALOG: Record<string, string> = {
  imu_level: `Uneven floor/landing pad (> ${VALIDATOR_THRESHOLDS.imuTiltNominalDeg.toFixed(1)} deg), battery strap or prop guard propping an arm, or drifted accelerometer zero-offset.`,
  imu_gravity_gyro: `Drone bumped during ${VALIDATOR_THRESHOLDS.warmupSec} s warmup, frozen SPI/I2C IMU register bus, or unit normalization scale mismatch against ${VALIDATOR_THRESHOLDS.gravityMps2.toFixed(2)} m/s^2.`,
  cam_imu_skew: `Warped or peeling top ArUco plate relative to FC frame, or camera extrinsics tilt offset (> ${VALIDATOR_THRESHOLDS.camImuSkewNominalDeg.toFixed(0)} deg).`,
  yaw_stability: `Overhead glare causing ArUco corner jitter or floor vibration exceeding sigma <= ${VALIDATOR_THRESHOLDS.yawSigmaNominalDeg.toFixed(1)} deg.`,
  battery_1s: `Depleted 1S LiPo cell (< ${VALIDATOR_THRESHOLDS.batteryNominalV.toFixed(2)} V) or high internal-resistance sag risking takeoff brownout below ${VALIDATOR_THRESHOLDS.batteryAdvisoryV.toFixed(2)} V.`,
  floor_fov_margin: `Drone parked in outer ${Math.round((1 - VALIDATOR_THRESHOLDS.floorFovInnerRatio) * 100)}% lens periphery where radial distortion degrades solvePnP accuracy.`,
  rc_neutral: `Non-centered RPY sticks (outside ${VALIDATOR_THRESHOLDS.rcNeutralPwm} +/- ${VALIDATOR_THRESHOLDS.rcNeutralTolNominal} us) or non-idle throttle (> ${VALIDATOR_THRESHOLDS.rcIdleThrottleMax} us) latched from prior session.`,
  fc_modes: 'MagisV2 flight modes or AUX channels differ from controller_node expectations (ANGLE only; BARO/HEADFREE/MAG OFF via AUX1=2000, AUX2=1000, AUX3=1000). Advisory warning only.',
  i2c_bus: 'Primus V5 / Pluto 1.2 firmware frequently reports a high static baseline i2c_errors counter (~5000) while flying normally. Strictly advisory — never blocks arming unless IMU freezes.',
  fc_sensors_loop: 'Elevated FC loop cycle time (> 4500 us), missing sensor bit, or large EEPROM ACC trim offset (> +-80). Advisory warning only.',
  bms_health: 'MagisV2 BMS reported low SoC (< 25%), firmware battery warning flag, or elevated disarmed idle current draw (> 450 mA). Advisory warning only.',
  motors_idle: 'One or more MSP_MOTOR slots reported > 1050 us while disarmed (active bench motor pulse or residual RC arm state). Advisory warning only.',
  rc_loopback: 'Flight controller MSP_RC readback differs from outbound /dN_drone_command by > 35 us (Rx_ESP not enabled or competing MSP sender). Advisory warning only.',
  floor_z_zero: 'Disarmed drone altitude z deviates > 12 cm from 0 m floor plane (uncalibrated floor plane or marker_size_cm mismatch). Advisory warning only.',
  board_uid_parity: 'Duplicate STM32 board UID across configured drone IPs or mismatched MagisV2 firmware PID hash between swarm members. Advisory warning only.',
  comms_heartbeat: `Wi-Fi telemetry drop (> ${SAFETY_THRESHOLDS.locStaleTimeoutMs} ms), stopped drone node, or mismatched namespace template in Config Mapper.`,
  floor_spacing: `Two drones placed inside minimum takeoff prop-wash safety buffer (< ${VALIDATOR_THRESHOLDS.floorSpacingNominalM.toFixed(2)} m nominal / < ${VALIDATOR_THRESHOLDS.floorSpacingAdvisoryM.toFixed(2)} m critical) on launch grid.`,
  battery_spread: `Uneven 1S cell voltages across the fleet (> ${VALIDATOR_THRESHOLDS.batterySpreadNominalV.toFixed(2)} V spread), causing asymmetric climb authority.`,
  fleet_readiness: 'One or more active drones have pending, advisory, or critical pre-flight checks.',
  origin_lock: `Floor Origin ArUco tag ID ${SAFETY_THRESHOLDS.originArucoTagId} occluded by teammate/cable, outside camera frame, or washed out by glare.`,
  stream_fps_age: `Overhead camera unplugged, video_server / ArUco node stopped, or USB bandwidth drop below ${VALIDATOR_THRESHOLDS.cameraFpsNominal.toFixed(0)} FPS.`,
  optics_exposure_sharpness: 'Overhead arena lights reflecting off glossy ArUco tag, lens out of focus, or clipped camera exposure.',
  tag_size_sync: `Printed physical tag edge width differs from configured marker_size_m by > ${(VALIDATOR_THRESHOLDS.tagSizeMismatchTolM * 1000).toFixed(0)} mm, biasing solvePnP altitude Z.`,
  frozen_frame: 'Overhead USB camera driver is returning bit-identical frozen frames.',
  separation: 'Orbit radius R or line spacing d violates d_safe at nominal N or on degraded self-healing rings (N -> N-1 -> 2).',
  vertical_envelope: `Wave [z_base - A, z_base + A] encroaches on ground-effect floor (${VALIDATOR_THRESHOLDS.minFloorZM.toFixed(2)} m) or ceiling clearance (${VALIDATOR_THRESHOLDS.ceilingMarginM.toFixed(2)} m margin).`,
  camera_frustum: 'Outer drones clip horizontal HFOV or narrow vertical VFOV at peak wave crest (z_base + A).',
  arena_geofence: 'Formation footprint exceeds configured arena geofence bounds.',
  kinematics_bank: `Aggressive orbital speed causes steep centripetal banking (> ${VALIDATOR_THRESHOLDS.bankAdvisoryDeg.toFixed(0)} deg), tilting top ArUco markers away from overhead lens.`,
  slot_alignment: 'Floor parking arrangement risks crossing paths during initial ALIGN transition.',
  tags_mounted: 'Operator physical confirmation of ArUco tag mounting has not been checked yet.',
  tag_size_verified: 'Operator physical confirmation of printed tag edge width has not been checked yet.',
  tag_nose_orientation: 'Operator confirmation that tag top stripe faces drone NOSE (+X) is pending.',
  arena_clear: `Operator confirmation that Origin ID ${SAFETY_THRESHOLDS.originArucoTagId} is flat, props are tight, and arena is clear is pending.`,
  motors_verified: `Not all active drones have completed M5-M8 spin verification (<= ${MOTOR_TEST_LIMITS.maxSafeUiPwm} us safe bench range) or PASS sign-off.`,
  pipeline_hop: 'Upstream ROS 2 node not launched, namespace mismatch, duplicate publisher conflict, or DDS QoS incompatibility (RELIABLE vs BEST_EFFORT).',
};

export function resolvePossibleCause(
  checkKey: string,
  status: CheckStatus,
  isPipelineHop = false
): string | undefined {
  if (status === 'NOMINAL' || status === 'N/A') return undefined;
  if (isPipelineHop || checkKey.startsWith('pipeline:') || checkKey in {
    vision_to_traj: true,
    traj_to_ctrl: true,
    ctrl_to_fc: true,
    gcs_and_safety: true,
  }) {
    return POSSIBLE_CAUSE_CATALOG.pipeline_hop;
  }
  return (
    POSSIBLE_CAUSE_CATALOG[checkKey] ??
    'Check live ROS 2 node state, hardware connection, and active profile thresholds.'
  );
}

export function enrichCheckItem(
  checkKey: string,
  item: ValidatorCheckItem,
  profileDefaults: ProfileValidatorDefaults,
  isPipelineHop = false
): ValidatorCheckItem {
  const importance =
    item.importance ??
    getCheckImportance(checkKey, profileDefaults, item.status, isPipelineHop);
  const possibleCause =
    item.possible_cause ??
    resolvePossibleCause(checkKey, item.status, isPipelineHop);
  return {
    ...item,
    importance,
    ...(possibleCause ? { possible_cause: possibleCause } : {}),
  };
}

export function enrichPreFlightSnapshot(
  snap: PreFlightStatusSnapshot,
  fallbackProfileId: ProfileId
): PreFlightStatusSnapshot {
  const pid = snap.profile_id ?? fallbackProfileId;
  const profDef =
    PROFILE_CAMERA_DEFAULTS[pid] ?? PROFILE_CAMERA_DEFAULTS.sim_circular_x3;

  const enrichGroup = <T extends Record<string, ValidatorCheckItem | undefined>>(
    grp: T
  ): T => {
    const out: Record<string, ValidatorCheckItem | undefined> = {};
    for (const [k, v] of Object.entries(grp)) {
      if (v) {
        out[k] = enrichCheckItem(k, v, profDef, false);
      }
    }
    return out as T;
  };

  const enrichedHops: PreFlightStatusSnapshot['pipeline_health']['hops'] = {};
  for (const [hid, hop] of Object.entries(snap.pipeline_health?.hops ?? {})) {
    enrichedHops[hid] = {
      ...hop,
      check: enrichCheckItem(hid, hop.check, profDef, true),
    };
  }

  const enrichedDrones: PreFlightStatusSnapshot['drones'] = {};
  for (const [ns, d] of Object.entries(snap.drones ?? {})) {
    enrichedDrones[ns] = {
      ...d,
      checks: enrichGroup(d.checks),
    };
  }

  const enrichedWarnings = (snap.warnings ?? []).map((w) => {
    const isPipe = w.scope.startsWith('pipeline');
    const importance =
      w.importance ??
      getCheckImportance(w.check_id, profDef, w.status, isPipe);
    const possibleCause =
      w.possible_cause ?? resolvePossibleCause(w.check_id, w.status, isPipe);
    return {
      ...w,
      importance,
      ...(possibleCause ? { possible_cause: possibleCause } : {}),
    };
  });

  return {
    ...snap,
    pipeline_health: {
      ...snap.pipeline_health,
      hops: enrichedHops,
    },
    algo_validation: {
      ...snap.algo_validation,
      checks: enrichGroup(snap.algo_validation.checks),
    },
    camera_checks: enrichGroup(snap.camera_checks),
    swarm_checks: enrichGroup(snap.swarm_checks),
    operator_checks: enrichGroup(snap.operator_checks),
    drones: enrichedDrones,
    warnings: enrichedWarnings,
  };
}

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
