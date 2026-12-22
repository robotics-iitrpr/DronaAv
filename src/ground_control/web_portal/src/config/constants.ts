import type { FormationParams, FsmStage, PidGainsMap } from '../types/swarm';

export const DRONE_IDENTITY_PALETTE: readonly string[] = [
  '#2563EB', // 1. Electric Blue
  '#059669', // 2. Vivid Emerald
  '#EA580C', // 3. Vibrant Orange
  '#9333EA', // 4. Vivid Purple
  '#0D9488', // 5. Deep Teal
  '#DB2777', // 6. Hot Magenta
  '#4F46E5', // 7. Indigo
  '#CA8A04', // 8. Amber Gold
  '#DC2626', // 9. Crimson
  '#0891B2', // 10. Bright Cyan
] as const;

export const STUDIO_COLORS = {
  canvasBg: '#F0F7FF',
  arenaBg: '#F6FBFF',
  arenaGridMajor: '#B8D0E8',
  arenaGridMinor: '#DCE9F6',
  cardBg: '#FFFFFF',
  chipBg: '#F1F6FC',
  border: '#D6E6F7',
  textPrimary: '#0F172A',
  textSecondary: '#475569',
  electricBlue: '#0284C7',
  royalBlue: '#2563EB',
  emerald: '#059669',
  amber: '#D97706',
  coral: '#E11D48',
} as const;

export const SAFETY_THRESHOLDS = {
  defaultSafeSeparationM: 0.40,
  warnSeparationMarginM: 0.50,
  ceilingHeightM: 3.05, // 10 ft overhead camera mount
  minFloorClearanceM: 0.30, // ground-effect threshold
  locStaleTimeoutMs: 250,
  driftGoodMaxM: 0.05, // < 5 cm emerald
  driftWarnMaxM: 0.15, // 5..15 cm amber, > 15 cm coral
  plutoMaxHorizVelMps: 1.5,
  plutoMaxVertVelMps: 1.0,
  plutoMaxAccelMps2: 3.0,
  batteryFullV: 4.20,
  batteryNominalV: 3.85,
  batteryMinV: 3.35,
  batteryWarnPct: 30,
  batteryCritPct: 15,
  flightWindowTotalSec: 450, // 7.5 min safe 1S LiPo flight window
  originArucoTagId: 100,
} as const;

export const FSM_STAGE_ORDER: readonly FsmStage[] = [
  'WAITING_ODOM',
  'TAKEOFF',
  'ALIGN',
  'WAVE',
  'LAND',
] as const;

export const DEFAULT_FORMATION_PARAMS: FormationParams = {
  numDrones: 4,
  zBase: 0.40,
  amplitude: 0.25,
  tWave: 6.0,
  dSafe: SAFETY_THRESHOLDS.defaultSafeSeparationM,
  ceilingHeight: SAFETY_THRESHOLDS.ceilingHeightM,
  cameraHfovDeg: 80,
  cameraAspectRatio: 4 / 3,
  geofenceHalfX: 2.0,
  geofenceHalfY: 2.0,
  geofenceMaxZ: 2.5,
  minFloorZ: SAFETY_THRESHOLDS.minFloorClearanceM,
  totalCycles: 5,
  lineSpacing: 0.70,
  lineAxis: 'X',
  lineInPlace: false,
  circleRadius: 0.80,
  tRot: 12.0,
  deltaX: 0.40,
  deltaY: 0.0,
  moveDurationSec: 2.5,
};

export const DEFAULT_PID_GAINS: PidGainsMap = {
  kp_pos: [1.0, 1.0, 2.2],
  ki_pos: [0.08, 0.08, 0.12],
  kp_vel: [2.0, 2.0, 5.0],
  ki_vel: [0.25, 0.25, 0.40],
  kd_vel: [0.0, 0.0, 0.0],
};

export const TRAIL_HISTORY_POINTS = 140; // ~4.6 seconds at 30 Hz
export const Z_WAVEFORM_HISTORY_POINTS = 360; // ~18 seconds at 20 Hz sampling
export const MAX_EVENT_LOGS = 250;
