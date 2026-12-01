import React, { useEffect, useState } from 'react';
import {
  AlertTriangle,
  Camera,
  Check,
  CheckCircle2,
  ClipboardCopy,
  Cpu,
  Download,
  Eye,
  LineChart,
  Lock,
  Play,
  RotateCcw,
  Scan,
  ShieldCheck,
  SlidersHorizontal,
  Sparkles,
  Wrench,
  X,
  XCircle,
} from 'lucide-react';
import { PROFILE_META } from '../../config/profiles';
import {
  MOCK_SCENARIO_OPTIONS,
  PROFILE_CAMERA_DEFAULTS,
  VALIDATOR_THRESHOLDS,
} from '../../config/validatorConfig';
import { buildRosLaunchCommandString } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { evaluateTopBarGateSummary } from '../../store/validatorEngine';
import type { ProfileId } from '../../types/swarm';
import type {
  CheckStatus,
  MockValidatorScenario,
  SwarmVerdict,
  ValidatorCheckItem,
  ValidatorWarningEntry,
  ValidatorWorkspaceTab,
} from '../../types/validator';
import { CameraViewport } from '../camera/CameraPanel';
import { MotorTestWorkbench } from './MotorTestWorkbench';
import { PipelineHealthStrip } from './PipelineHealthStrip';
import { TagVerificationCard } from './TagVerificationCard';

function verdictHeaderStyle(verdict: SwarmVerdict): {
  badge: string;
  label: string;
} {
  switch (verdict) {
    case 'FLIGHT_READY':
      return {
        badge: 'border-emerald-300 bg-emerald-600 text-white',
        label: 'FLIGHT_READY — ALL GATES PASSED',
      };
    case 'INITIALIZING':
      return {
        badge: 'border-sky-300 bg-[#0284C7] text-white',
        label: 'INITIALIZING — 2.5s BUFFER WARMUP',
      };
    case 'CAUTION':
      return {
        badge: 'border-amber-300 bg-amber-500 text-white',
        label: 'CAUTION — ADVISORY / PENDING SIGN-OFFS',
      };
    case 'OFFLINE':
      return {
        badge: 'border-slate-300 bg-slate-600 text-white',
        label: 'OFFLINE — AWAITING ROS TELEMETRY',
      };
    default:
      return {
        badge: 'border-rose-300 bg-[#E11D48] text-white',
        label: 'NO_GO — CRITICAL SAFETY FAULT',
      };
  }
}

function checkChipStyle(status: CheckStatus): {
  cls: string;
  icon: React.ReactNode;
} {
  if (status === 'NOMINAL') {
    return {
      cls: 'border-emerald-200 bg-emerald-50/80 text-emerald-900',
      icon: <CheckCircle2 className="h-3.5 w-3.5 shrink-0 text-emerald-600" />,
    };
  }
  if (status === 'ADVISORY' || status === 'PENDING') {
    return {
      cls: 'border-amber-200 bg-amber-50/80 text-amber-900',
      icon: <AlertTriangle className="h-3.5 w-3.5 shrink-0 text-amber-600" />,
    };
  }
  if (status === 'CRITICAL') {
    return {
      cls: 'border-rose-300 bg-rose-50 text-rose-950',
      icon: <XCircle className="h-3.5 w-3.5 shrink-0 text-[#E11D48]" />,
    };
  }
  return {
    cls: 'border-slate-200 bg-slate-50 text-slate-600',
    icon: <ShieldCheck className="h-3.5 w-3.5 shrink-0 text-slate-400" />,
  };
}

const CHECK_LABELS: Record<string, string> = {
  comms_heartbeat: 'Link Heartbeat',
  imu_level: 'Flat Surface (IMU)',
  imu_gravity_gyro: 'Gravity & Gyro Bus',
  cam_imu_skew: 'Cam vs IMU Skew',
  yaw_stability: 'Yaw Stability',
  battery_1s: '1S LiPo Cell',
  floor_fov_margin: 'Floor Inner-80% FOV',
  rc_neutral: 'RC Neutral Trim',
  fc_modes: 'FC Modes & AUX (Ctrl Req)',
  i2c_bus: 'I2C Bus (Advisory)',
  fc_sensors_loop: 'FC Loop & ACC Trim',
  bms_health: 'BMS SoC & Current',
  motors_idle: 'Disarmed Motors Idle',
  rc_loopback: 'MSP_RC Echo Loopback',
  floor_z_zero: 'Floor Z Zero Calib',
};

function formatAspectLabel(aspectRatio: number): string {
  if (Math.abs(aspectRatio - 4 / 3) < 0.05) return '4:3';
  if (Math.abs(aspectRatio - 16 / 9) < 0.05) return '16:9';
  return aspectRatio.toFixed(2);
}

const ExpandedCheckCard: React.FC<{
  title: string;
  item: ValidatorCheckItem;
}> = ({ title, item }) => {
  const chip = checkChipStyle(item.status);
  const imp = item.importance ?? 'REQUIRED';
  return (
    <div className={`col-span-2 rounded-xl border p-2.5 text-[11px] ${chip.cls}`}>
      <div className="flex flex-wrap items-center justify-between gap-1.5">
        <div className="flex flex-wrap items-center gap-1.5 font-extrabold">
          {chip.icon}
          <span>{title}</span>
          <span
            className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${
              imp === 'REQUIRED'
                ? 'bg-rose-100 text-[#E11D48] border border-rose-200'
                : 'bg-amber-100 text-amber-800 border border-amber-200'
            }`}
          >
            {imp === 'REQUIRED' ? 'REQ' : 'OPT'}
          </span>
        </div>
        <span className="rounded bg-white/90 px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold text-[#0F172A]">
          Measured: {String(item.value ?? 'N/A')}{' '}
          {item.unit && item.unit !== 'fov' && item.unit !== 'ack'
            ? item.unit
            : ''}{' '}
          | Limit: {item.limit}
        </span>
      </div>
      <p className="mt-1.5 text-[11px] leading-snug text-[#1E293B]">
        {item.reason}
      </p>
      {item.possible_cause && (
        <div className="mt-1.5 rounded-lg border border-amber-200/90 bg-white/80 px-2.5 py-1.5 text-[10px] leading-snug text-[#334155]">
          <strong className="font-extrabold text-[#0F172A]">
            Possible Cause:{' '}
          </strong>
          <span>{item.possible_cause}</span>
        </div>
      )}
      {item.action && item.action !== 'None' && (
        <div className="mt-1 text-[10px] font-extrabold text-[#0F172A]">
          Fix: <span className="text-[#0284C7]">{item.action}</span>
        </div>
      )}
    </div>
  );
};

export const PreFlightValidatorModal: React.FC = () => {
  const open = useSwarmStore((s) => s.preFlightOpen);
  const preferredValidatorTab = useSwarmStore((s) => s.preferredValidatorTab);
  const validatorTabSyncNonce = useSwarmStore((s) => s.validatorTabSyncNonce);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const profileId = useSwarmStore((s) => s.topicConfig.profileId);
  const droneSlots = useSwarmStore((s) => s.topicConfig.drones);
  const liveDrones = useSwarmStore((s) => s.drones);
  const params = useSwarmStore((s) => s.formationParams);
  const snapshot = useSwarmStore((s) => s.preflightSnapshot);
  const mockScenario = useSwarmStore((s) => s.mockValidatorScenario);
  const cameraFps = useSwarmStore((s) => s.cameraFps);

  const setPreFlightOpen = useSwarmStore((s) => s.setPreFlightOpen);
  const setLiveGraphsModalOpen = useSwarmStore(
    (s) => s.setLiveGraphsModalOpen
  );
  const setActiveMode = useSwarmStore((s) => s.setActiveMode);
  const selectProfilePreset = useSwarmStore((s) => s.selectProfilePreset);
  const updateFormationParams = useSwarmStore((s) => s.updateFormationParams);
  const applyParamsToMockSim = useSwarmStore((s) => s.applyParamsToMockSim);
  const resetPreFlightForNextFlight = useSwarmStore(
    (s) => s.resetPreFlightForNextFlight
  );
  const setMockValidatorScenario = useSwarmStore(
    (s) => s.setMockValidatorScenario
  );
  const exportPreFlightCertificateJson = useSwarmStore(
    (s) => s.exportPreFlightCertificateJson
  );
  const requestGuardedFlightAction = useSwarmStore(
    (s) => s.requestGuardedFlightAction
  );
  const bypassLocalization = useSwarmStore((s) => s.bypassLocalization);
  const setBypassLocalization = useSwarmStore((s) => s.setBypassLocalization);
  const calibrateDroneAcc = useSwarmStore((s) => s.calibrateDroneAcc);

  const [tab, setTab] = useState<ValidatorWorkspaceTab>(preferredValidatorTab);
  const [expandedRowNs, setExpandedRowNs] = useState<string | null>(null);
  const [forcedHopKey, setForcedHopKey] = useState<string | null>(null);
  const [forcedHopSeq, setForcedHopSeq] = useState(0);
  const [preview80Fov, setPreview80Fov] = useState(true);
  const [copied, setCopied] = useState(false);

  useEffect(() => {
    if (open) {
      setTab(preferredValidatorTab);
    }
  }, [open, preferredValidatorTab, validatorTabSyncNonce]);

  if (!open) return null;

  const vMeta = verdictHeaderStyle(snapshot.swarm_verdict);
  const gateSummary = evaluateTopBarGateSummary(snapshot, profileId);
  const droneEntries = Object.values(snapshot.drones);
  const activeCount = snapshot.active_drone_ids.length;
  const useCompactTable = droneEntries.length > 4;
  const algo = snapshot.algo_validation;
  const algoMetrics = algo.metrics;

  const handleCopyLaunch = async () => {
    const cmd = buildRosLaunchCommandString(activeMode, params);
    try {
      await navigator.clipboard.writeText(cmd);
      setCopied(true);
      window.setTimeout(() => setCopied(false), 2000);
    } catch {
      setCopied(false);
    }
  };

  const numField = (
    label: string,
    value: number,
    onChange: (n: number) => void,
    step = 0.05,
    min = 0,
    max = 20
  ) => (
    <label className="flex flex-col gap-0.5">
      <span className="text-[10px] font-bold text-[#475569]">{label}</span>
      <input
        type="number"
        step={step}
        min={min}
        max={max}
        value={Number(value.toFixed(3))}
        onChange={(e) => {
          const parsed = Number(e.target.value);
          if (Number.isFinite(parsed)) onChange(parsed);
        }}
        className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1 font-mono tabular-nums text-xs font-semibold text-[#0F172A] focus:border-[#0284C7] focus:bg-white focus:outline-none"
      />
    </label>
  );

  // Per-tab status badge computation
  const activeIds = snapshot.active_drone_ids.filter(
    (ns) => !snapshot.drones[ns]?.evicted
  );
  const sensorCheckItems: ValidatorCheckItem[] = [
    ...Object.values(snapshot.pipeline_health?.hops ?? {}).map((h) => h.check),
    ...Object.values(snapshot.camera_checks ?? {}),
    snapshot.swarm_checks.floor_spacing,
    snapshot.swarm_checks.battery_spread,
    ...activeIds.flatMap((ns) =>
      Object.values(snapshot.drones[ns]?.checks ?? {})
    ),
    snapshot.operator_checks.tags_mounted,
    snapshot.operator_checks.tag_size_verified,
    snapshot.operator_checks.tag_nose_orientation,
    snapshot.operator_checks.arena_clear,
  ];
  const sensorReqIssues = sensorCheckItems.filter(
    (c) =>
      c.status !== 'NOMINAL' &&
      c.status !== 'N/A' &&
      (c.importance ?? 'REQUIRED') === 'REQUIRED'
  ).length;
  const sensorOptIssues = sensorCheckItems.filter(
    (c) =>
      c.status !== 'NOMINAL' &&
      c.status !== 'N/A' &&
      c.importance === 'OPTIONAL'
  ).length;
  const sensorBadge =
    sensorReqIssues > 0
      ? {
          cls: 'bg-[#E11D48] text-white',
          label: `CRIT (${sensorReqIssues})`,
        }
      : sensorOptIssues > 0
        ? {
            cls: 'bg-amber-500 text-white',
            label: `OPT (${sensorOptIssues})`,
          }
        : { cls: 'bg-emerald-600 text-white', label: 'OK' };

  const motorStatuses = activeIds.map(
    (ns) =>
      snapshot.drones[ns]?.motor_clearance ??
      snapshot.operator_state.motor_clearances[ns] ??
      'PENDING'
  );
  const anyMotorFail = motorStatuses.some((s) => s === 'FAIL');
  const allMotorPass =
    activeIds.length > 0 && motorStatuses.every((s) => s === 'PASS');
  const motorBadge = anyMotorFail
    ? { cls: 'bg-[#E11D48] text-white', label: 'FAIL' }
    : allMotorPass
      ? { cls: 'bg-emerald-600 text-white', label: 'PASS' }
      : { cls: 'bg-[#E11D48] text-white', label: 'PENDING' };

  const algoChecksArr = Object.values(algo.checks);
  const algoReqIssues = algoChecksArr.filter(
    (c) =>
      c.status !== 'NOMINAL' &&
      c.status !== 'N/A' &&
      (c.importance ?? 'REQUIRED') === 'REQUIRED'
  ).length;
  const algoOptIssues = algoChecksArr.filter(
    (c) =>
      c.status !== 'NOMINAL' &&
      c.status !== 'N/A' &&
      c.importance === 'OPTIONAL'
  ).length;
  const algoBadge =
    algoReqIssues > 0
      ? { cls: 'bg-[#E11D48] text-white', label: `CRIT (${algoReqIssues})` }
      : algoOptIssues > 0
        ? { cls: 'bg-amber-500 text-white', label: `OPT (${algoOptIssues})` }
        : { cls: 'bg-emerald-600 text-white', label: 'OK' };

  const handleWarningClick = (w: ValidatorWarningEntry) => {
    const hopKeys = Object.keys(snapshot.pipeline_health?.hops ?? {});
    const jumpToPipelineHop = (hk: string) => {
      setTab('sensors');
      setForcedHopKey(hk);
      setForcedHopSeq((n) => n + 1);
      window.setTimeout(() => {
        document
          .querySelector('[data-tour="pipeline-strip"]')
          ?.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
      }, 30);
    };

    if (w.scope.startsWith('pipeline:')) {
      jumpToPipelineHop(w.scope.slice('pipeline:'.length));
      return;
    }
    if (hopKeys.includes(w.check_id)) {
      jumpToPipelineHop(w.check_id);
      return;
    }
    if (w.check_id === 'motors_verified' || w.check_id === 'motor_clearance') {
      setTab('motors');
      return;
    }
    if (w.scope === 'algo') {
      setTab('algo');
      return;
    }
    setTab('sensors');
  };

  // 1-Click Corrective Action for Fit Crest to FOV
  const floorCm = (v: number) => Math.floor(v * 100) / 100;
  const handleFitCrestToFov = () => {
    const marginGuard = 0.03;
    const minSpan = Math.max(
      0.2,
      Math.min(algoMetrics.fov_half_x_m, algoMetrics.fov_half_y_m) - marginGuard
    );
    const aspect = Math.max(0.5, params.cameraAspectRatio ?? 4 / 3);
    const tanH = Math.tan((params.cameraHfovDeg * 0.5 * Math.PI) / 180);
    const tanV = tanH / aspect;

    if (activeMode === 'circle_wave') {
      if (minSpan >= algoMetrics.recommended_min_radius_m) {
        updateFormationParams({
          circleRadius: floorCm(
            Math.max(
              algoMetrics.recommended_min_radius_m,
              Math.min(params.circleRadius, minSpan)
            )
          ),
        });
      } else {
        const needClearance =
          (algoMetrics.recommended_min_radius_m +
            VALIDATOR_THRESHOLDS.fovMarginM +
            marginGuard) /
          Math.max(1e-3, Math.min(tanH, tanV));
        const maxZCrest = Math.max(params.minFloorZ, params.ceilingHeight - needClearance);
        const nextZBase = Math.max(
          params.minFloorZ,
          Math.min(params.zBase, floorCm(maxZCrest))
        );
        const maxAmp = Math.max(0, maxZCrest - nextZBase);
        updateFormationParams({
          circleRadius: Number(algoMetrics.recommended_min_radius_m.toFixed(2)),
          zBase: nextZBase,
          amplitude: floorCm(Math.min(params.amplitude, maxAmp)),
        });
      }
    } else {
      const spanLimit =
        params.lineAxis === 'Y'
          ? algoMetrics.fov_half_y_m
          : algoMetrics.fov_half_x_m;
      const safeHalf = Math.max(0.2, spanLimit - marginGuard);
      const minHalfNeeded =
        params.numDrones > 1
          ? ((params.numDrones - 1) * algoMetrics.recommended_min_spacing_m) * 0.5
          : 0.2;
      if (safeHalf >= minHalfNeeded) {
        const maxSpacing =
          params.numDrones > 1
            ? Math.max(0.2, (2 * safeHalf) / (params.numDrones - 1))
            : params.lineSpacing;
        updateFormationParams({
          lineSpacing: floorCm(maxSpacing),
        });
      } else {
        const tanAxis = params.lineAxis === 'Y' ? tanV : tanH;
        const needClearance =
          (minHalfNeeded + VALIDATOR_THRESHOLDS.fovMarginM + marginGuard) /
          Math.max(1e-3, tanAxis);
        const maxZCrest = Math.max(params.minFloorZ, params.ceilingHeight - needClearance);
        const nextZBase = Math.max(
          params.minFloorZ,
          Math.min(params.zBase, floorCm(maxZCrest))
        );
        const maxAmp = Math.max(0, maxZCrest - nextZBase);
        updateFormationParams({
          lineSpacing: Number(algoMetrics.recommended_min_spacing_m.toFixed(2)),
          zBase: nextZBase,
          amplitude: floorCm(Math.min(params.amplitude, maxAmp)),
        });
      }
    }
  };

  // Isotropic 1:1 Meter-to-Pixel Top-Down (X-Y) & Side-Elevation (X-Z) geometry
  const plotW = 240;
  const plotH = 190;
  const formationHalfSpan =
    activeMode === 'circle_wave'
      ? params.circleRadius
      : Math.max(0, ((params.numDrones - 1) * params.lineSpacing) * 0.5);
  const maxExtentXY =
    Math.max(
      params.geofenceHalfX,
      params.geofenceHalfY,
      algoMetrics.fov_half_x_m,
      algoMetrics.fov_half_y_m,
      formationHalfSpan,
      1.2
    ) * 1.15;
  const pxPerMeterXY = Math.min(
    (plotW - 20) / (2 * maxExtentXY),
    (plotH - 20) / (2 * maxExtentXY)
  );
  const cxXY = plotW * 0.5;
  const cyXY = plotH * 0.5;
  const gfHalfPxX = params.geofenceHalfX * pxPerMeterXY;
  const gfHalfPxY = params.geofenceHalfY * pxPerMeterXY;
  const fovHalfPxX = algoMetrics.fov_half_x_m * pxPerMeterXY;
  const fovHalfPxY = algoMetrics.fov_half_y_m * pxPerMeterXY;

  // Side-Elevation (X-Z) isotropic mapping
  const floorFootprintHalfX =
    params.ceilingHeight *
    Math.tan((params.cameraHfovDeg * 0.5 * Math.PI) / 180);
  const maxExtentXZ_X =
    Math.max(
      params.geofenceHalfX,
      floorFootprintHalfX,
      formationHalfSpan,
      1.2
    ) * 1.15;
  const zMin = Math.max(0, params.zBase - Math.abs(params.amplitude));
  const zMax = params.zBase + Math.abs(params.amplitude);
  const maxHeightZ = Math.max(
    params.ceilingHeight + 0.28,
    params.geofenceMaxZ + 0.3,
    zMax + 0.2,
    3.2
  );
  const pxPerMeterXZ = Math.min(
    (plotW - 24) / (2 * maxExtentXZ_X),
    (plotH - 26) / maxHeightZ
  );
  const cxXZ = plotW * 0.5;
  const floorY_XZ = plotH - 14;
  const zToY = (z: number) => floorY_XZ - z * pxPerMeterXZ;

  const lockedTagCount = activeIds.filter((ns) => {
    const d = snapshot.drones[ns];
    return d && d.checks.comms_heartbeat.status === 'NOMINAL';
  }).length;

  const profilePresetIds = (Object.keys(PROFILE_META) as ProfileId[]).filter(
    (pid) => pid !== 'custom'
  );

  return (
    <div
      className="fixed inset-0 z-40 flex items-center justify-center bg-slate-900/35 p-3 backdrop-blur-xs"
      role="dialog"
      aria-modal="true"
      aria-label="Pre-Flight Hardware, Pipeline & Formation Validator"
    >
      <div
        data-tour="preflight-modal"
        className="flex max-h-[94vh] w-full max-w-[1440px] flex-col overflow-hidden rounded-2xl border border-[#D6E6F7] bg-[#F4F9FF] shadow-2xl"
      >
        {/* Top Verdict & Controls Header */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] bg-white px-4 py-2.5">
          <div className="flex flex-wrap items-center gap-2.5">
            <div className="flex h-8 w-8 items-center justify-center rounded-xl bg-gradient-to-br from-[#0284C7] to-[#2563EB] text-white shadow-2xs">
              <SlidersHorizontal className="h-4 w-4" />
            </div>
            <div>
              <div className="flex flex-wrap items-center gap-2">
                <h2 className="text-sm font-extrabold text-[#0F172A]">
                  Pre-Flight Readiness &amp; Pipeline Validator
                </h2>
                <span
                  className={`rounded-full border px-2.5 py-0.5 font-mono tabular-nums text-[11px] font-extrabold ${vMeta.badge}`}
                >
                  {vMeta.label}
                </span>
                {snapshot.latched && (
                  <span className="inline-flex items-center gap-1 rounded-md border border-sky-200 bg-sky-50 px-2 py-0.5 font-mono text-[10px] font-bold text-[#0284C7]">
                    <Lock className="h-3 w-3" />
                    IN-FLIGHT LATCH (GROUND MASKED · LOW-BAT LIVE)
                  </span>
                )}
                {(bypassLocalization || snapshot.bypass_localization) && (
                  <span className="inline-flex items-center gap-1 rounded-md border border-amber-300 bg-amber-50 px-2 py-0.5 font-mono text-[10px] font-extrabold text-amber-900">
                    NO-CAM ARM MODE (LOC BYPASSED)
                  </span>
                )}
                {sourceMode === 'live' && !snapshot.validator_node_online && (
                  <span className="rounded-md border border-amber-300 bg-amber-50 px-2 py-0.5 font-mono text-[10px] font-bold text-amber-800">
                    CLIENT FALLBACK (ros2 run ground_control preflight_validator)
                  </span>
                )}
              </div>

              {/* Warmup Bar + Summary */}
              <div className="mt-1 flex items-center gap-2.5 text-[11px] text-[#475569]">
                <div className="flex items-center gap-1.5">
                  <span className="font-mono text-[10px] font-bold">
                    Warmup {snapshot.warmup_pct.toFixed(0)}%
                  </span>
                  <div className="h-1.5 w-24 overflow-hidden rounded-full bg-[#E2EDF8]">
                    <div
                      className="h-full bg-[#0284C7] transition-all"
                      style={{ width: `${snapshot.warmup_pct}%` }}
                    />
                  </div>
                </div>
                <span>|</span>
                <span>
                  Active Fleet: <strong>{activeCount}</strong> drones (
                  {snapshot.warnings.length} active warning
                  {snapshot.warnings.length === 1 ? '' : 's'})
                </span>
              </div>
            </div>
          </div>

          {/* Right Header Controls: Bypass Loc Switch, Profile, Mock Scenario, Reset, Live Graphs, Export, Close */}
          <div className="flex flex-wrap items-center gap-1.5">
            <label
              title="Mask localization errors in Pre-Flight Matrix AND allow trajectory_controller to arm in place without camera"
              className={`inline-flex cursor-pointer items-center gap-1.5 rounded-lg border px-2.5 py-1.5 text-[11px] font-bold transition select-none ${
                bypassLocalization
                  ? 'border-amber-400 bg-amber-50 text-amber-900'
                  : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#0F172A] hover:bg-[#F1F6FC]'
              }`}
            >
              <input
                type="checkbox"
                checked={bypassLocalization}
                onChange={(e) => void setBypassLocalization(e.target.checked)}
                className="h-3.5 w-3.5 accent-amber-600"
              />
              <span>Bypass Localization (No-Cam Arm)</span>
            </label>

            <select
              aria-label="Validator Hardware Profile"
              value={profileId}
              onChange={(e) => {
                const val = e.target.value as ProfileId;
                if (val !== 'custom') {
                  selectProfilePreset(val);
                }
              }}
              className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
            >
              {profilePresetIds.map((pid) => {
                const ar = PROFILE_CAMERA_DEFAULTS[pid].aspectRatio;
                return (
                  <option key={pid} value={pid}>
                    Profile: {PROFILE_META[pid].name} ({formatAspectLabel(ar)})
                  </option>
                );
              })}
              {profileId === 'custom' && (
                <option value="custom" disabled>
                  Profile: {PROFILE_META.custom.name}
                </option>
              )}
            </select>

            {sourceMode === 'mock' && (
              <select
                aria-label="Mock Pre-Flight Scenario"
                value={mockScenario}
                onChange={(e) =>
                  void setMockValidatorScenario(
                    e.target.value as MockValidatorScenario
                  )
                }
                className="rounded-lg border border-amber-300 bg-amber-50 px-2.5 py-1.5 text-[11px] font-bold text-amber-950 focus:border-amber-500 focus:outline-none"
              >
                {MOCK_SCENARIO_OPTIONS.map((opt) => (
                  <option key={opt.id} value={opt.id}>
                    Scenario: {opt.label}
                  </option>
                ))}
              </select>
            )}

            <button
              type="button"
              onClick={() => void resetPreFlightForNextFlight(false)}
              className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] transition"
              title="Unlatch ground checks, clear motor sign-offs, and restart 2.5s sensor warmup"
            >
              <RotateCcw className="h-3.5 w-3.5 text-[#0284C7]" />
              <span>Reset for Next Flight</span>
            </button>

            <button
              type="button"
              onClick={() => setLiveGraphsModalOpen(true)}
              className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] transition"
              title="Open Continuous Real-Time Telemetry Line Graphs"
            >
              <LineChart className="h-3.5 w-3.5 text-[#0284C7]" />
              <span>Live Graphs</span>
            </button>

            <button
              type="button"
              onClick={exportPreFlightCertificateJson}
              className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] transition"
              title="Download timestamped JSON Pre-Flight Readiness Certificate"
            >
              <Download className="h-3.5 w-3.5 text-[#0284C7]" />
              <span>Export JSON</span>
            </button>

            <button
              type="button"
              onClick={() => setPreFlightOpen(false)}
              className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB] hover:text-[#0F172A]"
              aria-label="Close Pre-Flight Validator"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Pinned 4-Layer ROS 2 Pipeline Health Strip */}
        <PipelineHealthStrip
          pipeline={snapshot.pipeline_health}
          forcedHopKey={forcedHopKey}
          forcedHopSeq={forcedHopSeq}
          onSelectHop={() => setForcedHopKey(null)}
        />

        {/* Main 2-Column Workspace (~66% Left Tabbed | ~34% Right Pinned) */}
        <div className="grid flex-1 grid-cols-1 gap-3 overflow-y-auto p-3.5 lg:grid-cols-12">
          {/* LEFT COLUMN: Tabbed Sensors / Motor Workbench / Algo Dry-Run */}
          <div className="flex flex-col gap-3 lg:col-span-8">
            {/* Workspace Tab Switcher */}
            <div
              data-tour="preflight-tabs"
              className="inline-flex rounded-xl border border-[#D6E6F7] bg-white p-1 shadow-2xs"
            >
              <button
                type="button"
                onClick={() => setTab('sensors')}
                className={`flex flex-1 items-center justify-center gap-1.5 rounded-lg py-1.5 text-xs font-extrabold transition ${
                  tab === 'sensors'
                    ? 'bg-[#0284C7] text-white shadow-2xs'
                    : 'text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                <Cpu className="h-3.5 w-3.5" />
                <span>1. Sensors, Surface &amp; Spacing</span>
                <span
                  className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${sensorBadge.cls}`}
                >
                  {sensorBadge.label}
                </span>
              </button>
              <button
                type="button"
                onClick={() => setTab('motors')}
                className={`flex flex-1 items-center justify-center gap-1.5 rounded-lg py-1.5 text-xs font-extrabold transition ${
                  tab === 'motors'
                    ? 'bg-[#0284C7] text-white shadow-2xs'
                    : 'text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                <Wrench className="h-3.5 w-3.5" />
                <span>2. Motor Test Workbench</span>
                <span
                  className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${motorBadge.cls}`}
                >
                  {motorBadge.label}
                </span>
              </button>
              <button
                type="button"
                onClick={() => setTab('algo')}
                className={`flex flex-1 items-center justify-center gap-1.5 rounded-lg py-1.5 text-xs font-extrabold transition ${
                  tab === 'algo'
                    ? 'bg-[#0284C7] text-white shadow-2xs'
                    : 'text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                <Eye className="h-3.5 w-3.5" />
                <span>3. Algo &amp; 2D FOV Dry-Run</span>
                <span
                  className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${algoBadge.cls}`}
                >
                  {algoBadge.label}
                </span>
              </button>
            </div>

            {/* TAB 1: SENSORS, SURFACE, CAMERA & FLOOR SPACING */}
            {tab === 'sensors' && (
              <div className="space-y-3">
                {/* Swarm Floor Spacing + Camera Optics Summary Row */}
                <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-3">
                  {[
                    {
                      title: 'Takeoff Floor Spacing',
                      item: snapshot.swarm_checks.floor_spacing,
                    },
                    {
                      title: 'Camera Optics & Glare',
                      item: snapshot.camera_checks.optics_exposure_sharpness,
                    },
                    {
                      title: 'Localizer Tag Size Sync',
                      item: snapshot.camera_checks.tag_size_sync,
                    },
                  ].map((card) => {
                    const st = checkChipStyle(card.item.status);
                    const imp = card.item.importance ?? 'REQUIRED';
                    return (
                      <div
                        key={card.title}
                        className={`rounded-xl border p-2.5 ${st.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1.5">
                          <div className="flex items-center gap-1.5 text-xs font-extrabold">
                            {st.icon}
                            <span>{card.title}</span>
                            <span className="rounded bg-white/80 px-1 py-0.2 font-mono text-[8px] font-extrabold text-[#475569]">
                              {imp === 'REQUIRED' ? 'REQ' : 'OPT'}
                            </span>
                          </div>
                          <span className="rounded bg-white/85 px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-extrabold">
                            {String(card.item.value ?? 'N/A')} {card.item.unit}
                          </span>
                        </div>
                        <p className="mt-1 text-[10px] leading-snug opacity-90">
                          {card.item.reason}
                        </p>
                        {card.item.possible_cause && (
                          <div className="mt-1.5 rounded border border-amber-200 bg-white/80 px-2 py-1 text-[10px] text-[#334155]">
                            <strong>Possible Cause:</strong>{' '}
                            {card.item.possible_cause}
                          </div>
                        )}
                        {card.item.action && card.item.action !== 'None' && (
                          <div className="mt-1 rounded border border-sky-200 bg-sky-50/80 px-2 py-1 text-[10px] text-sky-900">
                            <strong>Fix:</strong> {card.item.action}
                          </div>
                        )}
                      </div>
                    );
                  })}
                </div>

                {/* Per-Drone Fleet Cards (N <= 4) OR Compact Expandable Table (N = 5..10) */}
                {!useCompactTable ? (
                  <div className="grid grid-cols-1 gap-2.5 md:grid-cols-2">
                    {droneEntries.map((d) => {
                      const slotMeta = droneSlots.find(
                        (s) => s.namespace === d.drone_id
                      );
                      const liveMeta = liveDrones.find(
                        (ld) => ld.namespace === d.drone_id
                      );
                      const linkDisplay =
                        liveMeta?.locHz !== null && liveMeta?.locHz !== undefined
                          ? `${liveMeta.locHz.toFixed(0)} Hz`
                          : `${String(d.checks.comms_heartbeat.value ?? 'N/A')} ${d.checks.comms_heartbeat.unit}`;

                      return (
                        <div
                          key={d.drone_id}
                          className={`rounded-xl border bg-white p-3 shadow-2xs ${
                            d.verdict === 'NO_GO'
                              ? 'border-rose-300'
                              : d.verdict === 'FLIGHT_READY'
                                ? 'border-emerald-200'
                                : 'border-[#D6E6F7]'
                          }`}
                        >
                          {/* Per-Drone Summary Header */}
                          <div className="flex flex-wrap items-center justify-between gap-1.5 border-b border-[#E8F1FB] pb-2">
                            <div className="flex flex-wrap items-center gap-1.5">
                              {slotMeta && (
                                <span
                                  className="h-2.5 w-2.5 rounded-full"
                                  style={{ backgroundColor: slotMeta.color }}
                                />
                              )}
                              <span className="font-mono text-xs font-extrabold text-[#0F172A]">
                                {d.drone_id}
                              </span>
                              {slotMeta && (
                                <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] font-bold text-[#475569]">
                                  Tag #{slotMeta.arucoId}
                                </span>
                              )}
                              {d.evicted && (
                                <span className="rounded bg-slate-200 px-1.5 py-0.2 font-mono text-[9px] font-bold text-slate-700">
                                  EVICTED
                                </span>
                              )}
                            </div>

                            <div className="flex items-center gap-1.5">
                              <span
                                className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${
                                  d.motor_clearance === 'PASS'
                                    ? 'bg-emerald-100 text-emerald-800'
                                    : d.motor_clearance === 'FAIL'
                                      ? 'bg-rose-100 text-[#E11D48]'
                                      : 'bg-amber-100 text-amber-800'
                                }`}
                              >
                                Motor: {d.motor_clearance}
                              </span>
                              <span
                                className={`rounded-full px-2 py-0.5 font-mono text-[10px] font-extrabold ${
                                  d.verdict === 'FLIGHT_READY'
                                    ? 'bg-emerald-50 text-emerald-700'
                                    : d.verdict === 'NO_GO'
                                      ? 'bg-rose-50 text-[#E11D48]'
                                      : 'bg-amber-50 text-amber-800'
                                }`}
                              >
                                {d.verdict}
                              </span>
                            </div>
                          </div>

                          {/* Compact Numeric Telemetry Subheader */}
                          <div className="mt-1.5 flex flex-wrap items-center justify-between gap-1.5 rounded-lg bg-[#F8FBFF] px-2 py-1 font-mono tabular-nums text-[9px] text-[#475569]">
                            <span>
                              Tilt:{' '}
                              <strong className="text-[#0F172A]">
                                {d.checks.imu_level.value !== null
                                  ? `${d.checks.imu_level.value}°`
                                  : 'N/A'}
                              </strong>
                            </span>
                            <span>
                              ω(dps):{' '}
                              <strong className="text-[#0F172A]">
                                {liveMeta?.gyroDps
                                  ? `${liveMeta.gyroDps.x.toFixed(1)}/${liveMeta.gyroDps.y.toFixed(1)}/${liveMeta.gyroDps.z.toFixed(1)}`
                                  : 'N/A'}
                              </strong>
                            </span>
                            <span>
                              Bat:{' '}
                              <strong className="text-[#0F172A]">
                                {d.checks.battery_1s.value !== null &&
                                d.checks.battery_1s.value !== 'N/A'
                                  ? `${d.checks.battery_1s.value}V`
                                  : 'N/A'}
                              </strong>
                            </span>
                            <span>
                              Link:{' '}
                              <strong className="text-[#0F172A]">
                                {linkDisplay}
                              </strong>
                            </span>
                            {!d.armed && (
                              <button
                                type="button"
                                onClick={() => void calibrateDroneAcc(d.drone_id)}
                                className="rounded border border-[#CBDCEB] bg-white px-1.5 py-0.5 font-sans text-[9px] font-bold text-[#0284C7] hover:bg-sky-50"
                                title="Trigger disarmed flat ACC calibration"
                              >
                                Cal ACC
                              </button>
                            )}
                          </div>

                          {/* Checks: NOMINAL/N/A compact chips; non-nominal auto-expanded untruncated */}
                          <div className="mt-2 grid grid-cols-2 gap-1.5">
                            {(
                              Object.entries(d.checks) as [
                                string,
                                ValidatorCheckItem | undefined,
                              ][]
                            )
                              .filter(
                                (entry): entry is [string, ValidatorCheckItem] =>
                                  Boolean(entry[1])
                              )
                              .map(([ckey, cval]) => {
                              const label = CHECK_LABELS[ckey] ?? ckey;
                              if (
                                cval.status !== 'NOMINAL' &&
                                cval.status !== 'N/A'
                              ) {
                                return (
                                  <ExpandedCheckCard
                                    key={ckey}
                                    title={label}
                                    item={cval}
                                  />
                                );
                              }
                              const chip = checkChipStyle(cval.status);
                              const imp = cval.importance ?? 'REQUIRED';
                              return (
                                <div
                                  key={ckey}
                                  className={`rounded-lg border px-2 py-1.5 text-[10px] ${chip.cls}`}
                                  title={cval.reason}
                                >
                                  <div className="flex items-center justify-between gap-1 font-bold">
                                    <span className="flex items-center gap-1">
                                      <span>{label}</span>
                                      <span className="rounded bg-white/80 px-1 text-[8px] font-extrabold text-[#475569]">
                                        {imp === 'REQUIRED' ? 'REQ' : 'OPT'}
                                      </span>
                                    </span>
                                    <span className="font-mono tabular-nums">
                                      {String(cval.value ?? '--')}{' '}
                                      {cval.unit !== 'fov' ? cval.unit : ''}
                                    </span>
                                  </div>
                                </div>
                              );
                            })}
                          </div>
                        </div>
                      );
                    })}
                  </div>
                ) : (
                  <div className="overflow-hidden rounded-xl border border-[#D6E6F7] bg-white shadow-2xs">
                    <table className="w-full text-left text-[11px]">
                      <thead className="border-b border-[#D6E6F7] bg-[#F8FBFF] font-bold text-[#475569]">
                        <tr>
                          <th className="px-3 py-2">Drone</th>
                          <th className="px-3 py-2">Verdict</th>
                          <th className="px-3 py-2">IMU Tilt</th>
                          <th className="px-3 py-2">Yaw Offset</th>
                          <th className="px-3 py-2">1S LiPo</th>
                          <th className="px-3 py-2">Motor Check</th>
                          <th className="px-3 py-2">Link</th>
                        </tr>
                      </thead>
                      <tbody className="divide-y divide-[#E8F1FB] font-mono tabular-nums">
                        {droneEntries.map((d) => {
                          const isExp = expandedRowNs === d.drone_id;
                          return (
                            <React.Fragment key={d.drone_id}>
                              <tr
                                onClick={() =>
                                  setExpandedRowNs(isExp ? null : d.drone_id)
                                }
                                className="cursor-pointer hover:bg-[#F8FBFF]"
                              >
                                <td className="px-3 py-2 font-extrabold text-[#0F172A]">
                                  {d.drone_id}
                                </td>
                                <td className="px-3 py-2">
                                  <span
                                    className={`rounded px-1.5 py-0.5 text-[10px] font-extrabold ${
                                      d.verdict === 'FLIGHT_READY'
                                        ? 'bg-emerald-50 text-emerald-700'
                                        : d.verdict === 'NO_GO'
                                          ? 'bg-rose-50 text-[#E11D48]'
                                          : 'bg-amber-50 text-amber-800'
                                    }`}
                                  >
                                    {d.verdict}
                                  </span>
                                </td>
                                <td className="px-3 py-2">
                                  {String(d.checks.imu_level.value ?? '--')}°
                                </td>
                                <td className="px-3 py-2">
                                  {d.yaw_offset_deg !== null
                                    ? `${d.yaw_offset_deg >= 0 ? '+' : ''}${d.yaw_offset_deg.toFixed(1)}°`
                                    : 'N/A'}
                                </td>
                                <td className="px-3 py-2">
                                  {String(d.checks.battery_1s.value ?? 'N/A')}{' '}
                                  {d.checks.battery_1s.unit}
                                </td>
                                <td className="px-3 py-2 font-bold">
                                  {d.motor_clearance}
                                </td>
                                <td className="px-3 py-2">
                                  {String(d.checks.comms_heartbeat.value)}{' '}
                                  {d.checks.comms_heartbeat.unit}
                                </td>
                              </tr>
                              {isExp && (
                                <tr className="bg-[#F8FBFF]">
                                  <td colSpan={7} className="p-3 font-sans">
                                    <div className="grid grid-cols-2 gap-2">
                                      {(
                                        Object.entries(d.checks) as [
                                          string,
                                          ValidatorCheckItem | undefined,
                                        ][]
                                      )
                                        .filter(
                                          (
                                            entry
                                          ): entry is [
                                            string,
                                            ValidatorCheckItem,
                                          ] => Boolean(entry[1])
                                        )
                                        .map(([ckey, cval]) =>
                                        cval.status !== 'NOMINAL' &&
                                        cval.status !== 'N/A' ? (
                                          <ExpandedCheckCard
                                            key={ckey}
                                            title={CHECK_LABELS[ckey] ?? ckey}
                                            item={cval}
                                          />
                                        ) : (
                                          <div
                                            key={ckey}
                                            className={`rounded-lg border p-2 text-[10px] ${
                                              checkChipStyle(cval.status).cls
                                            }`}
                                          >
                                            <div className="font-bold">
                                              {CHECK_LABELS[ckey] ?? ckey}:{' '}
                                              {String(cval.value)} {cval.unit}
                                            </div>
                                            <div className="mt-0.5">
                                              {cval.reason}
                                            </div>
                                          </div>
                                        )
                                      )}
                                    </div>
                                  </td>
                                </tr>
                              )}
                            </React.Fragment>
                          );
                        })}
                      </tbody>
                    </table>
                  </div>
                )}
              </div>
            )}

            {/* TAB 2: MOTOR TEST WORKBENCH */}
            {tab === 'motors' && (
              <div className="rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
                <MotorTestWorkbench snapshot={snapshot} />
              </div>
            )}

            {/* TAB 3: UPGRADED ALGO & ISOTROPIC 2D RECTANGULAR FOV DRY-RUN */}
            {tab === 'algo' && (
              <div className="space-y-3 rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
                {/* Mode Toggle + Aspect Ratio + 1-Click Corrective Actions */}
                <div className="flex flex-wrap items-center justify-between gap-2">
                  <div className="inline-flex rounded-lg border border-[#D6E6F7] bg-[#F1F6FC] p-0.5">
                    <button
                      type="button"
                      onClick={() => setActiveMode('line_wave')}
                      className={`rounded-md px-3 py-1 text-xs font-bold ${
                        activeMode === 'line_wave'
                          ? 'bg-[#2563EB] text-white'
                          : 'text-[#475569]'
                      }`}
                    >
                      Task 1: Line Wave
                    </button>
                    <button
                      type="button"
                      onClick={() => setActiveMode('circle_wave')}
                      className={`rounded-md px-3 py-1 text-xs font-bold ${
                        activeMode === 'circle_wave'
                          ? 'bg-[#2563EB] text-white'
                          : 'text-[#475569]'
                      }`}
                    >
                      Task 2: Circular Wave
                    </button>
                  </div>

                  <div className="flex flex-wrap items-center gap-1.5">
                    <span className="text-[11px] font-bold text-[#475569]">
                      Aspect Ratio:
                    </span>
                    {[
                      { label: '4:3 Sim', val: 4 / 3 },
                      { label: '16:9 USB', val: 16 / 9 },
                    ].map((ar) => (
                      <button
                        key={ar.label}
                        type="button"
                        onClick={() =>
                          updateFormationParams({ cameraAspectRatio: ar.val })
                        }
                        className={`rounded border px-2 py-0.5 font-mono text-[10px] font-bold ${
                          Math.abs(
                            (params.cameraAspectRatio ?? 4 / 3) - ar.val
                          ) < 0.05
                            ? 'border-[#0284C7] bg-[#0284C7] text-white'
                            : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569]'
                        }`}
                      >
                        {ar.label}
                      </button>
                    ))}
                  </div>
                </div>

                {/* 1-Click Corrective Fix Buttons */}
                <div className="flex flex-wrap items-center gap-1.5 rounded-lg border border-sky-200 bg-[#F0F7FF] px-2.5 py-1.5 text-[11px]">
                  <span className="flex items-center gap-1 font-extrabold text-[#0284C7]">
                    <Sparkles className="h-3.5 w-3.5" />
                    Quick Fixes:
                  </span>
                  {activeMode === 'circle_wave' ? (
                    <button
                      type="button"
                      onClick={() =>
                        updateFormationParams({
                          circleRadius: algoMetrics.recommended_min_radius_m,
                        })
                      }
                      className="rounded-md border border-[#CBE0F5] bg-white px-2.5 py-1 font-mono text-[10px] font-extrabold text-[#0F172A] hover:bg-sky-100 transition"
                    >
                      Use R_min ({algoMetrics.recommended_min_radius_m.toFixed(2)} m)
                    </button>
                  ) : (
                    <button
                      type="button"
                      onClick={() =>
                        updateFormationParams({
                          lineSpacing: algoMetrics.recommended_min_spacing_m,
                        })
                      }
                      className="rounded-md border border-[#CBE0F5] bg-white px-2.5 py-1 font-mono text-[10px] font-extrabold text-[#0F172A] hover:bg-sky-100 transition"
                    >
                      Use d_min ({algoMetrics.recommended_min_spacing_m.toFixed(2)} m)
                    </button>
                  )}
                  <button
                    type="button"
                    onClick={() =>
                      updateFormationParams({
                        amplitude: algoMetrics.recommended_max_amplitude_m,
                      })
                    }
                    className="rounded-md border border-[#CBE0F5] bg-white px-2.5 py-1 font-mono text-[10px] font-extrabold text-[#0F172A] hover:bg-sky-100 transition"
                  >
                    Use A_max ({algoMetrics.recommended_max_amplitude_m.toFixed(2)} m)
                  </button>
                  <button
                    type="button"
                    onClick={handleFitCrestToFov}
                    className="rounded-md border border-emerald-300 bg-emerald-50 px-2.5 py-1 font-mono text-[10px] font-extrabold text-emerald-800 hover:bg-emerald-100 transition"
                  >
                    Fit Crest to FOV
                  </button>
                </div>

                {/* Parameter Inputs */}
                <div className="grid grid-cols-2 gap-2 sm:grid-cols-3 md:grid-cols-5">
                  {numField(
                    'Drone Count N (1–10)',
                    params.numDrones,
                    (v) =>
                      updateFormationParams({
                        numDrones: Math.max(1, Math.min(10, Math.round(v))),
                      }),
                    1,
                    1,
                    10
                  )}
                  {activeMode === 'circle_wave'
                    ? numField(
                        `Orbit Radius R (min ${algoMetrics.recommended_min_radius_m.toFixed(2)}m)`,
                        params.circleRadius,
                        (v) =>
                          updateFormationParams({
                            circleRadius: Math.max(0.2, v),
                          }),
                        0.05,
                        0.2,
                        3.0
                      )
                    : numField(
                        `Line Spacing d (min ${algoMetrics.recommended_min_spacing_m.toFixed(2)}m)`,
                        params.lineSpacing,
                        (v) =>
                          updateFormationParams({
                            lineSpacing: Math.max(0.2, v),
                          }),
                        0.05,
                        0.2,
                        2.5
                      )}
                  {activeMode === 'circle_wave' ? (
                    numField(
                      'Orbit Period T_rot (s)',
                      params.tRot,
                      (v) => updateFormationParams({ tRot: Math.max(2.0, v) }),
                      0.5,
                      2.0,
                      60
                    )
                  ) : (
                    <label className="flex flex-col gap-0.5">
                      <span className="text-[10px] font-bold text-[#475569]">
                        Line Axis
                      </span>
                      <select
                        value={params.lineAxis}
                        onChange={(e) =>
                          updateFormationParams({
                            lineAxis: e.target.value as 'X' | 'Y',
                          })
                        }
                        className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-1 font-mono text-xs font-semibold text-[#0F172A]"
                      >
                        <option value="X">X-Axis (0°)</option>
                        <option value="Y">Y-Axis (90°)</option>
                      </select>
                    </label>
                  )}
                  {numField(
                    'Base Alt z_base (m)',
                    params.zBase,
                    (v) => updateFormationParams({ zBase: v }),
                    0.05,
                    0.3,
                    2.6
                  )}
                  {numField(
                    `Wave Amp A (max ${algoMetrics.recommended_max_amplitude_m.toFixed(2)}m)`,
                    params.amplitude,
                    (v) => updateFormationParams({ amplitude: Math.max(0, v) }),
                    0.02,
                    0,
                    1.2
                  )}
                  {numField(
                    'Wave Period T_wave (s)',
                    params.tWave,
                    (v) => updateFormationParams({ tWave: Math.max(1.0, v) }),
                    0.5,
                    1.0,
                    30
                  )}
                  {numField(
                    'Safe Dist d_safe (m)',
                    params.dSafe,
                    (v) => updateFormationParams({ dSafe: Math.max(0.15, v) }),
                    0.05,
                    0.15,
                    1.5
                  )}
                  {numField(
                    'Ceiling Cam Z (m)',
                    params.ceilingHeight,
                    (v) =>
                      updateFormationParams({
                        ceilingHeight: Math.max(1.5, v),
                      }),
                    0.05,
                    1.5,
                    6.0
                  )}
                  {numField(
                    'Camera HFOV (deg)',
                    params.cameraHfovDeg,
                    (v) =>
                      updateFormationParams({
                        cameraHfovDeg: Math.max(40, Math.min(120, v)),
                      }),
                    1,
                    40,
                    120
                  )}
                </div>

                {/* Coordinated Isotropic 1:1 Meter-to-Pixel Top-Down (X-Y) & Side-Elevation (X-Z) Diagrams */}
                <div className="grid grid-cols-1 gap-3 md:grid-cols-2">
                  {/* Diagram 1: Isotropic Top-Down (X-Y) */}
                  <div className="flex flex-col items-center rounded-xl border border-[#E2EDF8] bg-[#F6FBFF] p-2.5">
                    <div className="mb-1 flex w-full items-center justify-between font-mono text-[10px] font-bold text-[#0F172A]">
                      <span>Top-Down (X-Y) · 1:1 Isotropic</span>
                      <span className="text-[#0284C7]">
                        Crest ±{algoMetrics.fov_half_x_m.toFixed(2)}×
                        {algoMetrics.fov_half_y_m.toFixed(2)}m
                      </span>
                    </div>
                    <svg
                      viewBox={`0 0 ${plotW} ${plotH}`}
                      className="h-44 w-full"
                      aria-label="Isotropic top-down X-Y FOV and geofence preview"
                    >
                      {/* Geofence */}
                      <rect
                        x={cxXY - gfHalfPxX}
                        y={cyXY - gfHalfPxY}
                        width={gfHalfPxX * 2}
                        height={gfHalfPxY * 2}
                        fill="#EFF6FF"
                        stroke="#94A3B8"
                        strokeDasharray="4 3"
                        strokeWidth="1.5"
                      />
                      {/* Rectangular Camera FOV at Wave Crest */}
                      <rect
                        x={cxXY - fovHalfPxX}
                        y={cyXY - fovHalfPxY}
                        width={fovHalfPxX * 2}
                        height={fovHalfPxY * 2}
                        fill="#E0F2FE"
                        fillOpacity={0.6}
                        stroke={
                          algo.checks.camera_frustum.status === 'CRITICAL'
                            ? '#E11D48'
                            : '#0284C7'
                        }
                        strokeWidth="2"
                      />
                      {/* True-Scale Formation */}
                      {activeMode === 'circle_wave' ? (
                        <circle
                          cx={cxXY}
                          cy={cyXY}
                          r={Math.max(2, params.circleRadius * pxPerMeterXY)}
                          fill="none"
                          stroke="#2563EB"
                          strokeWidth="2.5"
                        />
                      ) : (
                        <line
                          x1={
                            params.lineAxis === 'X'
                              ? cxXY - formationHalfSpan * pxPerMeterXY
                              : cxXY
                          }
                          y1={
                            params.lineAxis === 'Y'
                              ? cyXY - formationHalfSpan * pxPerMeterXY
                              : cyXY
                          }
                          x2={
                            params.lineAxis === 'X'
                              ? cxXY + formationHalfSpan * pxPerMeterXY
                              : cxXY
                          }
                          y2={
                            params.lineAxis === 'Y'
                              ? cyXY + formationHalfSpan * pxPerMeterXY
                              : cyXY
                          }
                          stroke="#2563EB"
                          strokeWidth="3"
                        />
                      )}
                      <circle cx={cxXY} cy={cyXY} r="3" fill="#0F172A" />
                    </svg>
                    <div className="mt-1 flex flex-wrap justify-center gap-1 font-mono text-[9px] text-[#475569]">
                      {algoMetrics.degraded_formations.map((df) => (
                        <span
                          key={df.n_active}
                          className={`rounded border px-1.5 py-0.2 font-bold ${
                            df.safe
                              ? 'border-emerald-200 bg-emerald-50 text-emerald-800'
                              : 'border-rose-300 bg-rose-50 text-[#E11D48]'
                          }`}
                        >
                          N={df.n_active}:{' '}
                          {df.min_sep_m !== null
                            ? `${df.min_sep_m.toFixed(2)}m`
                            : 'Solo'}
                        </span>
                      ))}
                    </div>
                  </div>

                  {/* Diagram 2: Isotropic Side-Elevation (X-Z) */}
                  <div className="flex flex-col items-center rounded-xl border border-[#E2EDF8] bg-[#F6FBFF] p-2.5">
                    <div className="mb-1 flex w-full items-center justify-between font-mono text-[10px] font-bold text-[#0F172A]">
                      <span>Side-Elevation (X-Z) · 1:1 Isotropic</span>
                      <span className="text-[#0284C7]">
                        Z [{zMin.toFixed(2)}, {zMax.toFixed(2)}]m
                      </span>
                    </div>
                    <svg
                      viewBox={`0 0 ${plotW} ${plotH}`}
                      className="h-44 w-full"
                      aria-label="Isotropic side-elevation X-Z wave envelope and camera frustum"
                    >
                      {/* Camera Frustum Cone from Ceiling */}
                      <polygon
                        points={`${cxXZ},${zToY(params.ceilingHeight)} ${cxXZ - floorFootprintHalfX * pxPerMeterXZ},${floorY_XZ} ${cxXZ + floorFootprintHalfX * pxPerMeterXZ},${floorY_XZ}`}
                        fill="#E0F2FE"
                        fillOpacity={0.5}
                        stroke="#0284C7"
                        strokeWidth="1.2"
                        strokeDasharray="3 3"
                      />
                      {/* Shaded Wave Band [z_base - A, z_base + A] */}
                      <rect
                        x={cxXZ - formationHalfSpan * pxPerMeterXZ}
                        y={zToY(zMax)}
                        width={Math.max(8, formationHalfSpan * 2 * pxPerMeterXZ)}
                        height={Math.max(2, (zMax - zMin) * pxPerMeterXZ)}
                        fill="#2563EB"
                        fillOpacity={0.18}
                        stroke="#2563EB"
                        strokeWidth="1.5"
                      />
                      {/* z_base centerline */}
                      <line
                        x1={16}
                        y1={zToY(params.zBase)}
                        x2={plotW - 16}
                        y2={zToY(params.zBase)}
                        stroke="#2563EB"
                        strokeWidth="1"
                        strokeDasharray="3 3"
                      />
                      {/* minFloorZ guard */}
                      <line
                        x1={16}
                        y1={zToY(params.minFloorZ)}
                        x2={plotW - 16}
                        y2={zToY(params.minFloorZ)}
                        stroke="#D97706"
                        strokeWidth="1.2"
                        strokeDasharray="4 3"
                      />
                      {/* geofenceMaxZ cap */}
                      <line
                        x1={16}
                        y1={zToY(params.geofenceMaxZ)}
                        x2={plotW - 16}
                        y2={zToY(params.geofenceMaxZ)}
                        stroke="#E11D48"
                        strokeWidth="1.2"
                        strokeDasharray="4 3"
                      />
                      {/* z = 0 floor */}
                      <line
                        x1={10}
                        y1={floorY_XZ}
                        x2={plotW - 10}
                        y2={floorY_XZ}
                        stroke="#475569"
                        strokeWidth="2"
                      />
                      {/* Overhead Camera Marker */}
                      <circle
                        cx={cxXZ}
                        cy={zToY(params.ceilingHeight)}
                        r="4"
                        fill="#0284C7"
                      />
                      <text
                        x={cxXZ + 7}
                        y={zToY(params.ceilingHeight) + 3}
                        fontSize="8"
                        fontWeight="800"
                        fill="#0F172A"
                      >
                        CAM ({params.ceilingHeight.toFixed(2)}m)
                      </text>
                      <text
                        x={16}
                        y={zToY(params.geofenceMaxZ) - 3}
                        fontSize="7.5"
                        fontWeight="700"
                        fill="#E11D48"
                      >
                        MaxZ {params.geofenceMaxZ.toFixed(2)}m
                      </text>
                      <text
                        x={16}
                        y={zToY(params.minFloorZ) - 3}
                        fontSize="7.5"
                        fontWeight="700"
                        fill="#D97706"
                      >
                        FloorGuard {params.minFloorZ.toFixed(2)}m
                      </text>
                    </svg>
                    <div className="mt-1 font-mono text-[9px] text-[#475569]">
                      HFOV {algoMetrics.hfov_deg.toFixed(0)}° / VFOV{' '}
                      {algoMetrics.vfov_deg.toFixed(1)}° (AR{' '}
                      {formatAspectLabel(algoMetrics.aspect_ratio)})
                    </div>
                  </div>
                </div>

                {/* 6 Quantitative Algo Check Cards */}
                <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
                  {(
                    [
                      ['1. Separation (N -> N-1 -> 2)', algo.checks.separation],
                      [
                        '2. Vertical Envelope [z_min, z_max]',
                        algo.checks.vertical_envelope,
                      ],
                      [
                        '3. 2D Crest Camera Frustum (HFOV+VFOV)',
                        algo.checks.camera_frustum,
                      ],
                      [
                        '4. Arena Geofence Clearance',
                        algo.checks.arena_geofence,
                      ],
                      [
                        '5. Kinematics & Tag Bank Angle',
                        algo.checks.kinematics_bank,
                      ],
                      [
                        '6. Takeoff-to-Slot Alignment',
                        algo.checks.slot_alignment,
                      ],
                    ] as [string, ValidatorCheckItem][]
                  ).map(([title, item]) => {
                    const st = checkChipStyle(item.status);
                    const imp = item.importance ?? 'REQUIRED';
                    return (
                      <div
                        key={title}
                        className={`rounded-xl border p-2.5 text-[11px] ${st.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1 font-extrabold">
                          <div className="flex items-center gap-1.5">
                            {st.icon}
                            <span>{title}</span>
                            <span className="rounded bg-white/80 px-1 text-[8px] font-extrabold text-[#475569]">
                              {imp === 'REQUIRED' ? 'REQ' : 'OPT'}
                            </span>
                          </div>
                          <span className="rounded bg-white/85 px-1.5 py-0.2 font-mono tabular-nums text-[10px]">
                            {String(item.value ?? '--')} {item.unit}
                          </span>
                        </div>
                        <p className="mt-1 text-[10px] leading-snug opacity-90">
                          {item.reason}
                        </p>
                        {item.possible_cause && (
                          <div className="mt-1.5 rounded border border-amber-200 bg-white/80 px-2 py-1 text-[10px] text-[#334155]">
                            <strong>Possible Cause:</strong>{' '}
                            {item.possible_cause}
                          </div>
                        )}
                        {item.action && item.action !== 'None' && (
                          <div className="mt-1 text-[10px] font-bold text-[#0284C7]">
                            Fix: {item.action}
                          </div>
                        )}
                      </div>
                    );
                  })}
                </div>

                {/* Footer inside Algo Tab: Copy ROS Launch + Apply to Fleet */}
                <div className="flex flex-wrap items-center justify-between gap-2 border-t border-[#E2EDF8] pt-2.5">
                  <button
                    type="button"
                    onClick={() => void handleCopyLaunch()}
                    className="flex items-center gap-1.5 rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-3 py-1.5 text-xs font-bold text-[#0F172A] hover:bg-[#EFF6FF]"
                  >
                    {copied ? (
                      <Check className="h-3.5 w-3.5 text-emerald-600" />
                    ) : (
                      <ClipboardCopy className="h-3.5 w-3.5 text-[#0284C7]" />
                    )}
                    <span>
                      {copied
                        ? 'Copied ROS 2 Command!'
                        : 'Copy ROS 2 Launch Command'}
                    </span>
                  </button>

                  <button
                    type="button"
                    onClick={applyParamsToMockSim}
                    className="flex items-center gap-1.5 rounded-lg bg-[#0284C7] px-3.5 py-1.5 text-xs font-extrabold text-white hover:bg-[#0369A1]"
                  >
                    <Play className="h-3.5 w-3.5" />
                    <span>Apply N={params.numDrones} &amp; Params to Fleet</span>
                  </button>
                </div>
              </div>
            )}
          </div>

          {/* RIGHT COLUMN: Embedded Camera Preview + Tag Verification + Clickable Warnings Feed */}
          <div className="flex flex-col gap-3 lg:col-span-4">
            {/* Embedded Live Camera & Placement Preview */}
            <div
              data-tour="preflight-camera-preview"
              className="rounded-xl border border-[#D6E6F7] bg-white p-3 shadow-2xs"
            >
              <div className="mb-2 flex flex-wrap items-center justify-between gap-1.5">
                <div className="flex items-center gap-1.5">
                  <Camera className="h-4 w-4 text-[#0284C7]" />
                  <h3 className="text-xs font-extrabold text-[#0F172A]">
                    Live Overhead Camera &amp; Placement
                  </h3>
                </div>
                <div className="flex items-center gap-1 font-mono tabular-nums text-[9px] font-bold">
                  <span className="rounded border border-[#D6E6F7] bg-[#F1F6FC] px-1.5 py-0.5 text-[#0F172A]">
                    {sourceMode === 'mock'
                      ? `${cameraFps} FPS`
                      : `${String(snapshot.camera_checks.stream_fps_age.value ?? 'N/A')} FPS`}
                  </span>
                  <span
                    className={`rounded border px-1.5 py-0.5 ${
                      snapshot.camera_checks.origin_lock.status === 'NOMINAL'
                        ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                        : 'border-rose-200 bg-rose-50 text-[#E11D48]'
                    }`}
                  >
                    Origin:{' '}
                    {snapshot.camera_checks.origin_lock.status === 'NOMINAL'
                      ? 'LOCKED'
                      : 'UNLOCKED'}
                  </span>
                  <span className="rounded border border-[#D6E6F7] bg-[#F8FBFF] px-1.5 py-0.5 text-[#0284C7]">
                    Tags: {lockedTagCount}/{activeIds.length}
                  </span>
                  <button
                    type="button"
                    onClick={() => setPreview80Fov((v) => !v)}
                    className={`flex items-center gap-0.5 rounded border px-1.5 py-0.5 transition ${
                      preview80Fov
                        ? 'border-emerald-500 bg-emerald-600 text-white'
                        : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569]'
                    }`}
                  >
                    <Scan className="h-2.5 w-2.5" />
                    80%
                  </button>
                </div>
              </div>
              <CameraViewport show80Fov={preview80Fov} scaleMode="fit" />
            </div>

            <TagVerificationCard snapshot={snapshot} />

            {/* Clickable Actionable Warnings Feed */}
            <div className="flex flex-1 flex-col rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
              <div className="flex items-center justify-between border-b border-[#E8F1FB] pb-2">
                <h3 className="text-xs font-extrabold text-[#0F172A]">
                  Actionable Warnings Feed (Click to Inspect)
                </h3>
                <span className="rounded-full bg-[#F1F6FC] px-2 py-0.5 font-mono tabular-nums text-[10px] font-extrabold text-[#0284C7]">
                  {snapshot.warnings.length} Active
                </span>
              </div>

              <div className="mt-2 max-h-60 flex-1 space-y-1.5 overflow-y-auto pr-0.5 text-[11px]">
                {snapshot.warnings.length === 0 ? (
                  <div className="flex flex-col items-center justify-center rounded-xl border border-emerald-200 bg-emerald-50/70 p-4 text-center text-emerald-900">
                    <CheckCircle2 className="h-6 w-6 text-emerald-600" />
                    <div className="mt-1 font-extrabold">
                      All Automated &amp; Operator Checks Passed!
                    </div>
                    <p className="mt-0.5 text-[10px] text-emerald-800">
                      Swarm is cleared for immediate ARM &amp; TAKEOFF without
                      override.
                    </p>
                  </div>
                ) : (
                  snapshot.warnings.map((w, idx) => {
                    const chip = checkChipStyle(w.status);
                    const imp = w.importance ?? 'REQUIRED';
                    return (
                      <button
                        key={`${w.scope}_${w.check_id}_${idx}`}
                        type="button"
                        onClick={() => handleWarningClick(w)}
                        className={`w-full rounded-lg border p-2 text-left transition hover:ring-2 hover:ring-[#0284C7] ${chip.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1 font-mono text-[10px] font-extrabold">
                          <span className="flex items-center gap-1">
                            <span>
                              [{w.status}] {w.scope}.{w.check_id}
                            </span>
                            <span className="rounded bg-white/80 px-1 text-[8px] font-extrabold text-[#475569]">
                              {imp === 'REQUIRED' ? 'REQ' : 'OPT'}
                            </span>
                          </span>
                          <span>
                            {String(w.value ?? '--')}{' '}
                            {w.unit !== 'ack' ? w.unit : ''}
                          </span>
                        </div>
                        <div className="mt-0.5 text-[10px] leading-snug">
                          {w.reason}
                        </div>
                        {w.possible_cause && (
                          <div className="mt-0.5 text-[9.5px] leading-snug opacity-90">
                            <strong>Cause:</strong> {w.possible_cause}
                          </div>
                        )}
                        {w.action !== 'None' && (
                          <div className="mt-0.5 text-[10px] font-bold">
                            Fix: {w.action}
                          </div>
                        )}
                      </button>
                    );
                  })
                )}
              </div>
            </div>
          </div>
        </div>

        {/* Pinned Readiness Gate Footer */}
        <div
          data-tour="preflight-gate-footer"
          className="flex flex-wrap items-center justify-between gap-3 border-t border-[#D6E6F7] bg-white px-4 py-2.5"
        >
          <div className="flex flex-wrap items-center gap-2 font-mono tabular-nums text-[11px]">
            <span
              className={`rounded-lg border px-2.5 py-1 font-extrabold ${
                gateSummary.requiredIssues === 0
                  ? 'border-emerald-200 bg-emerald-50 text-emerald-800'
                  : 'border-rose-200 bg-rose-50 text-[#E11D48]'
              }`}
            >
              Required Gates: {gateSummary.requiredPassed}/
              {gateSummary.requiredTotal}
            </span>
            <span
              className={`rounded-lg border px-2.5 py-1 font-extrabold ${
                gateSummary.optionalIssues === 0
                  ? 'border-emerald-200 bg-emerald-50 text-emerald-800'
                  : 'border-amber-200 bg-amber-50 text-amber-800'
              }`}
            >
              Optional Advisories: {gateSummary.optionalIssues}
            </span>
            <span
              className={`rounded-lg border px-2.5 py-1 font-extrabold ${
                gateSummary.motorsVerified === gateSummary.motorsTotal &&
                gateSummary.motorsTotal > 0
                  ? 'border-emerald-200 bg-emerald-50 text-emerald-800'
                  : 'border-rose-200 bg-rose-50 text-[#E11D48]'
              }`}
            >
              Motors Verified: {gateSummary.motorsVerified}/
              {gateSummary.motorsTotal}
            </span>
            <span
              className={`rounded-lg border px-2.5 py-1 font-extrabold ${
                gateSummary.physicalVerified === gateSummary.physicalTotal
                  ? 'border-emerald-200 bg-emerald-50 text-emerald-800'
                  : 'border-rose-200 bg-rose-50 text-[#E11D48]'
              }`}
            >
              Physical Sign-Offs: {gateSummary.physicalVerified}/
              {gateSummary.physicalTotal}
            </span>
          </div>

          <button
            type="button"
            onClick={() => {
              setPreFlightOpen(false);
              void requestGuardedFlightAction('arm');
            }}
            className={`flex items-center gap-1.5 rounded-xl px-4 py-2 text-xs font-extrabold text-white shadow-sm transition ${
              gateSummary.tone === 'GREEN'
                ? 'bg-emerald-600 ring-2 ring-emerald-200 hover:bg-emerald-700'
                : gateSummary.tone === 'YELLOW'
                  ? 'bg-amber-500 ring-2 ring-amber-200 hover:bg-amber-600'
                  : 'bg-[#0284C7] hover:bg-[#0369A1]'
            }`}
          >
            <Play className="h-3.5 w-3.5" />
            <span>Proceed to Flight / Arm Swarm</span>
          </button>
        </div>
      </div>
    </div>
  );
};
