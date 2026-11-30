import React, { useState } from 'react';
import {
  AlertTriangle,
  Check,
  CheckCircle2,
  ClipboardCopy,
  Cpu,
  Download,
  Eye,
  Lock,
  Play,
  RotateCcw,
  ShieldCheck,
  SlidersHorizontal,
  Wrench,
  X,
  XCircle,
} from 'lucide-react';
import { MOCK_SCENARIO_OPTIONS } from '../../config/validatorConfig';
import { buildRosLaunchCommandString } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import type { ProfileId } from '../../types/swarm';
import type {
  CheckStatus,
  MockValidatorScenario,
  SwarmVerdict,
  ValidatorCheckItem,
} from '../../types/validator';
import { MotorTestWorkbench } from './MotorTestWorkbench';
import { PipelineHealthStrip } from './PipelineHealthStrip';
import { TagVerificationCard } from './TagVerificationCard';

type WorkspaceTab = 'sensors' | 'motors' | 'algo';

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
};

export const PreFlightValidatorModal: React.FC = () => {
  const open = useSwarmStore((s) => s.preFlightOpen);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const profileId = useSwarmStore((s) => s.topicConfig.profileId);
  const params = useSwarmStore((s) => s.formationParams);
  const snapshot = useSwarmStore((s) => s.preflightSnapshot);
  const mockScenario = useSwarmStore((s) => s.mockValidatorScenario);

  const setPreFlightOpen = useSwarmStore((s) => s.setPreFlightOpen);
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

  const [tab, setTab] = useState<WorkspaceTab>('sensors');
  const [expandedRowNs, setExpandedRowNs] = useState<string | null>(null);
  const [copied, setCopied] = useState(false);

  if (!open) return null;

  const vMeta = verdictHeaderStyle(snapshot.swarm_verdict);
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

  // Compact 2D Top-Down SVG coordinates (scale 1m -> 44px inside 220x160 viewport)
  const svgScale = 36;
  const gfW = Math.min(100, params.geofenceHalfX * svgScale);
  const gfH = Math.min(72, params.geofenceHalfY * svgScale);
  const fovW = Math.min(105, algoMetrics.fov_half_x_m * svgScale);
  const fovH = Math.min(75, algoMetrics.fov_half_y_m * svgScale);

  return (
    <div
      className="fixed inset-0 z-40 flex items-center justify-center bg-slate-900/35 p-3 backdrop-blur-xs"
      role="dialog"
      aria-modal="true"
      aria-label="Pre-Flight Hardware, Pipeline & Formation Validator"
    >
      <div className="flex max-h-[93vh] w-full max-w-[1440px] flex-col overflow-hidden rounded-2xl border border-[#D6E6F7] bg-[#F4F9FF] shadow-2xl">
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
                    GROUND LATCHED (IN-FLIGHT)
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

          {/* Right Header Controls: Profile, Mock Scenario, Reset, Export, Close */}
          <div className="flex flex-wrap items-center gap-1.5">
            {/* Profile Selector */}
            <select
              aria-label="Validator Hardware Profile"
              value={profileId === 'custom' ? 'sim_circular_x3' : profileId}
              onChange={(e) =>
                selectProfilePreset(
                  e.target.value as Exclude<ProfileId, 'custom'>
                )
              }
              className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
            >
              <option value="sim_circular_x3">Profile: Sim Gazebo X3 (4:3)</option>
              <option value="hardware_pluto">Profile: Hardware Pluto 1.2 (16:9)</option>
              <option value="sim_aruco_line">Profile: Sim Overhead ArUco</option>
            </select>

            {/* Mock Scenario Picker (visible in Mock Mode) */}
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
        <PipelineHealthStrip pipeline={snapshot.pipeline_health} />

        {/* Main 2-Column Workspace (~66% Left Tabbed | ~34% Right Pinned) */}
        <div className="grid flex-1 grid-cols-1 gap-3 overflow-y-auto p-3.5 lg:grid-cols-12">
          {/* LEFT COLUMN: Tabbed Sensors / Motor Workbench / Algo Dry-Run */}
          <div className="flex flex-col gap-3 lg:col-span-8">
            {/* Workspace Tab Switcher */}
            <div className="inline-flex rounded-xl border border-[#D6E6F7] bg-white p-1 shadow-2xs">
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
                <span>2. Motor Test Workbench (M5–M8)</span>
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
                    return (
                      <div
                        key={card.title}
                        className={`rounded-xl border p-2.5 ${st.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1.5">
                          <div className="flex items-center gap-1.5 text-xs font-extrabold">
                            {st.icon}
                            <span>{card.title}</span>
                          </div>
                          <span className="rounded bg-white/85 px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-extrabold">
                            {String(card.item.value ?? 'N/A')} {card.item.unit}
                          </span>
                        </div>
                        <p className="mt-1 text-[10px] leading-snug opacity-90">
                          {card.item.reason}
                        </p>
                      </div>
                    );
                  })}
                </div>

                {/* Per-Drone Fleet Cards (N <= 4) OR Compact Expandable Table (N = 5..10) */}
                {!useCompactTable ? (
                  <div className="grid grid-cols-1 gap-2.5 md:grid-cols-2">
                    {droneEntries.map((d) => (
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
                        <div className="flex items-center justify-between border-b border-[#E8F1FB] pb-2">
                          <div className="flex items-center gap-2">
                            <span className="font-mono text-xs font-extrabold text-[#0F172A]">
                              {d.drone_id}
                            </span>
                            {d.evicted && (
                              <span className="rounded bg-slate-200 px-1.5 py-0.2 font-mono text-[9px] font-bold text-slate-700">
                                EVICTED (MASKED)
                              </span>
                            )}
                            {d.yaw_offset_deg !== null && (
                              <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-semibold text-[#0284C7]">
                                ψ_off: {d.yaw_offset_deg >= 0 ? '+' : ''}
                                {d.yaw_offset_deg.toFixed(1)}°
                              </span>
                            )}
                          </div>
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

                        <div className="mt-2 grid grid-cols-2 gap-1.5">
                          {(
                            Object.entries(d.checks) as [
                              string,
                              ValidatorCheckItem,
                            ][]
                          ).map(([ckey, cval]) => {
                            const chip = checkChipStyle(cval.status);
                            return (
                              <div
                                key={ckey}
                                className={`rounded-lg border px-2 py-1.5 text-[10px] ${chip.cls}`}
                                title={cval.reason}
                              >
                                <div className="flex items-center justify-between gap-1 font-bold">
                                  <span className="truncate">
                                    {CHECK_LABELS[ckey] ?? ckey}
                                  </span>
                                  <span className="font-mono tabular-nums">
                                    {String(cval.value ?? '--')}{' '}
                                    {cval.unit !== 'fov' ? cval.unit : ''}
                                  </span>
                                </div>
                                {cval.status !== 'NOMINAL' &&
                                  cval.status !== 'N/A' && (
                                    <div className="mt-0.5 truncate text-[9px] font-semibold">
                                      {cval.action !== 'None'
                                        ? cval.action
                                        : cval.reason}
                                    </div>
                                  )}
                              </div>
                            );
                          })}
                        </div>
                      </div>
                    ))}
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
                                    <div className="grid grid-cols-2 gap-2 sm:grid-cols-4">
                                      {(
                                        Object.entries(d.checks) as [
                                          string,
                                          ValidatorCheckItem,
                                        ][]
                                      ).map(([ckey, cval]) => (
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
                                      ))}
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

            {/* TAB 2: PRIMUS V5 MOTOR TEST WORKBENCH */}
            {tab === 'motors' && (
              <div className="rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
                <MotorTestWorkbench snapshot={snapshot} />
              </div>
            )}

            {/* TAB 3: UPGRADED ALGO & 2D RECTANGULAR FOV DRY-RUN */}
            {tab === 'algo' && (
              <div className="space-y-3 rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
                {/* Mode Toggle + Quick Fleet Presets */}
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

                  <div className="flex items-center gap-1.5">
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

                {/* Parameter Grid + 2D Rectangular Frustum Preview */}
                <div className="grid grid-cols-1 gap-3 md:grid-cols-12">
                  <div className="grid grid-cols-2 gap-2 sm:grid-cols-3 md:col-span-7">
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

                  {/* Compact 2D Rectangular Crest FOV vs Geofence SVG Preview */}
                  <div className="flex flex-col items-center justify-center rounded-xl border border-[#E2EDF8] bg-[#F6FBFF] p-2.5 md:col-span-5">
                    <div className="mb-1 font-mono text-[10px] font-bold text-[#0F172A]">
                      2D Crest FOV (±{algoMetrics.fov_half_x_m.toFixed(2)}×
                      {algoMetrics.fov_half_y_m.toFixed(2)}m, VFOV{' '}
                      {algoMetrics.vfov_deg.toFixed(1)}°)
                    </div>
                    <svg viewBox="0 0 230 165" className="h-36 w-full">
                      {/* Geofence Box */}
                      <rect
                        x={115 - gfW}
                        y={82 - gfH}
                        width={gfW * 2}
                        height={gfH * 2}
                        fill="#EFF6FF"
                        stroke="#94A3B8"
                        strokeDasharray="4 3"
                        strokeWidth="1.5"
                      />
                      {/* 2D Rectangular Camera FOV at Wave Crest */}
                      <rect
                        x={115 - fovW}
                        y={82 - fovH}
                        width={fovW * 2}
                        height={fovH * 2}
                        fill="#E0F2FE"
                        fillOpacity={0.55}
                        stroke={
                          algo.checks.camera_frustum.status === 'CRITICAL'
                            ? '#E11D48'
                            : '#0284C7'
                        }
                        strokeWidth="2"
                      />
                      {/* Formation Footprint */}
                      {activeMode === 'circle_wave' ? (
                        <circle
                          cx={115}
                          cy={82}
                          r={Math.min(105, params.circleRadius * svgScale)}
                          fill="none"
                          stroke="#2563EB"
                          strokeWidth="2.5"
                        />
                      ) : (
                        <line
                          x1={
                            params.lineAxis === 'X'
                              ? 115 -
                                Math.max(
                                  0,
                                  ((params.numDrones - 1) *
                                    params.lineSpacing *
                                    svgScale) /
                                    2
                                )
                              : 115
                          }
                          y1={
                            params.lineAxis === 'Y'
                              ? 82 -
                                Math.max(
                                  0,
                                  ((params.numDrones - 1) *
                                    params.lineSpacing *
                                    svgScale) /
                                    2
                                )
                              : 82
                          }
                          x2={
                            params.lineAxis === 'X'
                              ? 115 +
                                Math.max(
                                  0,
                                  ((params.numDrones - 1) *
                                    params.lineSpacing *
                                    svgScale) /
                                    2
                                )
                              : 115
                          }
                          y2={
                            params.lineAxis === 'Y'
                              ? 82 +
                                Math.max(
                                  0,
                                  ((params.numDrones - 1) *
                                    params.lineSpacing *
                                    svgScale) /
                                    2
                                )
                              : 82
                          }
                          stroke="#2563EB"
                          strokeWidth="3"
                        />
                      )}
                      <circle cx={115} cy={82} r="3" fill="#0F172A" />
                    </svg>
                    <div className="flex flex-wrap justify-center gap-1 font-mono text-[9px] text-[#475569]">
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
                </div>

                {/* 6 Quantitative Algo Check Cards */}
                <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
                  {(
                    [
                      ['1. Separation (N -> N-1 -> 2)', algo.checks.separation],
                      ['2. Vertical Envelope [z_min, z_max]', algo.checks.vertical_envelope],
                      ['3. 2D Crest Camera Frustum (HFOV+VFOV)', algo.checks.camera_frustum],
                      ['4. Arena Geofence Clearance', algo.checks.arena_geofence],
                      ['5. Kinematics & Tag Bank Angle', algo.checks.kinematics_bank],
                      ['6. Takeoff-to-Slot Alignment', algo.checks.slot_alignment],
                    ] as [string, ValidatorCheckItem][]
                  ).map(([title, item]) => {
                    const st = checkChipStyle(item.status);
                    return (
                      <div
                        key={title}
                        className={`rounded-xl border p-2.5 text-[11px] ${st.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1 font-extrabold">
                          <div className="flex items-center gap-1.5">
                            {st.icon}
                            <span>{title}</span>
                          </div>
                          <span className="rounded bg-white/85 px-1.5 py-0.2 font-mono tabular-nums text-[10px]">
                            {String(item.value ?? '--')} {item.unit}
                          </span>
                        </div>
                        <p className="mt-1 text-[10px] leading-snug opacity-90">
                          {item.reason}
                        </p>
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

          {/* RIGHT COLUMN: Pinned Tag Verification Card + Actionable Warnings Feed */}
          <div className="flex flex-col gap-3 lg:col-span-4">
            <TagVerificationCard snapshot={snapshot} />

            <div className="flex flex-1 flex-col rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs">
              <div className="flex items-center justify-between border-b border-[#E8F1FB] pb-2">
                <h3 className="text-xs font-extrabold text-[#0F172A]">
                  Actionable Warnings Feed
                </h3>
                <span className="rounded-full bg-[#F1F6FC] px-2 py-0.5 font-mono tabular-nums text-[10px] font-extrabold text-[#0284C7]">
                  {snapshot.warnings.length} Active
                </span>
              </div>

              <div className="mt-2 max-h-64 flex-1 space-y-1.5 overflow-y-auto pr-0.5 text-[11px]">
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
                    return (
                      <div
                        key={`${w.scope}_${w.check_id}_${idx}`}
                        className={`rounded-lg border p-2 ${chip.cls}`}
                      >
                        <div className="flex items-center justify-between gap-1 font-mono text-[10px] font-extrabold">
                          <span>
                            [{w.status}] {w.scope}.{w.check_id}
                          </span>
                          <span>
                            {String(w.value ?? '--')}{' '}
                            {w.unit !== 'ack' ? w.unit : ''}
                          </span>
                        </div>
                        <div className="mt-0.5 text-[10px] leading-snug">
                          {w.reason}
                        </div>
                        {w.action !== 'None' && (
                          <div className="mt-0.5 text-[10px] font-bold">
                            Fix: {w.action}
                          </div>
                        )}
                      </div>
                    );
                  })
                )}
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};
