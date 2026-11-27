import React, { useState } from 'react';
import {
  AlertTriangle,
  Check,
  CheckCircle2,
  ClipboardCopy,
  Play,
  SlidersHorizontal,
  X,
  XCircle,
} from 'lucide-react';
import { buildRosLaunchCommandString } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import type { ValidationSeverity } from '../../types/swarm';

function severityPill(status: ValidationSeverity): {
  bg: string;
  icon: React.ReactNode;
} {
  if (status === 'PASS') {
    return {
      bg: 'border-emerald-200 bg-emerald-50 text-emerald-800',
      icon: <CheckCircle2 className="h-4 w-4 text-emerald-600" />,
    };
  }
  if (status === 'WARN') {
    return {
      bg: 'border-amber-200 bg-amber-50 text-amber-800',
      icon: <AlertTriangle className="h-4 w-4 text-amber-600" />,
    };
  }
  return {
    bg: 'border-rose-300 bg-rose-50 text-rose-900',
    icon: <XCircle className="h-4 w-4 text-[#E11D48]" />,
  };
}

export const PreFlightValidatorModal: React.FC = () => {
  const open = useSwarmStore((s) => s.preFlightOpen);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const params = useSwarmStore((s) => s.formationParams);
  const report = useSwarmStore((s) => s.preFlightReport);

  const setPreFlightOpen = useSwarmStore((s) => s.setPreFlightOpen);
  const setActiveMode = useSwarmStore((s) => s.setActiveMode);
  const updateFormationParams = useSwarmStore((s) => s.updateFormationParams);
  const applyParamsToMockSim = useSwarmStore((s) => s.applyParamsToMockSim);

  const [copied, setCopied] = useState(false);

  if (!open) return null;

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
    <label className="flex flex-col gap-1">
      <span className="text-[11px] font-semibold text-[#475569]">{label}</span>
      <input
        type="number"
        step={step}
        min={min}
        max={max}
        value={value}
        onChange={(e) => {
          const parsed = Number(e.target.value);
          if (Number.isFinite(parsed)) onChange(parsed);
        }}
        className="rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2.5 py-1.5 font-mono tabular-nums text-xs font-semibold text-[#0F172A] focus:border-[#0284C7] focus:bg-white focus:outline-none"
      />
    </label>
  );

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/30 p-4 backdrop-blur-sm"
      role="dialog"
      aria-modal="true"
      aria-label="Interactive Pre-Flight Validation"
    >
      <div className="flex max-h-[90vh] w-full max-w-4xl flex-col overflow-hidden rounded-2xl border border-[#D6E6F7] bg-white shadow-xl">
        {/* Header */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3.5">
          <div className="flex items-center gap-2.5">
            <SlidersHorizontal className="h-5 w-5 text-[#0284C7]" />
            <div>
              <h2 className="text-sm font-bold text-[#0F172A]">
                Interactive Pre-Flight Formation & Hardware Validator
              </h2>
              <p className="text-[11px] text-[#475569]">
                Dry-run mathematical separation, 10 ft camera FOV, geofence, and
                Pluto 1.2 kinematics before arming
              </p>
            </div>
          </div>

          <div className="flex items-center gap-2">
            <span
              className={`rounded-full border px-3 py-1 font-mono text-xs font-extrabold ${
                severityPill(report.overall).bg
              }`}
            >
              OVERALL: {report.overall}
            </span>
            <button
              type="button"
              onClick={() => setPreFlightOpen(false)}
              className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB] hover:text-[#0F172A]"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Body */}
        <div className="grid flex-1 grid-cols-1 gap-4 overflow-y-auto p-5 lg:grid-cols-12">
          {/* Left: Editable Parameters (Active Mode Only) */}
          <div className="space-y-3.5 lg:col-span-6">
            {/* Active Swarm Mode Switcher */}
            <div className="flex items-center justify-between rounded-xl border border-[#D6E6F7] bg-[#F1F6FC] p-1">
              <button
                type="button"
                onClick={() => setActiveMode('line_wave')}
                className={`flex-1 rounded-lg py-1.5 text-xs font-bold transition ${
                  activeMode === 'line_wave'
                    ? 'bg-[#2563EB] text-white shadow-sm'
                    : 'text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                Task 1: Line Wave
              </button>
              <button
                type="button"
                onClick={() => setActiveMode('circle_wave')}
                className={`flex-1 rounded-lg py-1.5 text-xs font-bold transition ${
                  activeMode === 'circle_wave'
                    ? 'bg-[#2563EB] text-white shadow-sm'
                    : 'text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                Task 2: Circular Wave
              </button>
            </div>

            {/* Fleet Size Quick Selector (N = 4..10) */}
            <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
              <div className="mb-1.5 flex items-center justify-between">
                <span className="text-xs font-bold text-[#0F172A]">
                  Swarm Drone Count N (1–10)
                </span>
                <div className="flex gap-1">
                  {[4, 6, 8, 10].map((presetN) => (
                    <button
                      key={presetN}
                      type="button"
                      onClick={() =>
                        updateFormationParams({ numDrones: presetN })
                      }
                      className={`rounded px-2 py-0.5 font-mono text-[11px] font-bold ${
                        params.numDrones === presetN
                          ? 'bg-[#0284C7] text-white'
                          : 'bg-white border border-[#D6E6F7] text-[#475569]'
                      }`}
                    >
                      N={presetN}
                    </button>
                  ))}
                </div>
              </div>
              <input
                type="range"
                min={1}
                max={10}
                step={1}
                value={params.numDrones}
                onChange={(e) =>
                  updateFormationParams({ numDrones: Number(e.target.value) })
                }
                className="w-full accent-[#0284C7]"
              />
              <div className="mt-0.5 flex justify-between font-mono text-[11px] text-[#475569]">
                <span>Selected: N = {params.numDrones} drones</span>
                <span>
                  {params.numDrones <= 4 ? 'Detailed Cards UI' : 'Compact Table UI'}
                </span>
              </div>
            </div>

            {/* Shared Vertical Wave & Arena Parameters */}
            <div className="grid grid-cols-2 gap-2.5">
              {numField(
                'Base Altitude z_base (m)',
                params.zBase,
                (v) => updateFormationParams({ zBase: v }),
                0.05,
                0.2,
                2.8
              )}
              {numField(
                'Wave Amplitude A (m)',
                params.amplitude,
                (v) => updateFormationParams({ amplitude: v }),
                0.02,
                0,
                1.2
              )}
              {numField(
                'Wave Period T_wave (s)',
                params.tWave,
                (v) => updateFormationParams({ tWave: Math.max(0.5, v) }),
                0.5,
                0.5,
                30
              )}
              {numField(
                'Safe Separation d_safe (m)',
                params.dSafe,
                (v) => updateFormationParams({ dSafe: Math.max(0.1, v) }),
                0.05,
                0.15,
                2.0
              )}
              {numField(
                'Camera Ceiling Height (m)',
                params.ceilingHeight,
                (v) => updateFormationParams({ ceilingHeight: Math.max(1.0, v) }),
                0.05,
                1.5,
                6.0
              )}
              {numField(
                'Camera HFOV (deg)',
                params.cameraHfovDeg,
                (v) =>
                  updateFormationParams({
                    cameraHfovDeg: Math.max(40, Math.min(110, v)),
                  }),
                1,
                40,
                110
              )}
              {numField(
                'Geofence Half-Span X/Y (m)',
                params.geofenceHalfX,
                (v) =>
                  updateFormationParams({
                    geofenceHalfX: Math.max(0.5, v),
                    geofenceHalfY: Math.max(0.5, v),
                  }),
                0.1,
                0.5,
                6.0
              )}
              {numField(
                'Geofence Max Altitude (m)',
                params.geofenceMaxZ,
                (v) => updateFormationParams({ geofenceMaxZ: Math.max(0.8, v) }),
                0.1,
                0.8,
                5.0
              )}
            </div>

            {/* Mode-Specific Parameter Box */}
            {activeMode === 'line_wave' ? (
              <div className="rounded-xl border border-sky-200 bg-sky-50/60 p-3">
                <div className="mb-2 text-xs font-bold text-sky-900">
                  Task 1 — Line Formation Specifics
                </div>
                <div className="grid grid-cols-2 gap-2.5">
                  {numField(
                    'Inter-Drone Spacing Δs (m)',
                    params.lineSpacing,
                    (v) =>
                      updateFormationParams({ lineSpacing: Math.max(0.15, v) }),
                    0.05,
                    0.15,
                    2.5
                  )}
                  <label className="flex flex-col gap-1">
                    <span className="text-[11px] font-semibold text-[#475569]">
                      Line Alignment Axis
                    </span>
                    <select
                      value={params.lineAxis}
                      onChange={(e) =>
                        updateFormationParams({
                          lineAxis: e.target.value as 'Y' | 'X',
                        })
                      }
                      className="rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 font-mono text-xs font-semibold text-[#0F172A]"
                    >
                      <option value="Y">Y-Axis Collinear</option>
                      <option value="X">X-Axis Collinear</option>
                    </select>
                  </label>
                </div>
              </div>
            ) : (
              <div className="rounded-xl border border-sky-200 bg-sky-50/60 p-3">
                <div className="mb-2 flex items-center justify-between">
                  <span className="text-xs font-bold text-sky-900">
                    Task 2 — Circular Orbit Specifics
                  </span>
                  <button
                    type="button"
                    onClick={() =>
                      updateFormationParams({
                        circleRadius: report.recommendedMinRadiusM,
                      })
                    }
                    className="rounded border border-sky-300 bg-white px-2 py-0.5 font-mono text-[10px] font-bold text-[#0284C7] hover:bg-sky-50"
                  >
                    Use R_min({params.numDrones}) ={' '}
                    {report.recommendedMinRadiusM.toFixed(2)}m
                  </button>
                </div>
                <div className="grid grid-cols-2 gap-2.5">
                  {numField(
                    'Orbit Radius R (m)',
                    params.circleRadius,
                    (v) =>
                      updateFormationParams({
                        circleRadius: Math.max(0.2, v),
                      }),
                    0.05,
                    0.2,
                    3.0
                  )}
                  {numField(
                    'Orbital Period T_rot (s)',
                    params.tRot,
                    (v) => updateFormationParams({ tRot: Math.max(2.0, v) }),
                    0.5,
                    2.0,
                    60
                  )}
                </div>
              </div>
            )}
          </div>

          {/* Right: 5 Automated Dry-Run Assertions */}
          <div className="space-y-2.5 lg:col-span-6">
            <div className="text-xs font-bold uppercase tracking-wider text-[#475569]">
              Automated Dry-Run Assertions
            </div>
            {report.assertions.map((item) => {
              const badge = severityPill(item.status);
              return (
                <div
                  key={item.key}
                  className={`rounded-xl border p-3 ${badge.bg}`}
                >
                  <div className="flex items-center justify-between gap-2">
                    <div className="flex items-center gap-2 font-bold text-xs">
                      {badge.icon}
                      <span>{item.title}</span>
                    </div>
                    <span className="rounded bg-white/80 px-2 py-0.5 font-mono tabular-nums text-[11px] font-extrabold">
                      {item.status}
                    </span>
                  </div>
                  <div className="mt-1.5 flex flex-wrap items-center justify-between gap-2 font-mono tabular-nums text-[11px]">
                    <span>Measured: {item.measuredValue}</span>
                    <span className="opacity-80">Bound: {item.limitText}</span>
                  </div>
                  <p className="mt-1 text-[11px] opacity-90">{item.detail}</p>
                </div>
              );
            })}
          </div>
        </div>

        {/* Footer Actions */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-t border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3">
          <button
            type="button"
            onClick={() => void handleCopyLaunch()}
            className="flex items-center gap-1.5 rounded-lg border border-[#D6E6F7] bg-white px-3.5 py-2 text-xs font-semibold text-[#0F172A] hover:bg-[#F1F6FC]"
          >
            {copied ? (
              <Check className="h-4 w-4 text-emerald-600" />
            ) : (
              <ClipboardCopy className="h-4 w-4 text-[#0284C7]" />
            )}
            <span>{copied ? 'Copied ROS Launch Command!' : 'Copy ROS Launch Args'}</span>
          </button>

          <div className="flex items-center gap-2">
            <button
              type="button"
              onClick={() => {
                applyParamsToMockSim();
                setPreFlightOpen(false);
              }}
              className="flex items-center gap-1.5 rounded-lg bg-[#0284C7] px-4 py-2 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1]"
            >
              <Play className="h-3.5 w-3.5" />
              <span>Apply to Mock Sim & Fleet (N={params.numDrones})</span>
            </button>
          </div>
        </div>
      </div>
    </div>
  );
};
