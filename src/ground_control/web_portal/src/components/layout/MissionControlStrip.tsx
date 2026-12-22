import React, { useEffect, useState } from 'react';
import {
  AlertTriangle,
  ArrowDownToLine,
  ArrowUpFromLine,
  Compass,
  Flame,
  Lock,
  PauseCircle,
  Play,
  PlayCircle,
  Power,
  Radar,
  RotateCcw,
  ShieldCheck,
  WifiOff,
} from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';
import type { CommandActionKey } from '../../types/swarm';

export const MissionControlStrip: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const wsConnected = useSwarmStore((s) => s.wsConnected);
  const fsmStage = useSwarmStore((s) => s.fsmStage);
  const hoverFrozen = useSwarmStore((s) => s.hoverFrozen);
  const drones = useSwarmStore((s) => s.drones);
  const commands = useSwarmStore((s) => s.topicConfig.commands);
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);
  const discoveredServices = useSwarmStore((s) => s.discoveredServices);

  const executeCommand = useSwarmStore((s) => s.executeCommand);
  const requestGuardedFlightAction = useSwarmStore(
    (s) => s.requestGuardedFlightAction
  );
  const requestSessionRestart = useSwarmStore((s) => s.requestSessionRestart);
  const transitionActive = useSwarmStore((s) => s.transitionState.active);
  const bypassLocalization = useSwarmStore((s) => s.bypassLocalization);
  const setBypassLocalization = useSwarmStore((s) => s.setBypassLocalization);
  const latchedInFlight = useSwarmStore((s) => s.preflightSnapshot.latched);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const formationParams = useSwarmStore((s) => s.formationParams);
  const dispatchTaskWithParams = useSwarmStore((s) => s.dispatchTaskWithParams);
  const injectMockDriftSpike = useSwarmStore((s) => s.injectMockDriftSpike);
  const injectMockFreezeDrone = useSwarmStore((s) => s.injectMockFreezeDrone);
  const injectMockDropOdom = useSwarmStore((s) => s.injectMockDropOdom);
  const injectMockInstantKill = useSwarmStore((s) => s.injectMockInstantKill);

  const [draftZBase, setDraftZBase] = useState(formationParams.zBase);
  const [draftDeltaX, setDraftDeltaX] = useState(formationParams.deltaX ?? 0.4);
  const [draftDeltaY, setDraftDeltaY] = useState(formationParams.deltaY ?? 0.0);
  const [draftRadius, setDraftRadius] = useState(formationParams.circleRadius);
  const [draftSpacing, setDraftSpacing] = useState(formationParams.lineSpacing);
  const [draftLineInPlace, setDraftLineInPlace] = useState(
    Boolean(formationParams.lineInPlace)
  );
  const [draftAmp, setDraftAmp] = useState(formationParams.amplitude);

  useEffect(() => {
    setDraftZBase(formationParams.zBase);
    setDraftDeltaX(formationParams.deltaX ?? 0.4);
    setDraftDeltaY(formationParams.deltaY ?? 0.0);
    setDraftRadius(formationParams.circleRadius);
    setDraftSpacing(formationParams.lineSpacing);
    setDraftLineInPlace(Boolean(formationParams.lineInPlace));
    setDraftAmp(formationParams.amplitude);
  }, [
    formationParams.zBase,
    formationParams.deltaX,
    formationParams.deltaY,
    formationParams.circleRadius,
    formationParams.lineSpacing,
    formationParams.lineInPlace,
    formationParams.amplitude,
  ]);

  const anyArmed = drones.some((d) => d.armed);

  const isCommandPublishable = (key: CommandActionKey): boolean => {
    if (sourceMode === 'mock') return true;
    if (!wsConnected) return false;
    const binding = commands[key];
    if (binding.transport === 'service') {
      return discoveredServices.some(
        (s) => s.name === binding.targetTemplate && s.callable
      );
    }
    return discoveredTopics.some(
      (t) => t.name === binding.targetTemplate && t.publishable
    );
  };

  const handleArmToggle = () => {
    if (anyArmed) {
      void executeCommand('disarm');
    } else {
      void requestGuardedFlightAction('arm');
    }
  };

  const missionButtons: {
    key: CommandActionKey;
    label: string;
    icon: React.ReactNode;
    recommended: boolean;
  }[] = [
    {
      key: 'takeoff',
      label: 'Takeoff',
      icon: <ArrowUpFromLine className="h-3.5 w-3.5" />,
      recommended: fsmStage === 'WAITING_ODOM' && anyArmed,
    },
    {
      key: 'align',
      label: 'Align',
      icon: <Compass className="h-3.5 w-3.5" />,
      recommended: fsmStage === 'TAKEOFF',
    },
    {
      key: 'start_wave',
      label: 'Start Wave',
      icon: <Play className="h-3.5 w-3.5" />,
      recommended: fsmStage === 'ALIGN',
    },
    {
      key: 'land',
      label: 'Land',
      icon: <ArrowDownToLine className="h-3.5 w-3.5" />,
      recommended: fsmStage === 'WAVE',
    },
  ];

  return (
    <section className="mx-auto max-w-[1920px] px-3.5 pt-2.5">
      <div className="flex flex-wrap items-center justify-between gap-2.5 rounded-xl border border-[#D6E6F7] bg-white px-3.5 py-2 shadow-studio">
        {/* Tier 1 + 2: Guarded Arming + Mission Execution + Soft Safety Hold */}
        <div
          data-tour="mission-controls"
          className="flex flex-wrap items-center gap-2"
        >
          {/* Single-click Global ARM / DISARM */}
          <button
            type="button"
            onClick={handleArmToggle}
            className={`flex items-center gap-1.5 rounded-lg border px-3 py-1.5 text-xs font-bold transition ${
              anyArmed
                ? 'border-emerald-300 bg-emerald-50 text-emerald-800 hover:bg-emerald-100'
                : 'border-[#CBDCEB] bg-[#F1F6FC] text-[#0F172A] hover:bg-[#E4EFFB]'
            }`}
          >
            {anyArmed ? (
              <ShieldCheck className="h-3.5 w-3.5 text-emerald-600" />
            ) : (
              <Power className="h-3.5 w-3.5 text-[#0284C7]" />
            )}
            <span>
              {anyArmed ? 'ARMED — Click to Disarm' : 'ARM SWARM'}
            </span>
          </button>

          <div className="h-5 w-px bg-[#D6E6F7]" />

          {/* Mission Stage Buttons */}
          {missionButtons.map((btn) => {
            const available = isCommandPublishable(btn.key);
            const binding = commands[btn.key];
            return (
              <button
                key={btn.key}
                type="button"
                onClick={() =>
                  btn.key === 'takeoff'
                    ? void requestGuardedFlightAction('takeoff')
                    : void executeCommand(btn.key)
                }
                title={
                  available
                    ? `Dispatch ${binding.label} (${binding.targetTemplate})`
                    : `Endpoint ${binding.targetTemplate} not yet allowlisted/connected`
                }
                className={`flex items-center gap-1.5 rounded-lg border px-3 py-1.5 text-xs font-semibold transition ${
                  btn.recommended
                    ? 'border-[#0284C7] bg-[#0284C7] text-white shadow-sm hover:bg-[#0369A1]'
                    : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#0F172A] hover:bg-[#EBF4FF]'
                }`}
              >
                {btn.icon}
                <span>{btn.label}</span>
                {!available && (
                  <Lock className="h-3 w-3 text-slate-400" />
                )}
              </button>
            );
          })}

          <div className="h-5 w-px bg-[#D6E6F7]" />

          {/* Soft Safety Hold: Hover / Freeze */}
          <button
            type="button"
            disabled={transitionActive}
            onClick={() => void executeCommand('hover_freeze')}
            title="Freeze orbital & wave phase progression safely in-place without mutual downwash"
            className={`flex items-center gap-1.5 rounded-lg border px-3 py-1.5 text-xs font-bold transition disabled:opacity-60 ${
              hoverFrozen
                ? 'border-amber-500 bg-amber-500 text-white shadow-sm'
                : 'border-amber-300 bg-amber-50 text-amber-800 hover:bg-amber-100'
            }`}
          >
            {hoverFrozen ? (
              <PlayCircle className="h-3.5 w-3.5" />
            ) : (
              <PauseCircle className="h-3.5 w-3.5 text-amber-600" />
            )}
            <span>
              {hoverFrozen ? 'Resume Wave (Frozen)' : 'Hover / Freeze'}
            </span>
          </button>

          <div className="h-5 w-px bg-[#D6E6F7]" />

          {/* Clean Stop -> Flush -> Restart Recovery Action */}
          <button
            type="button"
            disabled={transitionActive}
            onClick={requestSessionRestart}
            title="Stop active swarm, flush all buffers & trails, and cleanly restart current session"
            className="flex items-center gap-1.5 rounded-lg border border-rose-200 bg-rose-50/70 px-3 py-1.5 text-xs font-bold text-rose-800 hover:bg-rose-100 disabled:opacity-60 transition"
          >
            <RotateCcw className="h-3.5 w-3.5 text-[#E11D48]" />
            <span>Restart Sim / Reset Session</span>
          </button>

          <div className="h-5 w-px bg-[#D6E6F7]" />

          {/* Bypass Localization (No-Cam Arm) Toggle Switch */}
          <label
            title="Bypass overhead camera & odometry errors in matrix AND allow trajectory_controller to arm in place with IMU only"
            className={`inline-flex cursor-pointer items-center gap-2 rounded-lg border px-2.5 py-1.5 text-xs font-bold transition select-none ${
              bypassLocalization
                ? 'border-amber-400 bg-amber-50 text-amber-900 shadow-2xs'
                : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569] hover:text-[#0F172A]'
            }`}
          >
            <input
              type="checkbox"
              checked={bypassLocalization}
              onChange={(e) => void setBypassLocalization(e.target.checked)}
              className="sr-only"
            />
            <span
              className={`relative inline-flex h-4 w-7 items-center rounded-full transition ${
                bypassLocalization ? 'bg-amber-500' : 'bg-slate-300'
              }`}
            >
              <span
                className={`inline-block h-3 w-3 transform rounded-full bg-white transition ${
                  bypassLocalization ? 'translate-x-3.5' : 'translate-x-0.5'
                }`}
              />
            </span>
            <WifiOff
              className={`h-3.5 w-3.5 ${
                bypassLocalization ? 'text-amber-700' : 'text-slate-400'
              }`}
            />
            <span>
              {bypassLocalization
                ? 'No-Cam Arm: ON (Loc Bypassed)'
                : 'Bypass Localization'}
            </span>
          </label>

          {latchedInFlight && (
            <span
              title="Ground-only tilt/gyro/RC checks are latched during flight; Critical Low Battery & Link remain live!"
              className="inline-flex items-center gap-1 rounded-lg border border-sky-200 bg-sky-50 px-2.5 py-1.5 font-mono text-[10px] font-extrabold text-[#0284C7]"
            >
              <Lock className="h-3 w-3" />
              <span>IN-FLIGHT LATCH (LOW-BAT LIVE)</span>
            </span>
          )}
        </div>

        {/* Tier 3: Mock Mode Self-Healing & Fault Injectors (ONLY visible in Mock Mode) */}
        {sourceMode === 'mock' ? (
          <div
            data-tour="mock-fault-injectors"
            className="flex flex-wrap items-center gap-1.5 rounded-lg border border-amber-200 bg-amber-50/70 px-2.5 py-1"
          >
            <span className="flex items-center gap-1 text-[11px] font-bold uppercase tracking-wider text-amber-800 pr-1">
              <Flame className="h-3.5 w-3.5 text-amber-600" />
              Self-Healing Sim:
            </span>
            <button
              type="button"
              onClick={injectMockFreezeDrone}
              className="flex items-center gap-1 rounded-md border border-amber-400 bg-white px-2.5 py-1 text-[11px] font-bold text-amber-900 hover:bg-amber-100 transition"
              title="Freeze next active drone in-place to trigger 3s Fly-Grace (+0.45m rear-end guard) + 3s Hover-Wait -> Auto-Evict"
            >
              <Radar className="h-3 w-3 text-amber-600" />
              Freeze Drone (3s+3s Auto-Kill)
            </button>
            <button
              type="button"
              onClick={injectMockDropOdom}
              className="flex items-center gap-1 rounded-md border border-orange-300 bg-white px-2.5 py-1 text-[11px] font-bold text-orange-800 hover:bg-orange-50 transition"
              title="Suppress ArUco odometry on next active drone (>250ms timeout -> 3s+3s self-healing)"
            >
              <WifiOff className="h-3 w-3 text-orange-600" />
              Drop Odom
            </button>
            <button
              type="button"
              onClick={injectMockInstantKill}
              className="flex items-center gap-1 rounded-md border border-rose-300 bg-[#E11D48] px-2.5 py-1 text-[11px] font-bold text-white hover:bg-rose-700 transition"
              title="Dispatch immediate KILL_DRONE -> KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY shrink"
            >
              <Power className="h-3 w-3" />
              Instant Kill Drone
            </button>
            <button
              type="button"
              onClick={injectMockDriftSpike}
              className="flex items-center gap-1 rounded-md border border-amber-300 bg-white px-2 py-1 text-[11px] font-semibold text-[#0F172A] hover:bg-amber-100 transition"
            >
              <AlertTriangle className="h-3 w-3 text-amber-600" />
              Drift Spike
            </button>
          </div>
        ) : (
          <div className="text-[11px] font-medium text-[#475569]">
            Profile:{' '}
            <span className="font-mono font-semibold text-[#0F172A]">
              {drones.length} Drones Mapped
            </span>
          </div>
        )}

        {/* Tier 4: Live Trajectory Parameters Bar (Zero-Terminal Trajectory Switching) */}
        <div className="flex w-full flex-wrap items-center justify-between gap-2 border-t border-[#E6F0FA] pt-2 text-[11px]">
          <div className="flex flex-wrap items-center gap-2">
            <span className="font-bold text-[#0F172A]">
              Live Trajectory Config:
            </span>
            <label className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5">
              <span className="font-semibold text-[#475569]">z_base (m)</span>
              <input
                type="number"
                step={0.05}
                min={0.25}
                max={2.6}
                value={draftZBase}
                onChange={(e) => setDraftZBase(Number(e.target.value))}
                className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
              />
            </label>
            {activeMode === 'move_x' && (
              <>
                <label className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5">
                  <span className="font-semibold text-[#475569]">ΔX (m)</span>
                  <input
                    type="number"
                    step={0.05}
                    min={-2.0}
                    max={2.0}
                    value={draftDeltaX}
                    onChange={(e) => setDraftDeltaX(Number(e.target.value))}
                    className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
                  />
                </label>
                <label className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5">
                  <span className="font-semibold text-[#475569]">ΔY (m)</span>
                  <input
                    type="number"
                    step={0.05}
                    min={-2.0}
                    max={2.0}
                    value={draftDeltaY}
                    onChange={(e) => setDraftDeltaY(Number(e.target.value))}
                    className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
                  />
                </label>
              </>
            )}
            {activeMode === 'circle_wave' && (
              <label className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5">
                <span className="font-semibold text-[#475569]">Radius (m)</span>
                <input
                  type="number"
                  step={0.05}
                  min={0.2}
                  max={2.5}
                  value={draftRadius}
                  onChange={(e) => setDraftRadius(Number(e.target.value))}
                  className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
                />
              </label>
            )}
            {activeMode === 'line_wave' && (
              <>
                <label
                  className={`inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5 ${
                    draftLineInPlace ? 'opacity-50' : ''
                  }`}
                >
                  <span className="font-semibold text-[#475569]">Spacing (m)</span>
                  <input
                    type="number"
                    step={0.05}
                    min={0.3}
                    max={2.5}
                    value={draftSpacing}
                    onChange={(e) => setDraftSpacing(Number(e.target.value))}
                    className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
                  />
                </label>
                <label
                  title="Hold each drone's arming XY position (skip alignment) and start sine wave once at z_base"
                  className={`inline-flex cursor-pointer items-center gap-1.5 rounded-md border px-2 py-0.5 font-semibold transition ${
                    draftLineInPlace
                      ? 'border-[#0284C7] bg-[#E0F2FE] text-[#0369A1]'
                      : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569]'
                  }`}
                >
                  <input
                    type="checkbox"
                    checked={draftLineInPlace}
                    onChange={(e) => {
                      const next = e.target.checked;
                      setDraftLineInPlace(next);
                      void dispatchTaskWithParams('line_wave', {
                        lineInPlace: next,
                      });
                    }}
                    className="h-3.5 w-3.5 accent-[#0284C7]"
                  />
                  <span>In-Place</span>
                </label>
              </>
            )}
            {(activeMode === 'line_wave' || activeMode === 'circle_wave') && (
              <label className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-0.5">
                <span className="font-semibold text-[#475569]">Amp (m)</span>
                <input
                  type="number"
                  step={0.05}
                  min={0.0}
                  max={1.0}
                  value={draftAmp}
                  onChange={(e) => setDraftAmp(Number(e.target.value))}
                  className="w-14 bg-transparent font-mono font-bold text-[#0F172A] focus:outline-none"
                />
              </label>
            )}
          </div>

          <button
            type="button"
            disabled={transitionActive}
            onClick={() =>
              void dispatchTaskWithParams(activeMode, {
                zBase: Number.isFinite(draftZBase) ? draftZBase : formationParams.zBase,
                deltaX: Number.isFinite(draftDeltaX) ? draftDeltaX : formationParams.deltaX,
                deltaY: Number.isFinite(draftDeltaY) ? draftDeltaY : formationParams.deltaY,
                circleRadius: Number.isFinite(draftRadius)
                  ? draftRadius
                  : formationParams.circleRadius,
                lineSpacing: Number.isFinite(draftSpacing)
                  ? draftSpacing
                  : formationParams.lineSpacing,
                lineInPlace: draftLineInPlace,
                amplitude: Number.isFinite(draftAmp) ? draftAmp : formationParams.amplitude,
              })
            }
            className="inline-flex items-center gap-1.5 rounded-lg border border-[#0284C7] bg-[#EFF6FF] px-3 py-1 font-mono text-[11px] font-bold text-[#0284C7] hover:bg-[#DBEAFE] disabled:opacity-60 transition"
          >
            <Play className="h-3 w-3" />
            <span>
              {activeMode === 'move_x' ? 'Apply & Step Move +X' : 'Apply / Sync Task Live'}
            </span>
          </button>
        </div>
      </div>
    </section>
  );
};
