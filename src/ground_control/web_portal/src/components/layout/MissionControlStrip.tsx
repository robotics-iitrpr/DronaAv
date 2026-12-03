import React, { useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  ArrowDownToLine,
  ArrowUpFromLine,
  CheckCircle2,
  ChevronDown,
  Compass,
  Flame,
  Gauge,
  Loader2,
  Lock,
  OctagonAlert,
  PauseCircle,
  Play,
  PlayCircle,
  Power,
  Radar,
  Rocket,
  RotateCcw,
  ShieldAlert,
  ShieldCheck,
  Skull,
  WifiOff,
  X,
} from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';
import { fmtNum } from '../../utils/format';
import type { CommandActionKey } from '../../types/swarm';

const SPEED_PRESETS = [0.5, 0.75, 1.0, 1.25] as const;

const ALLOWED_SPEED_FSM_STATES = new Set([
  'READY_TO_START',
  'TAKEOFF',
  'ALIGN_CIRCLE',
  'ALIGN_LINE',
  'CIRCULAR_WAVE',
  'LINE_WAVE',
  'FAULT_FLY_GRACE',
  'FAULT_HOVER_WAIT',
  'DEGRADED_HOVER',
]);

const AIRBORNE_FSM_STATES = new Set([
  'TAKEOFF',
  'ALIGN_CIRCLE',
  'ALIGN_LINE',
  'CIRCULAR_WAVE',
  'LINE_WAVE',
  'FAULT_FLY_GRACE',
  'FAULT_HOVER_WAIT',
  'KILL_AND_CLEAR',
  'SINGLE_LAND_HOLD',
  'OBSTACLE_HOLD',
  'LEVEL_Z',
  'RECONFIG_XY',
  'DEGRADED_HOVER',
]);

export const MissionControlStrip: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const wsConnected = useSwarmStore((s) => s.wsConnected);
  const fsmStage = useSwarmStore((s) => s.fsmStage);
  const swarmState = useSwarmStore((s) => s.swarmState);
  const startAttempt = useSwarmStore((s) => s.startAttempt);
  const formationParams = useSwarmStore((s) => s.formationParams);
  const hoverFrozen = useSwarmStore((s) => s.hoverFrozen);
  const drones = useSwarmStore((s) => s.drones);
  const commands = useSwarmStore((s) => s.topicConfig.commands);
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);
  const discoveredServices = useSwarmStore((s) => s.discoveredServices);

  const executeCommand = useSwarmStore((s) => s.executeCommand);
  const requestStartSwarm = useSwarmStore((s) => s.requestStartSwarm);
  const dismissStartError = useSwarmStore((s) => s.dismissStartError);
  const setWaveSpeed = useSwarmStore((s) => s.setWaveSpeed);
  const confirmFloorClear = useSwarmStore((s) => s.confirmFloorClear);
  const requestGuardedFlightAction = useSwarmStore(
    (s) => s.requestGuardedFlightAction
  );
  const requestSessionRestart = useSwarmStore((s) => s.requestSessionRestart);
  const transitionActive = useSwarmStore((s) => s.transitionState.active);
  const tourActive = useSwarmStore((s) => s.tour.active);
  const injectMockDriftSpike = useSwarmStore((s) => s.injectMockDriftSpike);
  const injectMockFreezeDrone = useSwarmStore((s) => s.injectMockFreezeDrone);
  const injectMockDropOdom = useSwarmStore((s) => s.injectMockDropOdom);
  const injectMockInstantKill = useSwarmStore((s) => s.injectMockInstantKill);
  const injectMockTumbleKill = useSwarmStore((s) => s.injectMockTumbleKill);
  const injectMockIgnoreKill = useSwarmStore((s) => s.injectMockIgnoreKill);

  const [armConfirmPending, setArmConfirmPending] = useState(false);
  const [clearConfirmPending, setClearConfirmPending] = useState(false);
  const [speedMenuOpen, setSpeedMenuOpen] = useState(false);
  const speedMenuRef = useRef<HTMLDivElement | null>(null);

  const anyArmed = drones.some((d) => d.armed);
  const rawFsm = swarmState?.fsm_state ?? null;
  const isAirborne = rawFsm !== null && AIRBORNE_FSM_STATES.has(rawFsm);
  const isStartPending = startAttempt.status === 'pending';

  useEffect(() => {
    if (!armConfirmPending) return;
    const timer = window.setTimeout(() => setArmConfirmPending(false), 3000);
    return () => window.clearTimeout(timer);
  }, [armConfirmPending]);

  useEffect(() => {
    if (!clearConfirmPending) return;
    const timer = window.setTimeout(() => setClearConfirmPending(false), 4000);
    return () => window.clearTimeout(timer);
  }, [clearConfirmPending]);

  useEffect(() => {
    if (rawFsm !== 'OBSTACLE_HOLD' && clearConfirmPending) {
      setClearConfirmPending(false);
    }
  }, [rawFsm, clearConfirmPending]);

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

  const handleGuardedArmToggle = () => {
    if (!armConfirmPending) {
      setArmConfirmPending(true);
      return;
    }
    setArmConfirmPending(false);
    if (anyArmed) {
      void executeCommand('disarm');
    } else {
      void requestGuardedFlightAction('arm');
    }
  };

  const curScale = swarmState?.formation?.speed_scale_current ?? null;
  const tgtScale = swarmState?.formation?.speed_scale_target ?? (curScale ?? 1.0);
  const liveUnreceived = sourceMode === 'live' && swarmState === null;
  const speedRamping =
    curScale !== null && Math.abs(curScale - tgtScale) > 0.02;
  const speedAllowedByFsm =
    sourceMode === 'mock'
      ? rawFsm !== 'GLOBAL_FAILSAFE' && rawFsm !== 'COMPLETED'
      : Boolean(wsConnected && rawFsm !== null && ALLOWED_SPEED_FSM_STATES.has(rawFsm));
  const speedDisabled = transitionActive || !speedAllowedByFsm;
  const effTw =
    swarmState?.formation?.effective_t_wave ??
    (curScale !== null ? formationParams.tWave / Math.max(0.25, curScale) : null);
  const effTr =
    swarmState?.formation?.effective_t_rot ??
    (curScale !== null ? formationParams.tRot / Math.max(0.25, curScale) : null);

  useEffect(() => {
    if ((speedDisabled || transitionActive || tourActive) && speedMenuOpen) {
      setSpeedMenuOpen(false);
    }
  }, [speedDisabled, transitionActive, tourActive, speedMenuOpen]);

  useEffect(() => {
    if (!speedMenuOpen) return;
    const handlePointerDown = (ev: PointerEvent) => {
      if (speedMenuRef.current && !speedMenuRef.current.contains(ev.target as Node)) {
        setSpeedMenuOpen(false);
      }
    };
    const handleKeyDown = (ev: KeyboardEvent) => {
      if (ev.key === 'Escape') {
        setSpeedMenuOpen(false);
      }
    };
    window.addEventListener('pointerdown', handlePointerDown);
    window.addEventListener('keydown', handleKeyDown);
    return () => {
      window.removeEventListener('pointerdown', handlePointerDown);
      window.removeEventListener('keydown', handleKeyDown);
    };
  }, [speedMenuOpen]);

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

  const landingDroneNs = swarmState?.landing_drone ?? null;
  const landingDroneObj = landingDroneNs
    ? drones.find((d) => d.namespace === landingDroneNs) ?? null
    : null;
  const obstacleHoldDrones = swarmState?.obstacle_hold_drones ?? [];
  const floorThreshM = swarmState?.floor_z_threshold_m ?? 0.12;
  const survivingCount = Math.max(
    0,
    (swarmState?.active_drones?.length ?? 1) - 1
  );

  return (
    <section className="mx-auto max-w-[1920px] space-y-2 px-3.5 pt-2.5">
      <div className="flex flex-wrap items-center justify-between gap-2 rounded-xl border border-[#D6E6F7] bg-white px-3.5 py-2 shadow-studio">
        {/* Tier 1 + 2: Start Swarm + Speed Scaling + Guarded Arming + Mission Execution */}
        <div
          data-tour="mission-controls"
          className="flex flex-wrap items-center gap-2"
        >
          {/* Webpage-First Start Swarm Primary Control */}
          {isAirborne ? (
            <span
              data-tour="start-swarm-btn"
              title={`Swarm currently active in ${rawFsm}`}
              className="inline-flex items-center gap-1.5 rounded-lg border border-emerald-300 bg-emerald-50 px-3 py-1.5 text-xs font-extrabold text-emerald-700"
            >
              <CheckCircle2 className="h-3.5 w-3.5 text-emerald-600" />
              <span>Running</span>
            </span>
          ) : (
            <button
              type="button"
              data-tour="start-swarm-btn"
              disabled={isStartPending || transitionActive}
              onClick={() => void requestStartSwarm()}
              title="Release READY_TO_START gate -> TAKEOFF with 3.5s closed-loop confirmation watchdog"
              className={`flex items-center gap-1.5 rounded-lg border px-3 py-1.5 text-xs font-extrabold shadow-sm transition disabled:opacity-70 ${
                rawFsm === 'READY_TO_START'
                  ? 'border-emerald-600 bg-emerald-600 text-white hover:bg-emerald-700 ring-2 ring-emerald-200'
                  : 'border-[#2563EB] bg-[#2563EB] text-white hover:bg-[#1D4ED8]'
              }`}
            >
              {isStartPending ? (
                <Loader2 className="h-3.5 w-3.5 animate-spin" />
              ) : (
                <Rocket className="h-3.5 w-3.5" />
              )}
              <span>{isStartPending ? 'Starting...' : 'Start Swarm'}</span>
            </button>
          )}

          {/* Compact Wave Speed Toggle & Popover Menu */}
          <div
            ref={speedMenuRef}
            data-tour="wave-speed-control"
            className="relative"
          >
            <button
              type="button"
              aria-haspopup="menu"
              aria-expanded={speedMenuOpen}
              disabled={speedDisabled}
              onClick={() => setSpeedMenuOpen((open) => !open)}
              title="Smooth 0.60s speed scaling (0.25x-1.50x) with zero phase jump"
              className={`inline-flex items-center gap-1 whitespace-nowrap rounded-lg border bg-[#F8FBFF] px-2 py-1.5 font-mono tabular-nums text-[11px] font-bold text-[#0F172A] transition hover:bg-[#EBF4FF] disabled:cursor-not-allowed disabled:opacity-55 ${
                speedRamping
                  ? 'border-[#0284C7] ring-2 ring-sky-200'
                  : speedMenuOpen
                    ? 'border-[#0284C7] bg-[#EBF4FF]'
                    : 'border-[#D6E6F7]'
              }`}
            >
              <Gauge
                className={`h-3.5 w-3.5 shrink-0 text-[#0284C7] ${
                  speedRamping ? 'animate-pulse' : ''
                }`}
              />
              <span>
                Speed · {liveUnreceived ? 'NA' : fmtNum(curScale, 2, 'x')}
              </span>
              <ChevronDown
                className={`h-3 w-3 shrink-0 text-[#475569] transition-transform ${
                  speedMenuOpen ? 'rotate-180' : ''
                }`}
              />
            </button>

            {speedMenuOpen && !speedDisabled && (
              <div
                role="menu"
                aria-label="Wave Speed Scale Menu"
                className="absolute left-0 top-full z-20 mt-1.5 w-64 max-w-[calc(100vw-2rem)] rounded-xl border border-[#D6E6F7] bg-white p-2.5 shadow-xl"
              >
                <div className="mb-2 flex items-center justify-between gap-2">
                  <span className="text-[11px] font-extrabold text-[#0F172A]">
                    Wave Speed Scale
                  </span>
                  <span
                    className={`rounded-full border px-1.5 py-0.5 font-mono tabular-nums text-[10px] font-bold ${
                      liveUnreceived
                        ? 'border-slate-200 bg-slate-50 text-slate-500'
                        : speedRamping
                          ? 'border-sky-200 bg-sky-50 text-[#0284C7]'
                          : 'border-emerald-200 bg-emerald-50 text-[#059669]'
                    }`}
                  >
                    {liveUnreceived
                      ? 'NA'
                      : speedRamping
                        ? `Ramping → ${tgtScale.toFixed(2)}x`
                        : `Active ${fmtNum(curScale, 2, 'x')}`}
                  </span>
                </div>

                <div className="grid grid-cols-4 gap-1">
                  {SPEED_PRESETS.map((preset) => {
                    const isActiveTarget = Math.abs(tgtScale - preset) < 0.02;
                    return (
                      <button
                        key={preset}
                        type="button"
                        role="menuitemradio"
                        aria-checked={isActiveTarget}
                        onClick={() => {
                          void setWaveSpeed(preset);
                          setSpeedMenuOpen(false);
                        }}
                        className={`rounded-lg border px-1.5 py-1.5 font-mono tabular-nums text-[11px] font-extrabold transition ${
                          isActiveTarget
                            ? 'border-[#0284C7] bg-[#0284C7] text-white shadow-2xs'
                            : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#0F172A] hover:bg-[#EBF4FF]'
                        }`}
                      >
                        {preset}x
                      </button>
                    );
                  })}
                </div>

                <div className="mt-2 flex items-center justify-between border-t border-[#E6F0FA] pt-1.5 font-mono tabular-nums text-[10px] text-[#475569]">
                  <span className="font-bold text-[#0F172A]">
                    {liveUnreceived
                      ? 'Tw NA · Tr NA'
                      : `Tw ${fmtNum(effTw, 1, 's')} · Tr ${fmtNum(effTr, 1, 's')}`}
                  </span>
                  <span>0.60s zero-phase quintic ramp</span>
                </div>
              </div>
            )}
          </div>

          <div className="h-5 w-px bg-[#D6E6F7]" />

          {/* Guarded 2-Step Global ARM / DISARM */}
          <button
            type="button"
            onClick={handleGuardedArmToggle}
            className={`flex items-center gap-1.5 rounded-lg border px-2.5 py-1.5 text-xs font-bold transition ${
              armConfirmPending
                ? 'border-amber-400 bg-amber-500 text-white shadow-sm animate-pulse'
                : anyArmed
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
              {armConfirmPending
                ? anyArmed
                  ? 'Confirm DISARM? (3s)'
                  : 'Confirm ARM? (3s)'
                : anyArmed
                  ? 'ARMED'
                  : 'ARM SWARM'}
            </span>
          </button>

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
                className={`flex items-center gap-1 rounded-lg border px-2.5 py-1.5 text-xs font-semibold transition ${
                  btn.recommended
                    ? 'border-[#0284C7] bg-[#0284C7] text-white shadow-sm hover:bg-[#0369A1]'
                    : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#0F172A] hover:bg-[#EBF4FF]'
                }`}
              >
                {btn.icon}
                <span>{btn.label}</span>
                {!available && <Lock className="h-3 w-3 text-slate-400" />}
              </button>
            );
          })}

          {/* Soft Safety Hold: Hover / Freeze */}
          <button
            type="button"
            disabled={transitionActive}
            onClick={() => void executeCommand('hover_freeze')}
            title="Freeze orbital & wave phase progression safely in-place without mutual downwash"
            className={`flex items-center gap-1 rounded-lg border px-2.5 py-1.5 text-xs font-bold transition disabled:opacity-60 ${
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
            <span>{hoverFrozen ? 'Resume Wave' : 'Hover / Freeze'}</span>
          </button>

          {/* Clean Stop -> Flush -> Restart Recovery Action */}
          <button
            type="button"
            disabled={transitionActive}
            onClick={requestSessionRestart}
            title="Stop active swarm, flush all buffers & trails, and cleanly restart current session"
            className="flex items-center gap-1 rounded-lg border border-rose-200 bg-rose-50/70 px-2.5 py-1.5 text-xs font-bold text-rose-800 hover:bg-rose-100 disabled:opacity-60 transition"
          >
            <RotateCcw className="h-3.5 w-3.5 text-[#E11D48]" />
            <span>Restart Sim</span>
          </button>
        </div>

        {/* Tier 3: Mock Mode Self-Healing & Fault Injectors (ONLY visible in Mock Mode) */}
        {sourceMode === 'mock' ? (
          <div
            data-tour="mock-fault-injectors"
            className="flex flex-wrap items-center gap-1.5 rounded-lg border border-amber-200 bg-amber-50/70 px-2.5 py-1"
          >
            <span className="flex items-center gap-1 pr-0.5 text-[11px] font-bold uppercase tracking-wider text-amber-800">
              <Flame className="h-3.5 w-3.5 text-amber-600" />
              Fault Sim:
            </span>
            <button
              type="button"
              onClick={injectMockFreezeDrone}
              className="flex items-center gap-1 rounded-md border border-amber-400 bg-white px-2 py-1 text-[11px] font-bold text-amber-900 hover:bg-amber-100 transition"
              title="Freeze next active drone in-place to trigger 3s Fly-Grace (+0.45m proximity guard) + 3s Hover-Wait -> Auto-Evict"
            >
              <Radar className="h-3 w-3 text-amber-600" />
              Freeze (3s+3s)
            </button>
            <button
              type="button"
              onClick={injectMockDropOdom}
              className="flex items-center gap-1 rounded-md border border-orange-300 bg-white px-2 py-1 text-[11px] font-bold text-orange-800 hover:bg-orange-50 transition"
              title="Suppress ArUco odometry on next active drone (>250ms timeout -> 3s+3s self-healing)"
            >
              <WifiOff className="h-3 w-3 text-orange-600" />
              Drop Odom
            </button>
            <button
              type="button"
              onClick={injectMockInstantKill}
              className="flex items-center gap-1 rounded-md border border-rose-300 bg-[#E11D48] px-2 py-1 text-[11px] font-bold text-white hover:bg-rose-700 transition"
              title="Dispatch immediate KILL_DRONE (Branch A floor touchdown -> N-1)"
            >
              <Power className="h-3 w-3" />
              Instant Kill
            </button>
            <button
              type="button"
              onClick={injectMockTumbleKill}
              className="flex items-center gap-1 rounded-md border border-amber-300 bg-white px-2 py-1 text-[11px] font-bold text-amber-900 hover:bg-amber-100 transition"
              title="Branch B: rapid descent + mid-air odom vanish -> 1.5s ballistic wait -> N-1"
            >
              <Skull className="h-3 w-3 text-amber-700" />
              Tumble Kill (Branch B)
            </button>
            <button
              type="button"
              onClick={injectMockIgnoreKill}
              className="flex items-center gap-1 rounded-md border border-rose-300 bg-rose-50 px-2 py-1 text-[11px] font-bold text-[#E11D48] hover:bg-rose-100 transition"
              title="Branch C: drone ignores KILL and hovers at 1.30m -> OBSTACLE_HOLD -> Confirm Floor Clear"
            >
              <ShieldAlert className="h-3 w-3 text-[#E11D48]" />
              Ignore Kill (Branch C)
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
      </div>

      {/* Start Swarm Closed-Loop Watchdog Error Banner */}
      {startAttempt.status === 'error' && startAttempt.errorMessage && (
        <div
          role="alert"
          className="flex flex-wrap items-center justify-between gap-2 rounded-lg border border-rose-300 bg-rose-50 px-3 py-2 text-xs text-rose-900 shadow-sm"
        >
          <div className="flex items-center gap-2 min-w-0">
            <OctagonAlert className="h-4 w-4 shrink-0 text-[#E11D48]" />
            <span className="shrink-0 rounded bg-[#E11D48] px-1.5 py-0.5 font-mono text-[10px] font-extrabold text-white">
              START FAILED
            </span>
            <span className="font-medium">{startAttempt.errorMessage}</span>
          </div>
          <button
            type="button"
            onClick={dismissStartError}
            className="inline-flex items-center gap-1 rounded-md border border-rose-300 bg-white px-2 py-0.5 text-[11px] font-bold text-rose-800 hover:bg-rose-100 transition"
          >
            <X className="h-3 w-3" />
            <span>Dismiss</span>
          </button>
        </div>
      )}

      {/* Branch C: OBSTACLE_HOLD High-Priority Operator Intervention Banner */}
      {rawFsm === 'OBSTACLE_HOLD' && (
        <div
          role="alert"
          className="flex flex-wrap items-center justify-between gap-3 rounded-xl border-2 border-[#E11D48] bg-rose-50 px-3.5 py-2.5 text-xs text-rose-950 shadow-studio"
        >
          <div className="flex items-start gap-2.5 min-w-0">
            <ShieldAlert className="mt-0.5 h-4 w-4 shrink-0 animate-pulse text-[#E11D48]" />
            <div>
              <div className="font-extrabold tracking-tight text-[#E11D48]">
                AIRSPACE NOT CLEAR — OBSTACLE HOLD
              </div>
              <div className="mt-0.5 font-medium text-rose-900">
                <span className="font-mono font-bold">
                  {obstacleHoldDrones.join(', ') || 'Unverified drone'}
                </span>{' '}
                did not confirm floor clearance (z &lt;= {floorThreshM.toFixed(2)} m).
                Surviving drones are holding stationary hover; 2D XY collision pillar
                remains active.
              </div>
            </div>
          </div>
          <div className="flex flex-wrap items-center gap-2">
            <button
              type="button"
              onClick={() => void executeCommand('land')}
              className="inline-flex items-center gap-1 rounded-lg border border-sky-400 bg-white px-2.5 py-1.5 text-[11px] font-bold text-[#0284C7] hover:bg-sky-50 transition"
            >
              <ArrowDownToLine className="h-3.5 w-3.5" />
              <span>Land Surviving Drones</span>
            </button>
            <button
              type="button"
              onClick={() => {
                if (!clearConfirmPending) {
                  setClearConfirmPending(true);
                  return;
                }
                setClearConfirmPending(false);
                void confirmFloorClear();
              }}
              className={`inline-flex items-center gap-1 rounded-lg border px-2.5 py-1.5 text-[11px] font-extrabold transition ${
                clearConfirmPending
                  ? 'border-emerald-700 bg-emerald-600 text-white animate-pulse'
                  : 'border-amber-400 bg-amber-500 text-white hover:bg-amber-600'
              }`}
            >
              <CheckCircle2 className="h-3.5 w-3.5" />
              <span>
                {clearConfirmPending
                  ? 'Click Again: Confirm Floor Clear'
                  : 'Confirm Floor Clear (Visual)'}
              </span>
            </button>
          </div>
        </div>
      )}

      {/* SINGLE_LAND_HOLD Informational Status Strip */}
      {rawFsm === 'SINGLE_LAND_HOLD' && (
        <div className="flex flex-wrap items-center justify-between gap-2 rounded-lg border border-sky-300 bg-sky-50 px-3.5 py-2 text-xs text-sky-900 shadow-2xs">
          <div className="flex flex-wrap items-center gap-2">
            <ArrowDownToLine className="h-4 w-4 animate-bounce text-[#0284C7]" />
            <span className="rounded bg-[#0284C7] px-2 py-0.5 font-mono text-[10px] font-extrabold text-white">
              LANDING {landingDroneNs ?? 'DRONE'}
            </span>
            <span className="font-mono tabular-nums font-bold text-[#0F172A]">
              z = {fmtNum(landingDroneObj?.position?.z, 2, ' m')} -&gt;{' '}
              {floorThreshM.toFixed(2)} m
            </span>
            <span className="font-medium">
              Surviving {survivingCount} drones holding hover until touchdown
              completes, then reconfiguring to {survivingCount}-drone wave.
            </span>
          </div>
        </div>
      )}
    </section>
  );
};
