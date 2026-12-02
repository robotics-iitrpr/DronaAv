import React, { useEffect } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  CircleDot,
  Clock,
  Compass,
  Disc,
  LineChart,
  ListTree,
  OctagonAlert,
  Radio,
  RotateCcw,
  Settings2,
  ShieldAlert,
  Video,
  Waves,
  XCircle,
} from 'lucide-react';
import { FSM_STAGE_ORDER } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import { evaluateTopBarGateSummary } from '../../store/validatorEngine';

function formatClockOrNa(totalSeconds: number | null): string {
  if (totalSeconds === null) return 'NA';
  const s = Math.max(0, Math.floor(totalSeconds));
  const mins = Math.floor(s / 60);
  const secs = s % 60;
  return `${String(mins).padStart(2, '0')}:${String(secs).padStart(2, '0')}`;
}

export const TopCommandBar: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const wsConnected = useSwarmStore((s) => s.wsConnected);
  const wsReconnecting = useSwarmStore((s) => s.wsReconnecting);
  const wsHz = useSwarmStore((s) => s.wsHz);
  const videoHealth = useSwarmStore((s) => s.videoHealth);
  const fsmStage = useSwarmStore((s) => s.fsmStage);
  const swarmState = useSwarmStore((s) => s.swarmState);
  const receivedAnyOdomCount = useSwarmStore((s) => s.kpis.receivedAnyOdomCount);
  const hoverFrozen = useSwarmStore((s) => s.hoverFrozen);
  const cycleCurrent = useSwarmStore((s) => s.cycleCurrent);
  const totalCycles = useSwarmStore((s) => s.formationParams.totalCycles);
  const flightElapsedSec = useSwarmStore((s) => s.flightElapsedSec);
  const preflightSnapshot = useSwarmStore((s) => s.preflightSnapshot);
  const profileId = useSwarmStore((s) => s.topicConfig.profileId);
  const isRecordingCsv = useSwarmStore((s) => s.isRecordingCsv);
  const recordingElapsedSec = useSwarmStore((s) => s.recordingElapsedSec);
  const discoveredTopicsCount = useSwarmStore((s) => s.discoveredTopics.length);
  const transitionActive = useSwarmStore((s) => s.transitionState.active);
  const tourActive = useSwarmStore((s) => s.tour.active);

  const requestSourceSwitch = useSwarmStore((s) => s.requestSourceSwitch);
  const requestModeSwitch = useSwarmStore((s) => s.requestModeSwitch);
  const setPreFlightOpen = useSwarmStore((s) => s.setPreFlightOpen);
  const setLiveGraphsModalOpen = useSwarmStore(
    (s) => s.setLiveGraphsModalOpen
  );
  const toggleCsvRecording = useSwarmStore((s) => s.toggleCsvRecording);
  const setTopicsDrawerOpen = useSwarmStore((s) => s.setTopicsDrawerOpen);
  const setConfigDrawerOpen = useSwarmStore((s) => s.setConfigDrawerOpen);
  const executeCommand = useSwarmStore((s) => s.executeCommand);
  const startTour = useSwarmStore((s) => s.startTour);
  const stopTour = useSwarmStore((s) => s.stopTour);

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.altKey && e.shiftKey && e.code === 'KeyX') {
        e.preventDefault();
        void executeCommand('estop');
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [executeCommand]);

  const currentStageIdx = fsmStage ? FSM_STAGE_ORDER.indexOf(fsmStage) : -1;

  const gateSummary = evaluateTopBarGateSummary(preflightSnapshot, profileId);
  const pillStyle =
    gateSummary.tone === 'GREEN'
      ? 'bg-emerald-600 ring-2 ring-emerald-200 hover:bg-emerald-700 text-white'
      : gateSummary.tone === 'YELLOW'
        ? 'bg-amber-500 ring-2 ring-amber-200 hover:bg-amber-600 text-white'
        : 'bg-[#E11D48] ring-2 ring-rose-200 hover:bg-rose-700 text-white';
  const pillLabel =
    gateSummary.tone === 'GREEN'
      ? 'PRE-FLIGHT READY'
      : gateSummary.tone === 'YELLOW'
        ? `PRE-FLIGHT CAUTION (${gateSummary.optionalIssues})`
        : preflightSnapshot.swarm_verdict === 'INITIALIZING'
          ? `WARMUP ${Math.round(preflightSnapshot.warmup_pct)}%`
          : gateSummary.requiredIssues > 0
            ? `PRE-FLIGHT WARNING (${gateSummary.requiredIssues})`
            : 'VALIDATION REQUIRED';

  return (
    <header className="sticky top-0 z-30 border-b border-[#D6E6F7] bg-white/95 backdrop-blur-md shadow-studio">
      <div className="mx-auto flex max-w-[1920px] flex-wrap items-center justify-between gap-2 px-3 py-1.5">
        {/* Left: Brand + Source Toggle + WS / Video Telemetry Badges */}
        <div className="flex flex-wrap items-center gap-2">
          <div className="flex items-center gap-1.5 pr-0.5">
            <div className="flex h-7 w-7 items-center justify-center rounded-lg bg-gradient-to-br from-[#0284C7] to-[#2563EB] text-white shadow-sm">
              <Radio className="h-3.5 w-3.5" />
            </div>
            <div className="leading-tight">
              <h1 className="text-xs font-extrabold tracking-tight text-[#0F172A]">
                Swarm Ground Control
              </h1>
              <p className="hidden 2xl:block text-[10px] font-medium text-[#475569]">
                Two-Lane Localhost ROS 2 GCS
              </p>
            </div>
          </div>

          {/* Data Source Switcher */}
          <div
            data-tour="source-switcher"
            className="inline-flex rounded-lg border border-[#D6E6F7] bg-[#F1F6FC] p-0.5"
            role="group"
            aria-label="Telemetry Source Mode"
          >
            <button
              type="button"
              disabled={transitionActive}
              onClick={() => requestSourceSwitch('live')}
              className={`rounded-md px-2 py-1 text-[11px] font-bold transition disabled:cursor-not-allowed disabled:opacity-60 ${
                sourceMode === 'live'
                  ? 'bg-[#0284C7] text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              LIVE WS
            </button>
            <button
              type="button"
              disabled={transitionActive}
              onClick={() => requestSourceSwitch('mock')}
              className={`rounded-md px-2 py-1 text-[11px] font-bold transition disabled:cursor-not-allowed disabled:opacity-60 ${
                sourceMode === 'mock'
                  ? 'bg-amber-500 text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              MOCK
            </button>
          </div>

          {/* Live WS Status + Rate */}
          <div className="flex items-center gap-1.5 rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-1 text-[11px]">
            <span
              className={`h-2 w-2 rounded-full ${
                sourceMode === 'mock'
                  ? 'bg-amber-500'
                  : wsConnected
                    ? 'bg-emerald-500'
                    : wsReconnecting
                      ? 'animate-pulse bg-amber-500'
                      : 'bg-rose-500'
              }`}
            />
            <span className="font-semibold text-[#0F172A]">
              {sourceMode === 'mock'
                ? 'SIM'
                : wsConnected
                  ? 'WS OK'
                  : wsReconnecting
                    ? 'RETRY'
                    : 'WS OFF'}
            </span>
            <span className="font-mono tabular-nums text-[#475569]">
              {sourceMode === 'live' &&
              (!wsConnected ||
                (wsHz === 0 && !swarmState && receivedAnyOdomCount === 0))
                ? 'NA Hz'
                : `${wsHz} Hz`}
            </span>
            <span className="text-[#CBDCEB]">|</span>
            <Video className="h-3.5 w-3.5 text-[#475569]" />
            <span
              className={`h-2 w-2 rounded-full ${
                sourceMode === 'mock' || videoHealth?.ok
                  ? 'bg-emerald-500'
                  : 'bg-slate-300'
              }`}
              title={
                sourceMode === 'mock'
                  ? 'Synthetic Overhead ArUco Stream Ready'
                  : videoHealth?.ok
                    ? `MJPEG Video Server OK (${videoHealth.measured_fps} FPS)`
                    : 'MJPEG Video Server (127.0.0.1:8080) Idle/Offline'
              }
            />
          </div>
        </div>

        {/* Center: SINGLE ACTIVE SWARM MODE SWITCHER + FSM Stepper */}
        <div className="flex flex-wrap items-center gap-2">
          <div
            data-tour="mode-switcher"
            className="inline-flex rounded-lg border border-[#CBE0F5] bg-[#F1F6FC] p-0.5"
            role="tablist"
            aria-label="Active Swarm Formation Mode"
          >
            <button
              type="button"
              role="tab"
              disabled={transitionActive}
              aria-selected={activeMode === 'line_wave'}
              onClick={() => requestModeSwitch('line_wave')}
              className={`flex items-center gap-1 rounded-md px-2.5 py-1 text-[11px] font-bold transition disabled:cursor-not-allowed disabled:opacity-60 ${
                activeMode === 'line_wave'
                  ? 'bg-[#2563EB] text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              <Waves className="h-3.5 w-3.5" />
              Task 1: Line Wave
            </button>
            <button
              type="button"
              role="tab"
              disabled={transitionActive}
              aria-selected={activeMode === 'circle_wave'}
              onClick={() => requestModeSwitch('circle_wave')}
              className={`flex items-center gap-1 rounded-md px-2.5 py-1 text-[11px] font-bold transition disabled:cursor-not-allowed disabled:opacity-60 ${
                activeMode === 'circle_wave'
                  ? 'bg-[#2563EB] text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              <CircleDot className="h-3.5 w-3.5" />
              Task 2: Circular Wave
            </button>
          </div>

          {/* 5-Stage FSM Stepper */}
          <div
            data-tour="fsm-stepper"
            className="hidden xl:flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-1"
          >
            {(() => {
              const rawSh = swarmState?.fsm_state ?? null;
              if (rawSh === 'OBSTACLE_HOLD') {
                return (
                  <span className="animate-pulse rounded bg-[#E11D48] px-2 py-0.2 font-mono text-[10px] font-extrabold tracking-wide text-white">
                    OBSTACLE HOLD
                  </span>
                );
              }
              if (rawSh === 'SINGLE_LAND_HOLD') {
                return (
                  <span className="animate-pulse rounded bg-[#0284C7] px-2 py-0.2 font-mono text-[10px] font-extrabold tracking-wide text-white">
                    LANDING {swarmState?.landing_drone ?? ''}
                  </span>
                );
              }
              if (rawSh === 'READY_TO_START') {
                return (
                  <span className="animate-pulse rounded border border-emerald-300 bg-emerald-50 px-2 py-0.2 font-mono text-[10px] font-extrabold tracking-wide text-emerald-800">
                    READY TO START
                  </span>
                );
              }
              if (rawSh === 'WAITING_ODOM') {
                const missCnt = swarmState?.missing_odom_drones?.length ?? 0;
                return (
                  <span className="rounded border border-slate-300 bg-slate-100 px-2 py-0.2 font-mono text-[10px] font-bold tracking-wide text-slate-700">
                    AWAITING ODOM{missCnt > 0 ? ` (${missCnt})` : ''}
                  </span>
                );
              }
              if (fsmStage === null) {
                return (
                  <span className="rounded bg-slate-100 px-2 py-0.2 font-mono text-[10px] font-bold text-[#475569]">
                    FSM: NA
                  </span>
                );
              }
              return FSM_STAGE_ORDER.map((stage, idx) => {
                const isCurrent = stage === fsmStage;
                const isPast = currentStageIdx >= 0 && idx < currentStageIdx;
                return (
                  <React.Fragment key={stage}>
                    <span
                      className={`rounded px-1.5 py-0.2 text-[10px] font-bold tracking-wide ${
                        isCurrent
                          ? hoverFrozen
                            ? 'bg-amber-500 text-white'
                            : 'bg-[#0284C7] text-white'
                          : isPast
                            ? 'bg-emerald-50 text-emerald-700'
                            : 'text-slate-400'
                      }`}
                    >
                      {stage === 'WAITING_ODOM' ? 'WAIT' : stage}
                    </span>
                    {idx < FSM_STAGE_ORDER.length - 1 && (
                      <span className="text-[9px] text-slate-300">›</span>
                    )}
                  </React.Fragment>
                );
              });
            })()}
            <span className="mx-0.5 text-[#CBDCEB]">|</span>
            <span className="font-mono tabular-nums text-[10px] font-semibold text-[#0F172A]">
              Cyc {cycleCurrent !== null ? `${cycleCurrent}/${totalCycles}` : 'NA'}
            </span>
            <span className="mx-0.5 text-[#CBDCEB]">|</span>
            <Clock className="h-3 w-3 text-[#475569]" />
            <span className="font-mono tabular-nums text-[10px] font-semibold text-[#0F172A]">
              {formatClockOrNa(flightElapsedSec)}
            </span>
          </div>
        </div>

        {/* Right: Utilities + Coral-Red REMOTE E-STOP */}
        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            data-tour="preflight-pill"
            onClick={() => setPreFlightOpen(true)}
            title="Open Pre-Flight Hardware, Pipeline & Formation Validator"
            className={`flex items-center gap-1.5 rounded-lg px-2.5 py-1 text-[11px] font-extrabold tracking-wide shadow-sm transition ${pillStyle}`}
          >
            {gateSummary.tone === 'GREEN' ? (
              <CheckCircle2 className="h-3.5 w-3.5" />
            ) : gateSummary.tone === 'YELLOW' ? (
              <AlertTriangle className="h-3.5 w-3.5" />
            ) : (
              <ShieldAlert className="h-3.5 w-3.5" />
            )}
            <span className="font-mono tabular-nums">{pillLabel}</span>
            {preflightSnapshot.latched && (
              <span className="rounded bg-white/25 px-1.5 py-0.2 font-mono text-[9px] font-extrabold">
                LATCHED
              </span>
            )}
          </button>

          <button
            type="button"
            data-tour="live-graphs-btn"
            onClick={() => setLiveGraphsModalOpen(true)}
            title="Open Continuous Real-Time Telemetry Line Graphs"
            className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2 py-1 text-[11px] font-semibold text-[#0F172A] hover:bg-[#F1F6FC] transition"
          >
            <LineChart className="h-3.5 w-3.5 text-[#0284C7]" />
            <span>Live Graphs</span>
          </button>

          <button
            type="button"
            data-tour="csv-btn"
            onClick={toggleCsvRecording}
            className={`flex items-center gap-1 rounded-lg border px-2 py-1 text-[11px] font-semibold transition ${
              isRecordingCsv
                ? 'border-rose-300 bg-rose-50 text-rose-700 hover:bg-rose-100'
                : 'border-[#D6E6F7] bg-white text-[#0F172A] hover:bg-[#F1F6FC]'
            }`}
          >
            <Disc
              className={`h-3.5 w-3.5 ${
                isRecordingCsv ? 'animate-pulse text-rose-600' : 'text-[#475569]'
              }`}
            />
            <span className="font-mono tabular-nums">
              {isRecordingCsv
                ? `Stop (${formatClockOrNa(recordingElapsedSec)})`
                : 'CSV'}
            </span>
          </button>

          <button
            type="button"
            data-tour="topics-btn"
            onClick={() => setTopicsDrawerOpen(true)}
            className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2 py-1 text-[11px] font-semibold text-[#0F172A] hover:bg-[#F1F6FC] transition"
          >
            <ListTree className="h-3.5 w-3.5 text-[#0284C7]" />
            <span>Topics</span>
            <span className="rounded-full bg-[#F1F6FC] px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-bold text-[#0284C7]">
              {discoveredTopicsCount}
            </span>
          </button>

          <button
            type="button"
            data-tour="config-btn"
            onClick={() => setConfigDrawerOpen(true)}
            className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2 py-1 text-[11px] font-semibold text-[#0F172A] hover:bg-[#F1F6FC] transition"
            title="Config & Topic Mapper"
          >
            <Settings2 className="h-3.5 w-3.5 text-[#475569]" />
            <span>Config</span>
          </button>

          {sourceMode === 'mock' && (
            <button
              type="button"
              data-tour="tour-toggle"
              disabled={transitionActive}
              onClick={() => (tourActive ? stopTour() : startTour('cockpit'))}
              title={
                tourActive
                  ? 'Stop Interactive Walkthrough (Esc)'
                  : 'Start Interactive GCS Walkthrough (Mock Mode)'
              }
              className={`flex items-center gap-1 rounded-lg border px-2 py-1 text-[11px] font-bold transition disabled:cursor-not-allowed disabled:opacity-60 ${
                tourActive
                  ? 'border-amber-400 bg-amber-500 text-white shadow-sm hover:bg-amber-600'
                  : 'border-[#D6E6F7] bg-white text-[#0F172A] hover:bg-[#F1F6FC]'
              }`}
            >
              {tourActive ? (
                <>
                  <XCircle className="h-3.5 w-3.5" />
                  <span>Stop Tour</span>
                </>
              ) : (
                <>
                  <Compass className="h-3.5 w-3.5 text-[#0284C7]" />
                  <span>? Tour</span>
                </>
              )}
            </button>
          )}

          <button
            type="button"
            data-tour="remote-estop"
            onClick={() => void executeCommand('estop')}
            title="Immediate Emergency Disarm across all drones (Shortcut: Alt+Shift+X)"
            className="flex items-center gap-1 rounded-lg bg-[#E11D48] px-3 py-1 text-[11px] font-extrabold tracking-wide text-white shadow-sm ring-2 ring-rose-200 hover:bg-rose-700 active:scale-[0.98] transition"
          >
            <OctagonAlert className="h-3.5 w-3.5" />
            <span>REMOTE E-STOP</span>
          </button>
        </div>
      </div>

      <div className="flex xl:hidden items-center justify-between border-t border-[#E8F1FB] bg-[#F8FBFF] px-3.5 py-1 text-[11px]">
        <div className="flex items-center gap-1.5">
          <Activity className="h-3.5 w-3.5 text-[#0284C7]" />
          <span className="font-semibold text-[#0F172A]">
            Stage: {swarmState?.fsm_state ?? fsmStage ?? 'NA'}
          </span>
          {hoverFrozen && (
            <span className="rounded bg-amber-100 px-1.5 py-0.5 text-[10px] font-bold text-amber-800">
              PHASE FROZEN
            </span>
          )}
        </div>
        <div className="flex items-center gap-3 font-mono tabular-nums text-[#475569]">
          <span>
            Cycle {cycleCurrent !== null ? `${cycleCurrent}/${totalCycles}` : 'NA'}
          </span>
          <span>Flight {formatClockOrNa(flightElapsedSec)}</span>
        </div>
      </div>
    </header>
  );
};

export const EStopAndSafetyBanners: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const wsConnected = useSwarmStore((s) => s.wsConnected);
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);
  const estopBinding = useSwarmStore((s) => s.topicConfig.commands.estop);
  const swarmState = useSwarmStore((s) => s.swarmState);
  const commandBanner = useSwarmStore((s) => s.commandBanner);
  const dismissCommandBanner = useSwarmStore((s) => s.dismissCommandBanner);
  const requestSessionRestart = useSwarmStore((s) => s.requestSessionRestart);
  const killOrEvictDrone = useSwarmStore((s) => s.killOrEvictDrone);
  const cancelActiveFault = useSwarmStore((s) => s.cancelActiveFault);

  const estopAllowlisted =
    sourceMode === 'mock' ||
    discoveredTopics.some(
      (t) => t.name === estopBinding.targetTemplate && t.publishable
    );

  const shFsm = swarmState?.fsm_state ?? null;
  const fault = swarmState?.fault ?? null;
  const form = swarmState?.formation ?? null;
  const activeCount = swarmState?.active_drones?.length ?? 0;
  const totalCount =
    activeCount + (swarmState?.evicted_drones?.length ?? 0);
  const isLineForm =
    form?.formation_type === 'LINE_WAVE' ||
    (form?.formation_type !== 'CIRCULAR_WAVE' && activeMode === 'line_wave');

  let shProgressPct = 100;
  let shBannerTone = 'border-sky-200 bg-white text-[#0F172A]';
  let shBarColor = 'bg-[#0284C7]';
  let shSummary = '';

  if (shFsm && form) {
    const curLen = form.current_line_length_m ?? 0;
    const tgtLen = form.target_line_length_m ?? curLen;
    const spacingM = form.line_spacing_m ?? 0.7;

    if (shFsm === 'FAULT_FLY_GRACE' && fault) {
      shBannerTone = 'border-amber-300 bg-amber-50/90 text-amber-950';
      shBarColor = 'bg-amber-500';
      shProgressPct = Math.min(
        100,
        Math.max(5, ((3.0 - fault.remaining_to_hover_sec) / 3.0) * 50)
      );
      shSummary = `FAULT_FLY_GRACE (0–3s MONITORING) — Suspect ${fault.suspect_drone ?? '?'} (${fault.reason ?? 'fault'}) · Hover in ${fault.remaining_to_hover_sec.toFixed(1)}s · Kill in ${fault.remaining_to_kill_sec.toFixed(1)}s`;
    } else if (shFsm === 'FAULT_HOVER_WAIT' && fault) {
      shBannerTone = 'border-orange-400 bg-orange-50 text-orange-950';
      shBarColor = 'bg-orange-600';
      shProgressPct = Math.min(
        100,
        50 + Math.max(0, ((3.0 - fault.remaining_to_kill_sec) / 3.0) * 50)
      );
      shSummary = `FAULT_HOVER_WAIT (3–6s KILL COUNTDOWN) — Holding stationary · Killing ${fault.suspect_drone ?? '?'} in ${fault.remaining_to_kill_sec.toFixed(1)}s`;
    } else if (shFsm === 'KILL_AND_CLEAR') {
      shBannerTone = 'border-rose-300 bg-rose-50 text-rose-950';
      shBarColor = 'bg-[#E11D48]';
      shProgressPct = 100;
      const lastEv =
        swarmState?.evicted_drones?.[swarmState.evicted_drones.length - 1];
      shSummary = `KILL_AND_CLEAR — Evicted ${lastEv?.drone_id ?? 'drone'} (${lastEv?.reason ?? 'timeout'}) · Holding survivors until floor clearance`;
    } else if (shFsm === 'LEVEL_Z') {
      shBannerTone = 'border-indigo-200 bg-indigo-50/80 text-indigo-950';
      shBarColor = 'bg-indigo-600';
      shProgressPct = Math.round(form.reconfig_progress * 100);
      shSummary = `LEVEL_Z (${shProgressPct}%) — Aligning ${activeCount} surviving drones to flat z_base = ${form.z_base.toFixed(2)} m`;
    } else if (shFsm === 'RECONFIG_XY') {
      shBannerTone = 'border-sky-300 bg-sky-50/90 text-sky-950';
      shBarColor = 'bg-[#0284C7]';
      shProgressPct = Math.round(form.reconfig_progress * 100);
      shSummary = isLineForm
        ? `RECONFIG_XY (${shProgressPct}%) — Non-crossing line contraction L: ${curLen.toFixed(2)} → ${tgtLen.toFixed(2)} m (d = ${spacingM.toFixed(2)} m) · Δφ = ${form.angular_spacing_deg.toFixed(0)}°`
        : `RECONFIG_XY (${shProgressPct}%) — Non-crossing polar shrink R: ${form.current_radius.toFixed(2)} → ${form.target_radius.toFixed(2)} m · Δθ = ${form.angular_spacing_deg.toFixed(0)}°`;
    } else if (shFsm === 'WAITING_ODOM') {
      shBannerTone = 'border-slate-300 bg-slate-50 text-slate-800';
      shBarColor = 'bg-slate-400';
      const missing = swarmState?.missing_odom_drones ?? [];
      shSummary =
        missing.length > 0
          ? `AWAITING ODOM — Waiting for localization odometry from [${missing.join(', ')}]`
          : 'AWAITING ODOM — Waiting for all drone ArUco odometry streams';
    } else if (shFsm === 'READY_TO_START') {
      shBannerTone = 'border-emerald-300 bg-emerald-50/90 text-emerald-950';
      shBarColor = 'bg-emerald-500';
      shSummary = `READY TO START — All ${activeCount} drones localized & idle on floor pads · Click Start Swarm to launch TAKEOFF`;
    } else if (shFsm === 'SINGLE_LAND_HOLD') {
      shBannerTone = 'border-sky-300 bg-sky-50/90 text-sky-950';
      shBarColor = 'bg-[#0284C7]';
      shSummary = `SINGLE_LAND_HOLD — Soft-landing ${swarmState?.landing_drone ?? 'drone'} vertically while surviving ${Math.max(0, activeCount - 1)} drones hold hover`;
    } else if (shFsm === 'OBSTACLE_HOLD') {
      shBannerTone = 'border-rose-400 bg-rose-100 text-rose-950';
      shBarColor = 'bg-[#E11D48]';
      const holdList = swarmState?.obstacle_hold_drones ?? [];
      shSummary = `OBSTACLE_HOLD — ${holdList.join(', ') || 'Airborne obstacle'} did not confirm floor clearance · 2D XY collision pillar active`;
    } else if (shFsm === 'DEGRADED_HOVER') {
      shBannerTone = 'border-amber-300 bg-amber-50/80 text-amber-950';
      shBarColor = 'bg-amber-600';
      shSummary = `DEGRADED_HOVER — Single surviving drone (${swarmState?.active_drones?.[0] ?? '1/1'}) holding permanent centroid (${form.center_xy[0].toFixed(2)}, ${form.center_xy[1].toFixed(2)}, ${form.z_base.toFixed(2)} m)`;
    } else if (shFsm === 'GLOBAL_FAILSAFE') {
      shBannerTone = 'border-rose-400 bg-rose-100 text-rose-950';
      shBarColor = 'bg-[#E11D48]';
      shSummary = swarmState?.estop_active
        ? 'GLOBAL_FAILSAFE — REMOTE E-STOP LATCHED · Active setpoints halted across all drones'
        : 'GLOBAL_FAILSAFE — Correlated multi-drone drop or emergency stop engaged';
    } else if (shFsm === 'LAND') {
      shBannerTone = 'border-sky-300 bg-sky-50/90 text-sky-950';
      shBarColor = 'bg-[#0284C7]';
      shSummary = `LAND — Monotonic velocity-limited zero-bounce descent (<= 0.32 m/s · ${activeCount} active drones)`;
    } else if (shFsm === 'COMPLETED') {
      shBannerTone = 'border-emerald-300 bg-emerald-50/90 text-emerald-950';
      shBarColor = 'bg-emerald-600';
      shSummary = 'COMPLETED — Swarm safely landed and disarmed';
    } else {
      shBarColor = 'bg-emerald-500';
      shSummary = isLineForm
        ? `${shFsm} — Active Line ${activeCount}/${totalCount} Drones · L = ${curLen.toFixed(2)} m (target ${tgtLen.toFixed(2)} m, d = ${spacingM.toFixed(2)} m) · Δφ = ${form.angular_spacing_deg.toFixed(0)}°`
        : `${shFsm} — Active Ring ${activeCount}/${totalCount} Drones · R = ${form.current_radius.toFixed(2)} m (target ${form.target_radius.toFixed(2)} m) · Δθ = ${form.angular_spacing_deg.toFixed(0)}°`;
    }
  }

  return (
    <div className="mx-auto max-w-[1920px] space-y-1.5 px-3.5 pt-2">
      {sourceMode === 'live' && !wsConnected && (
        <div className="flex items-center justify-between rounded-lg border border-rose-300 bg-rose-50 px-3.5 py-2 text-xs text-rose-900 shadow-sm">
          <div className="flex items-center gap-2 font-semibold">
            <ShieldAlert className="h-4 w-4 text-[#E11D48]" />
            <span>
              LIVE ROS WEBSOCKET DISCONNECTED — Awaiting real ROS 2 data from{' '}
              <code className="rounded bg-rose-100 px-1 font-mono">
                websocket_server
              </code>
              . All unreceived telemetry displays NA.
            </span>
          </div>
        </div>
      )}

      {sourceMode === 'live' && wsConnected && !estopAllowlisted && (
        <div className="flex items-center justify-between rounded-lg border border-amber-300 bg-amber-50 px-3.5 py-2 text-xs text-amber-900 shadow-sm">
          <div className="flex items-center gap-2 font-semibold">
            <ShieldAlert className="h-4 w-4 text-amber-600" />
            <span>
              SAFETY WARNING: Mapped E-Stop endpoint{' '}
              <code className="rounded bg-amber-100 px-1 font-mono">
                {estopBinding.targetTemplate}
              </code>{' '}
              is not yet marked publishable in{' '}
              <code className="rounded bg-amber-100 px-1 font-mono">
                publish_allowlist
              </code>
              . Launch via <code className="font-mono">ground_control.launch.py</code>.
            </span>
          </div>
        </div>
      )}

      {shFsm && form && (
        <div
          className={`overflow-hidden rounded-xl border px-3.5 py-2 text-xs shadow-studio ${shBannerTone}`}
        >
          <div className="flex flex-wrap items-center justify-between gap-2">
            <div className="flex flex-wrap items-center gap-2">
              <span className="rounded-md bg-[#0F172A] px-2 py-0.5 font-mono text-[10px] font-extrabold tracking-wide text-white">
                {shFsm}
              </span>
              <span className="font-semibold">{shSummary}</span>
              {fault?.early_proximity_triggered && (
                <span className="animate-pulse rounded-full border border-rose-300 bg-[#E11D48] px-2 py-0.5 font-mono text-[10px] font-extrabold text-white">
                  ⚠ EARLY PROXIMITY GUARD (&lt;0.45m)
                </span>
              )}
            </div>

            <div className="flex flex-wrap items-center gap-1.5">
              {swarmState && swarmState.evicted_drones.length > 0 && (
                <span className="rounded border border-slate-300 bg-slate-100 px-2 py-0.5 font-mono text-[10px] font-bold text-slate-700">
                  Evicted:{' '}
                  {swarmState.evicted_drones.map((e) => e.drone_id).join(', ')}
                </span>
              )}
              {shFsm === 'GLOBAL_FAILSAFE' && (
                <button
                  type="button"
                  onClick={requestSessionRestart}
                  className="flex items-center gap-1 rounded-md border border-rose-300 bg-white px-2.5 py-0.5 text-[11px] font-bold text-[#E11D48] hover:bg-rose-50 transition"
                >
                  <RotateCcw className="h-3 w-3" />
                  <span>Restart Sim / Reset Session</span>
                </button>
              )}
              {(shFsm === 'FAULT_FLY_GRACE' || shFsm === 'FAULT_HOVER_WAIT') &&
                fault?.suspect_drone && (
                  <>
                    <button
                      type="button"
                      onClick={() =>
                        void killOrEvictDrone(
                          fault.suspect_drone!,
                          'operator_kill_now'
                        )
                      }
                      className="rounded-md bg-[#E11D48] px-2.5 py-1 text-[11px] font-bold text-white shadow-xs hover:bg-rose-700 transition"
                    >
                      Kill Now ({fault.suspect_drone})
                    </button>
                    <button
                      type="button"
                      onClick={() =>
                        void cancelActiveFault(fault.suspect_drone!)
                      }
                      className="rounded-md border border-emerald-400 bg-emerald-600 px-2.5 py-1 text-[11px] font-bold text-white shadow-xs hover:bg-emerald-700 transition"
                    >
                      Cancel Fault
                    </button>
                  </>
                )}
            </div>
          </div>

          <div className="mt-1.5 h-1.5 w-full overflow-hidden rounded-full bg-slate-200/80">
            <div
              className={`h-full rounded-full transition-all duration-150 ${shBarColor}`}
              style={{ width: `${Math.max(4, Math.min(100, shProgressPct))}%` }}
            />
          </div>
        </div>
      )}

      {commandBanner && (
        <div
          className={`flex items-center justify-between rounded-lg border px-3.5 py-2 text-xs shadow-sm ${
            commandBanner.ok
              ? commandBanner.isEStop
                ? 'border-rose-300 bg-rose-50 text-rose-900'
                : 'border-emerald-300 bg-emerald-50 text-emerald-900'
              : 'border-rose-400 bg-rose-100 text-rose-950'
          }`}
        >
          <div className="flex items-center gap-2">
            {commandBanner.ok ? (
              <CheckCircle2
                className={`h-4 w-4 ${
                  commandBanner.isEStop ? 'text-[#E11D48]' : 'text-emerald-600'
                }`}
              />
            ) : (
              <OctagonAlert className="h-4 w-4 text-[#E11D48]" />
            )}
            <span className="font-bold">{commandBanner.title}:</span>
            <span className="font-mono">{commandBanner.detail}</span>
          </div>
          <div className="flex items-center gap-2">
            {commandBanner.isEStop && (
              <button
                type="button"
                onClick={requestSessionRestart}
                className="flex items-center gap-1 rounded-md border border-rose-300 bg-white px-2.5 py-1 text-[11px] font-bold text-[#E11D48] hover:bg-rose-50 transition"
              >
                <RotateCcw className="h-3 w-3" />
                <span>Restart Sim / Reset Session</span>
              </button>
            )}
            <button
              type="button"
              onClick={dismissCommandBanner}
              className="rounded px-2 py-0.5 text-[11px] font-semibold hover:bg-black/5"
            >
              Dismiss
            </button>
          </div>
        </div>
      )}
    </div>
  );
};
