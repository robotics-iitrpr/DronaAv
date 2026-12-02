import React, { useEffect, useState } from 'react';
import {
  ArrowDownToLine,
  BatteryCharging,
  CheckCircle2,
  Compass,
  Cpu,
  LayoutGrid,
  PowerOff,
  Radio,
  RotateCcw,
  ShieldAlert,
  Table2,
  X,
} from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import { fmtNum } from '../../utils/format';
import type { DroneLiveSnapshot, SwarmFaultSnapshot } from '../../types/swarm';

function formatCountdown(sec: number | null): string {
  if (sec === null || !Number.isFinite(sec)) return 'NA';
  const s = Math.max(0, Math.floor(sec));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${String(r).padStart(2, '0')}`;
}

function getBatteryBarColor(pct: number | null): string {
  if (pct === null) return 'bg-slate-300';
  if (pct < SAFETY_THRESHOLDS.batteryCritPct) return 'bg-[#E11D48]';
  if (pct < SAFETY_THRESHOLDS.batteryWarnPct) return 'bg-amber-500';
  return 'bg-emerald-500';
}

function getDriftBadgeClasses(errM: number | null): string {
  if (errM === null) {
    return 'bg-slate-100 text-slate-400 border-slate-200';
  }
  if (errM < SAFETY_THRESHOLDS.driftGoodMaxM) {
    return 'bg-emerald-50 text-emerald-700 border-emerald-200';
  }
  if (errM <= SAFETY_THRESHOLDS.driftWarnMaxM) {
    return 'bg-amber-50 text-amber-700 border-amber-200';
  }
  return 'bg-rose-50 text-rose-700 border-rose-200';
}

const LifecycleStatusBadge: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
  rawFsmState: string | null;
}> = ({ drone, fault, rawFsmState }) => {
  if (drone.selfHealingStatus === 'EVICTED') {
    return (
      <span
        className="rounded-full border border-slate-300 bg-slate-200 px-2 py-0.5 font-mono text-[10px] font-extrabold text-slate-700"
        title={drone.evictedReason ?? 'Evicted from active ring'}
      >
        ✕ EVICTED
      </span>
    );
  }
  if (drone.selfHealingStatus === 'OBSTACLE_HOLD') {
    return (
      <span className="animate-pulse rounded-full border border-rose-400 bg-[#E11D48] px-2 py-0.5 font-mono text-[10px] font-extrabold text-white">
        OBSTACLE HOLD
      </span>
    );
  }
  if (drone.selfHealingStatus === 'LANDED') {
    return (
      <span className="rounded-full border border-emerald-300 bg-emerald-50 px-2 py-0.5 font-mono text-[10px] font-extrabold text-emerald-700">
        ✓ LANDED
      </span>
    );
  }
  if (drone.selfHealingStatus === 'LANDING') {
    return (
      <span className="animate-pulse rounded-full border border-sky-400 bg-[#0284C7] px-2 py-0.5 font-mono text-[10px] font-extrabold text-white">
        LANDING
      </span>
    );
  }
  if (!drone.hasOdom) {
    return (
      <span className="rounded-full border border-slate-200 bg-slate-100 px-2 py-0.5 font-mono text-[10px] font-bold text-slate-600">
        AWAITING TELEMETRY
      </span>
    );
  }
  if (
    drone.selfHealingStatus === 'SUSPECT' &&
    fault &&
    fault.suspect_drone === drone.namespace
  ) {
    if (fault.stage === 'FAULT_HOVER_WAIT') {
      return (
        <span className="animate-pulse rounded-full border border-orange-400 bg-orange-500 px-2 py-0.5 font-mono tabular-nums text-[10px] font-extrabold text-white">
          KILLING IN {fault.remaining_to_kill_sec.toFixed(1)}s
        </span>
      );
    }
    return (
      <span className="animate-pulse rounded-full border border-amber-400 bg-amber-100 px-2 py-0.5 font-mono tabular-nums text-[10px] font-extrabold text-amber-900">
        MONITORING ({fault.remaining_to_hover_sec.toFixed(1)}s)
      </span>
    );
  }
  if (rawFsmState === 'READY_TO_START') {
    return (
      <span className="rounded-full border border-sky-300 bg-sky-50 px-2 py-0.5 font-mono text-[10px] font-extrabold text-[#0284C7]">
        READY
      </span>
    );
  }
  return (
    <span className="rounded-full border border-emerald-200 bg-emerald-50 px-2 py-0.5 font-mono text-[10px] font-bold text-emerald-700">
      ACTIVE
    </span>
  );
};

const GuardedDroneActionsControl: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
  rawFsmState: string | null;
  compact?: boolean;
}> = ({ drone, fault, rawFsmState, compact = false }) => {
  const killOrEvictDrone = useSwarmStore((s) => s.killOrEvictDrone);
  const cancelActiveFault = useSwarmStore((s) => s.cancelActiveFault);
  const landSingleDrone = useSwarmStore((s) => s.landSingleDrone);
  const confirmFloorClear = useSwarmStore((s) => s.confirmFloorClear);

  const [killConfirming, setKillConfirming] = useState(false);
  const [landConfirming, setLandConfirming] = useState(false);
  const [clearConfirming, setClearConfirming] = useState(false);

  // 4.0 s auto-reset on all 2-step Confirm / Cancel controls
  useEffect(() => {
    if (!killConfirming) return;
    const t = window.setTimeout(() => setKillConfirming(false), 4000);
    return () => window.clearTimeout(t);
  }, [killConfirming]);

  useEffect(() => {
    if (!landConfirming) return;
    const t = window.setTimeout(() => setLandConfirming(false), 4000);
    return () => window.clearTimeout(t);
  }, [landConfirming]);

  useEffect(() => {
    if (!clearConfirming) return;
    const t = window.setTimeout(() => setClearConfirming(false), 4000);
    return () => window.clearTimeout(t);
  }, [clearConfirming]);

  if (drone.selfHealingStatus === 'EVICTED') {
    return (
      <span className="inline-flex items-center gap-1 rounded-md border border-slate-200 bg-slate-100 px-2 py-0.5 font-mono text-[10px] font-bold text-slate-500">
        ✕ Evicted
      </span>
    );
  }

  if (drone.selfHealingStatus === 'LANDED') {
    return (
      <span className="inline-flex items-center gap-1 rounded-md border border-emerald-200 bg-emerald-50 px-2 py-0.5 font-mono text-[10px] font-bold text-emerald-700">
        ✓ Landed
      </span>
    );
  }

  if (drone.selfHealingStatus === 'LANDING') {
    return (
      <span className="inline-flex animate-pulse items-center gap-1 rounded-md border border-sky-300 bg-sky-50 px-2 py-0.5 font-mono text-[10px] font-bold text-[#0284C7]">
        <ArrowDownToLine className="h-3 w-3" />
        Landing...
      </span>
    );
  }

  if (drone.selfHealingStatus === 'OBSTACLE_HOLD') {
    if (clearConfirming) {
      return (
        <div className="inline-flex items-center gap-1">
          <button
            type="button"
            onClick={() => {
              setClearConfirming(false);
              void confirmFloorClear(drone.namespace);
            }}
            className={`inline-flex animate-pulse items-center gap-1 rounded-md border border-emerald-700 bg-emerald-600 font-extrabold text-white shadow-xs ${
              compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
            }`}
          >
            <CheckCircle2 className="h-3 w-3" />
            <span>Confirm Clear (4s)</span>
          </button>
          <button
            type="button"
            onClick={() => setClearConfirming(false)}
            className={`inline-flex items-center rounded-md border border-slate-300 bg-white font-semibold text-[#475569] hover:bg-slate-100 ${
              compact ? 'px-1.5 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
            }`}
          >
            <X className="h-3 w-3" />
          </button>
        </div>
      );
    }
    return (
      <button
        type="button"
        onClick={() => setClearConfirming(true)}
        className={`inline-flex items-center gap-1 rounded-md border border-amber-400 bg-amber-500 font-extrabold text-white hover:bg-amber-600 transition ${
          compact ? 'px-2 py-0.5 text-[10px]' : 'px-2.5 py-1 text-[10.5px]'
        }`}
      >
        <ShieldAlert className="h-3 w-3" />
        <span>Confirm Floor Clear</span>
      </button>
    );
  }

  const landDisabled =
    !drone.hasOdom ||
    rawFsmState === 'WAITING_ODOM' ||
    rawFsmState === 'READY_TO_START' ||
    rawFsmState === 'SINGLE_LAND_HOLD' ||
    rawFsmState === 'OBSTACLE_HOLD' ||
    rawFsmState === 'LAND' ||
    rawFsmState === 'COMPLETED' ||
    rawFsmState === 'GLOBAL_FAILSAFE';

  const isSuspectCountdown =
    drone.selfHealingStatus === 'SUSPECT' &&
    fault?.suspect_drone === drone.namespace &&
    (fault.stage === 'FAULT_FLY_GRACE' || fault.stage === 'FAULT_HOVER_WAIT');

  const landButtonEl = landConfirming ? (
    <div className="inline-flex items-center gap-1">
      <button
        type="button"
        onClick={() => {
          setLandConfirming(false);
          void landSingleDrone(drone.namespace);
        }}
        className={`inline-flex animate-pulse items-center gap-1 rounded-md border border-sky-600 bg-[#0284C7] font-extrabold text-white shadow-xs ${
          compact ? 'px-1.5 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
        }`}
      >
        <ArrowDownToLine className="h-3 w-3" />
        <span>Confirm Land?</span>
      </button>
      <button
        type="button"
        onClick={() => setLandConfirming(false)}
        title="Cancel soft land"
        className={`inline-flex items-center rounded-md border border-slate-300 bg-white font-semibold text-[#475569] hover:bg-slate-100 ${
          compact ? 'px-1 py-0.5 text-[10px]' : 'px-1.5 py-1 text-[10px]'
        }`}
      >
        <X className="h-3 w-3" />
      </button>
    </div>
  ) : (
    <button
      type="button"
      disabled={landDisabled}
      onClick={() => {
        setKillConfirming(false);
        setLandConfirming(true);
      }}
      title={
        landDisabled
          ? 'Soft Land unavailable while grounded or another drone is landing'
          : `Soft-land ${drone.namespace} vertically while survivors hold hover`
      }
      className={`inline-flex items-center gap-1 rounded-md border border-sky-300 bg-sky-50 font-bold text-sky-700 hover:bg-sky-100 disabled:cursor-not-allowed disabled:opacity-45 transition ${
        compact ? 'px-1.5 py-0.5 text-[10px]' : 'px-2 py-1 text-[10.5px]'
      }`}
    >
      <ArrowDownToLine className="h-3 w-3" />
      <span>Land</span>
    </button>
  );

  if (isSuspectCountdown) {
    return (
      <div className="inline-flex flex-wrap items-center gap-1">
        {landButtonEl}
        <button
          type="button"
          onClick={() => void killOrEvictDrone(drone.namespace, 'operator_kill_now')}
          className={`inline-flex items-center gap-1 rounded-md bg-[#E11D48] font-bold text-white hover:bg-rose-700 transition ${
            compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
          }`}
        >
          <PowerOff className="h-3 w-3" />
          <span>Kill Now</span>
        </button>
        <button
          type="button"
          onClick={() => void cancelActiveFault(drone.namespace)}
          className={`inline-flex items-center gap-0.5 rounded-md border border-emerald-300 bg-emerald-50 font-bold text-emerald-800 hover:bg-emerald-100 transition ${
            compact ? 'px-1.5 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
          }`}
          title="Cancel active fault countdown"
        >
          <RotateCcw className="h-2.5 w-2.5" />
          <span>Cancel Fault</span>
        </button>
      </div>
    );
  }

  if (killConfirming) {
    return (
      <div className="inline-flex items-center gap-1">
        <button
          type="button"
          onClick={() => {
            setKillConfirming(false);
            void killOrEvictDrone(drone.namespace, 'manual_disarm');
          }}
          className={`inline-flex items-center gap-1 rounded-md border border-rose-600 bg-[#E11D48] font-extrabold text-white shadow-xs animate-pulse ${
            compact ? 'px-2 py-0.5 text-[10px]' : 'px-2.5 py-1 text-[10px]'
          }`}
        >
          <PowerOff className="h-3 w-3" />
          <span>Confirm (4s)</span>
        </button>
        <button
          type="button"
          onClick={() => setKillConfirming(false)}
          className={`inline-flex items-center rounded-md border border-slate-300 bg-white font-semibold text-[#475569] hover:bg-slate-100 ${
            compact ? 'px-1.5 py-0.5 text-[10px]' : 'px-2 py-1 text-[10px]'
          }`}
          title="Cancel disarm"
        >
          <X className="h-3 w-3" />
          <span>Cancel</span>
        </button>
      </div>
    );
  }

  return (
    <div className="inline-flex items-center gap-1">
      {landButtonEl}
      <button
        type="button"
        onClick={() => {
          setLandConfirming(false);
          setKillConfirming(true);
        }}
        className={`inline-flex items-center gap-1 rounded-md border font-bold transition ${
          compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[10.5px]'
        } ${
          drone.armed === true
            ? 'border-rose-200 bg-rose-50 text-rose-700 hover:bg-rose-100'
            : 'border-rose-200 bg-white text-rose-700 hover:bg-rose-50'
        }`}
      >
        <PowerOff className="h-3 w-3" />
        <span>Kill</span>
      </button>
    </div>
  );
};

const AxisMiniBar: React.FC<{ axis: string; deltaM: number | null }> = ({
  axis,
  deltaM,
}) => {
  const hasVal = deltaM !== null && Number.isFinite(deltaM);
  const absCm = hasVal ? Math.abs(deltaM! * 100) : 0;
  const widthPct = hasVal ? Math.min(100, (absCm / 20) * 100) : 0;
  const color =
    absCm > 15 ? '#E11D48' : absCm > 5 ? '#D97706' : '#059669';

  return (
    <div className="flex items-center gap-1.5 text-[10px]">
      <span className="w-4 font-mono font-bold text-[#475569]">{axis}</span>
      <div className="h-1.5 flex-1 overflow-hidden rounded-full bg-[#E8F1FB]">
        {hasVal && (
          <div
            className="h-full rounded-full transition-all duration-150"
            style={{ width: `${widthPct}%`, backgroundColor: color }}
          />
        )}
      </div>
      <span
        className={`w-12 text-right font-mono tabular-nums ${
          hasVal ? 'text-[#0F172A]' : 'text-slate-400'
        }`}
      >
        {hasVal
          ? `${deltaM! >= 0 ? '+' : ''}${fmtNum(deltaM! * 100, 1)}`
          : 'NA'}
      </span>
    </div>
  );
};

const DroneTelemetryCard: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
  rawFsmState: string | null;
}> = ({ drone, fault, rawFsmState }) => {
  const isEvicted = drone.selfHealingStatus === 'EVICTED';
  const isLanded = drone.selfHealingStatus === 'LANDED';
  const isObstacleHold = drone.selfHealingStatus === 'OBSTACLE_HOLD';
  const isMutedCard = isEvicted || isLanded;

  const armLabel = isEvicted
    ? 'EVICTED'
    : isLanded
      ? 'LANDED'
      : drone.armed === null
        ? 'NA'
        : drone.armed
          ? 'ARMED'
          : 'DISARMED';

  const locLabel = isEvicted
    ? 'OFFLINE'
    : isLanded
      ? 'GROUNDED'
      : !drone.hasOdom
        ? 'NA'
        : drone.locLost
          ? 'LOC LOST'
          : `${fmtNum(drone.locHz ?? 0, 0, ' Hz')}`;

  const controlOutText = isEvicted
    ? 'Setpoints Halted'
    : isLanded
      ? 'Landed & Disarmed'
      : !drone.hasCmdFeedback
        ? 'NA'
        : drone.rcPwm
          ? `PWM ${drone.rcPwm.roll}/${drone.rcPwm.pitch}/${drone.rcPwm.throttle}`
          : drone.cmdVel
            ? `v=(${fmtNum(drone.cmdVel.x, 1)},${fmtNum(drone.cmdVel.y, 1)},${fmtNum(drone.cmdVel.z, 1)})`
            : 'NA';

  return (
    <div
      className={`relative flex flex-col justify-between overflow-hidden rounded-xl border p-3 shadow-studio transition ${
        isMutedCard
          ? 'border-slate-300 bg-slate-50/90 opacity-80'
          : isObstacleHold
            ? 'border-rose-400 bg-rose-50/40 ring-1 ring-rose-300'
            : drone.selfHealingStatus === 'SUSPECT'
              ? 'border-amber-400 bg-amber-50/30 ring-1 ring-amber-300'
              : 'border-[#D6E6F7] bg-white'
      }`}
    >
      <div
        className="absolute inset-x-0 top-0 h-1"
        style={{
          backgroundColor: isMutedCard
            ? '#94A3B8'
            : isObstacleHold
              ? '#E11D48'
              : drone.color,
        }}
      />

      {/* Header Row */}
      <div className="mt-0.5 flex flex-wrap items-center justify-between gap-1.5">
        <div className="flex min-w-0 items-center gap-1.5">
          <span
            className="h-2.5 w-2.5 shrink-0 rounded-full"
            style={{
              backgroundColor: isMutedCard
                ? '#94A3B8'
                : isObstacleHold
                  ? '#E11D48'
                  : drone.color,
            }}
          />
          <span
            className={`truncate font-mono text-xs font-extrabold ${
              isEvicted ? 'line-through text-slate-500' : 'text-[#0F172A]'
            }`}
          >
            {drone.namespace}
          </span>
          <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] font-semibold text-[#475569]">
            Tag #{drone.arucoId}
          </span>
          {drone.slotAngleDeg !== null && !isMutedCard && !isObstacleHold && (
            <span className="rounded bg-sky-50 px-1.5 py-0.2 font-mono text-[10px] font-bold text-sky-800 border border-sky-200">
              {drone.slotAngleDeg.toFixed(0)}°
            </span>
          )}
          {drone.slotLineOffsetM !== null && !isMutedCard && !isObstacleHold && (
            <span className="rounded bg-sky-50 px-1.5 py-0.2 font-mono text-[10px] font-bold text-sky-800 border border-sky-200">
              s={drone.slotLineOffsetM >= 0 ? '+' : ''}
              {drone.slotLineOffsetM.toFixed(2)}m
            </span>
          )}
        </div>

        <div className="flex flex-wrap items-center gap-1">
          <LifecycleStatusBadge
            drone={drone}
            fault={fault}
            rawFsmState={rawFsmState}
          />
          {!isMutedCard && drone.hasArmed && (
            <span
              className={`rounded-full border px-2 py-0.2 text-[10px] font-bold ${
                drone.armed === true
                  ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                  : 'border-slate-200 bg-slate-100 text-slate-600'
              }`}
            >
              {armLabel}
            </span>
          )}
          <span
            className={`rounded-full border px-2 py-0.2 font-mono tabular-nums text-[10px] font-bold ${
              isMutedCard || !drone.hasOdom || isObstacleHold
                ? 'border-slate-200 bg-slate-100 text-slate-500'
                : drone.locLost
                  ? 'animate-pulse border-rose-300 bg-rose-100 text-rose-800'
                  : 'border-emerald-200 bg-emerald-50 text-emerald-700'
            }`}
          >
            {locLabel}
          </span>
        </div>
      </div>

      {/* Battery & Flight Window */}
      <div className="mt-2.5 rounded-lg border border-[#E6F0FA] bg-[#F8FBFF] px-2.5 py-1.5">
        <div className="flex items-center justify-between text-[11px]">
          <span className="flex items-center gap-1 font-semibold text-[#475569]">
            <BatteryCharging className="h-3.5 w-3.5 text-[#0284C7]" />
            {drone.batteryV !== null ? (
              <>
                <span className="font-mono tabular-nums font-bold text-[#0F172A]">
                  {fmtNum(drone.batteryV, 2, ' V')}
                </span>
                <span className="font-mono tabular-nums text-[10px]">
                  ({fmtNum(drone.batteryPct, 0, '%')})
                </span>
              </>
            ) : (
              <span className="font-mono font-bold text-slate-400">
                Battery: NA
              </span>
            )}
          </span>
          <span
            className={`font-mono tabular-nums text-[10px] font-semibold ${
              drone.flightRemainingSec !== null ? 'text-[#475569]' : 'text-slate-400'
            }`}
          >
            Win {formatCountdown(drone.flightRemainingSec)}
          </span>
        </div>
        <div className="mt-1 h-1.5 w-full overflow-hidden rounded-full bg-slate-200">
          <div
            className={`h-full rounded-full ${getBatteryBarColor(drone.batteryPct)}`}
            style={{ width: `${drone.batteryPct ?? 0}%` }}
          />
        </div>
      </div>

      {/* Coordinates Table: Actual vs Target */}
      <div className="mt-2 grid grid-cols-4 gap-1 rounded-lg border border-[#E6F0FA] bg-white px-2 py-1.5 text-center font-mono tabular-nums text-[10px]">
        <div className="text-left font-sans font-semibold text-[#475569]">
          Axis
        </div>
        <div className="font-bold text-[#475569]">X (m)</div>
        <div className="font-bold text-[#475569]">Y (m)</div>
        <div className="font-bold text-[#475569]">Z (m)</div>

        <div className="text-left font-sans font-semibold text-[#0F172A]">
          Act
        </div>
        <div
          className={`font-semibold ${
            drone.position ? 'text-[#0F172A]' : 'text-slate-400'
          }`}
        >
          {fmtNum(drone.position?.x, 2)}
        </div>
        <div
          className={`font-semibold ${
            drone.position ? 'text-[#0F172A]' : 'text-slate-400'
          }`}
        >
          {fmtNum(drone.position?.y, 2)}
        </div>
        <div
          className={`font-semibold ${
            drone.position ? 'text-[#0F172A]' : 'text-slate-400'
          }`}
        >
          {fmtNum(drone.position?.z, 2)}
        </div>

        <div className="text-left font-sans text-[#475569]">Tgt</div>
        <div className={drone.targetPosition ? 'text-[#475569]' : 'text-slate-400'}>
          {fmtNum(drone.targetPosition?.x, 2)}
        </div>
        <div className={drone.targetPosition ? 'text-[#475569]' : 'text-slate-400'}>
          {fmtNum(drone.targetPosition?.y, 2)}
        </div>
        <div className={drone.targetPosition ? 'text-[#475569]' : 'text-slate-400'}>
          {fmtNum(drone.targetPosition?.z, 2)}
        </div>
      </div>

      {/* Per-Axis Drift Breakdown (cm) */}
      <div className="mt-2 space-y-1">
        <div className="flex items-center justify-between text-[10px]">
          <span className="font-semibold text-[#475569]">
            {isEvicted
              ? `Evicted (${drone.evictedReason ?? 'isolated'})`
              : isObstacleHold
                ? 'Obstacle Hold — 2D XY Pillar Active'
                : isLanded
                  ? 'Soft Landed — Excluded From Active Wave'
                  : '3D Drift Error (cm)'}
          </span>
          <span
            className={`rounded border px-1.5 py-0.2 font-mono tabular-nums font-bold ${getDriftBadgeClasses(
              drone.drift3dM
            )}`}
          >
            {drone.drift3dM !== null
              ? fmtNum(drone.drift3dM * 100, 1, ' cm')
              : 'NA'}
          </span>
        </div>
        <AxisMiniBar
          axis="ΔX"
          deltaM={drone.driftDelta ? drone.driftDelta.x : null}
        />
        <AxisMiniBar
          axis="ΔY"
          deltaM={drone.driftDelta ? drone.driftDelta.y : null}
        />
        <AxisMiniBar
          axis="ΔZ"
          deltaM={drone.driftDelta ? drone.driftDelta.z : null}
        />
      </div>

      {/* Footer: Yaw + Control Out + Per-Drone 2-Step Land & Kill */}
      <div className="mt-2.5 flex flex-wrap items-center justify-between gap-1.5 border-t border-[#E8F1FB] pt-2">
        <div className="min-w-0 text-[10px] text-[#475569]">
          <div className="flex items-center gap-1 font-mono tabular-nums">
            <Compass className="h-3 w-3 text-[#0284C7]" />
            <span className={drone.yawDeg !== null ? 'text-[#0F172A]' : 'text-slate-400'}>
              ψ {fmtNum(drone.yawDeg, 0, '°')}
            </span>
          </div>
          <div
            className={`truncate font-mono tabular-nums text-[9px] ${
              drone.hasCmdFeedback || isEvicted || isLanded
                ? 'text-[#475569]'
                : 'text-slate-400'
            }`}
          >
            <Cpu className="mr-0.5 inline h-2.5 w-2.5 text-slate-400" />
            {controlOutText}
          </div>
        </div>

        <GuardedDroneActionsControl
          drone={drone}
          fault={fault}
          rawFsmState={rawFsmState}
        />
      </div>
    </div>
  );
};

const CompactDroneTable: React.FC<{
  drones: DroneLiveSnapshot[];
  fault: SwarmFaultSnapshot | null;
  rawFsmState: string | null;
}> = ({ drones, fault, rawFsmState }) => {
  return (
    <div className="overflow-x-auto rounded-xl border border-[#D6E6F7] bg-white shadow-studio">
      <table className="w-full border-collapse text-left text-xs">
        <thead>
          <tr className="border-b border-[#D6E6F7] bg-[#F8FBFF] text-[10px] font-bold uppercase tracking-wider text-[#475569]">
            <th className="px-3 py-2">Drone / Tag</th>
            <th className="px-2.5 py-2">Lifecycle / State</th>
            <th className="px-2.5 py-2">Loc Rate</th>
            <th className="px-2.5 py-2">Battery / Win</th>
            <th className="px-2.5 py-2">Actual (X, Y, Z) m</th>
            <th className="px-2.5 py-2">Target (X*, Y*, Z*) m</th>
            <th className="px-2.5 py-2">Slot / Yaw</th>
            <th className="px-2.5 py-2">3D Err & Axis (cm)</th>
            <th className="px-2.5 py-2">Control Out</th>
            <th className="px-3 py-2 text-right">Actions</th>
          </tr>
        </thead>
        <tbody className="divide-y divide-[#EFF5FC] font-mono tabular-nums text-[11px]">
          {drones.map((d) => {
            const isEvicted = d.selfHealingStatus === 'EVICTED';
            const isLanded = d.selfHealingStatus === 'LANDED';
            const isObstacleHold = d.selfHealingStatus === 'OBSTACLE_HOLD';
            const isMuted = isEvicted || isLanded;

            const armLabel = isEvicted
              ? 'EVICTED'
              : isLanded
                ? 'LANDED'
                : d.armed === null
                  ? 'NA'
                  : d.armed
                    ? 'ARMED'
                    : 'DISARMED';
            const locLabel = isEvicted
              ? 'OFFLINE'
              : isLanded
                ? 'GROUNDED'
                : !d.hasOdom
                  ? 'NA'
                  : d.locLost
                    ? 'LOC LOST'
                    : fmtNum(d.locHz ?? 0, 0, ' Hz');
            const controlOut = isEvicted
              ? 'Setpoints Halted'
              : isLanded
                ? 'Landed & Disarmed'
                : !d.hasCmdFeedback
                  ? 'NA'
                  : d.rcPwm
                    ? `${d.rcPwm.roll}/${d.rcPwm.pitch}/${d.rcPwm.throttle}`
                    : d.cmdVel
                      ? `${fmtNum(d.cmdVel.x, 1)},${fmtNum(d.cmdVel.y, 1)},${fmtNum(d.cmdVel.z, 1)} m/s`
                      : 'NA';

            return (
              <tr
                key={d.id}
                className={
                  isMuted
                    ? 'bg-slate-50 opacity-75'
                    : isObstacleHold
                      ? 'bg-rose-50/40'
                      : d.selfHealingStatus === 'SUSPECT'
                        ? 'bg-amber-50/40'
                        : 'hover:bg-[#F8FBFF]'
                }
              >
                <td className="px-3 py-2 font-sans">
                  <div className="flex items-center gap-2">
                    <span
                      className="h-3 w-1.5 rounded-full"
                      style={{
                        backgroundColor: isMuted
                          ? '#94A3B8'
                          : isObstacleHold
                            ? '#E11D48'
                            : d.color,
                      }}
                    />
                    <span
                      className={`font-mono font-bold ${
                        isEvicted
                          ? 'line-through text-slate-500'
                          : 'text-[#0F172A]'
                      }`}
                    >
                      {d.namespace}
                    </span>
                    <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] text-[#475569]">
                      #{d.arucoId}
                    </span>
                  </div>
                </td>
                <td className="px-2.5 py-2 font-sans">
                  <div className="flex flex-wrap items-center gap-1">
                    <LifecycleStatusBadge
                      drone={d}
                      fault={fault}
                      rawFsmState={rawFsmState}
                    />
                    {!isMuted && d.hasArmed && (
                      <span
                        className={`rounded-full border px-2 py-0.5 text-[10px] font-bold ${
                          d.armed === true
                            ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                            : 'border-slate-200 bg-slate-100 text-slate-600'
                        }`}
                      >
                        {armLabel}
                      </span>
                    )}
                  </div>
                </td>
                <td className="px-2.5 py-2">
                  <span
                    className={`rounded border px-1.5 py-0.5 text-[10px] font-bold ${
                      isMuted || !d.hasOdom || isObstacleHold
                        ? 'border-slate-200 bg-slate-100 text-slate-500'
                        : d.locLost
                          ? 'border-rose-300 bg-rose-100 text-rose-800'
                          : 'border-emerald-200 bg-emerald-50 text-emerald-700'
                    }`}
                  >
                    {locLabel}
                  </span>
                </td>
                <td className="px-2.5 py-2">
                  {d.batteryV !== null ? (
                    <div className="flex items-center gap-1.5">
                      <span className="font-bold text-[#0F172A]">
                        {fmtNum(d.batteryV, 2, 'V')}
                      </span>
                      <span className="text-[10px] text-[#475569]">
                        ({fmtNum(d.batteryPct, 0, '%')} ·{' '}
                        {formatCountdown(d.flightRemainingSec)})
                      </span>
                    </div>
                  ) : (
                    <span className="text-slate-400">NA</span>
                  )}
                </td>
                <td className={`px-2.5 py-2 ${d.position ? 'text-[#0F172A]' : 'text-slate-400'}`}>
                  {d.position
                    ? `(${fmtNum(d.position.x, 2)}, ${fmtNum(d.position.y, 2)}, ${fmtNum(d.position.z, 2)})`
                    : 'NA'}
                </td>
                <td className={`px-2.5 py-2 ${d.targetPosition ? 'text-[#475569]' : 'text-slate-400'}`}>
                  {d.targetPosition
                    ? `(${fmtNum(d.targetPosition.x, 2)}, ${fmtNum(d.targetPosition.y, 2)}, ${fmtNum(d.targetPosition.z, 2)})`
                    : 'NA'}
                </td>
                <td className={`px-2.5 py-2 ${d.yawDeg !== null ? 'text-[#0F172A]' : 'text-slate-400'}`}>
                  {d.slotAngleDeg !== null && !isMuted && !isObstacleHold
                    ? `${d.slotAngleDeg.toFixed(0)}° / `
                    : d.slotLineOffsetM !== null && !isMuted && !isObstacleHold
                      ? `s=${d.slotLineOffsetM >= 0 ? '+' : ''}${d.slotLineOffsetM.toFixed(2)}m / `
                      : ''}
                  {fmtNum(d.yawDeg, 0, '°')}
                </td>
                <td className="px-2.5 py-2">
                  {d.drift3dM !== null && d.driftDelta !== null ? (
                    <>
                      <span
                        className={`mr-1.5 rounded border px-1.5 py-0.2 text-[10px] font-bold ${getDriftBadgeClasses(
                          d.drift3dM
                        )}`}
                      >
                        {fmtNum(d.drift3dM * 100, 1, 'cm')}
                      </span>
                      <span className="text-[10px] text-[#475569]">
                        Δ({(d.driftDelta.x * 100).toFixed(0)},
                        {(d.driftDelta.y * 100).toFixed(0)},
                        {(d.driftDelta.z * 100).toFixed(0)})
                      </span>
                    </>
                  ) : (
                    <span className="text-slate-400">NA</span>
                  )}
                </td>
                <td
                  className={`px-2.5 py-2 text-[10px] ${
                    d.hasCmdFeedback || isMuted ? 'text-[#475569]' : 'text-slate-400'
                  }`}
                >
                  {controlOut}
                </td>
                <td className="px-3 py-2 text-right font-sans">
                  <GuardedDroneActionsControl
                    drone={d}
                    fault={fault}
                    rawFsmState={rawFsmState}
                    compact
                  />
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
};

export const DroneFleetSection: React.FC = () => {
  const drones = useSwarmStore((s) => s.drones);
  const fault = useSwarmStore((s) => s.swarmState?.fault ?? null);
  const rawFsmState = useSwarmStore((s) => s.swarmState?.fsm_state ?? null);
  const activeCount = useSwarmStore((s) => s.kpis.activeDroneCount);
  const evictedCount = useSwarmStore((s) => s.kpis.evictedCount);
  const fleetViewOverride = useSwarmStore((s) => s.fleetViewOverride);
  const setFleetViewOverride = useSwarmStore((s) => s.setFleetViewOverride);

  const showTable =
    fleetViewOverride === 'table' ||
    (fleetViewOverride === 'auto' && drones.length > 4);

  return (
    <section
      data-tour="fleet-section"
      className="mx-auto max-w-[1920px] px-3.5 pb-5 pt-3"
    >
      <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
        <div className="flex flex-wrap items-center gap-2">
          <Radio className="h-4 w-4 text-[#0284C7]" />
          <h2 className="text-xs font-bold uppercase tracking-wider text-[#0F172A]">
            Swarm Fleet Telemetry & Per-Drone Controls ({activeCount}/
            {drones.length} Active)
          </h2>
          {evictedCount > 0 && (
            <span className="rounded bg-slate-200 px-2 py-0.5 font-mono text-[10px] font-bold text-slate-700">
              {evictedCount} Evicted
            </span>
          )}
          {drones.length > 4 && fleetViewOverride === 'auto' && (
            <span className="rounded bg-sky-100 px-2 py-0.5 text-[10px] font-semibold text-sky-800">
              Auto Compact Table (N={drones.length})
            </span>
          )}
        </div>

        <div className="inline-flex rounded-lg border border-[#D6E6F7] bg-white p-0.5 text-[11px] font-semibold shadow-sm">
          <button
            type="button"
            onClick={() => setFleetViewOverride('auto')}
            className={`rounded px-2 py-0.5 ${
              fleetViewOverride === 'auto'
                ? 'bg-[#0284C7] text-white'
                : 'text-[#475569] hover:text-[#0F172A]'
            }`}
          >
            Auto
          </button>
          <button
            type="button"
            onClick={() => setFleetViewOverride('cards')}
            className={`flex items-center gap-1 rounded px-2 py-0.5 ${
              fleetViewOverride === 'cards'
                ? 'bg-[#0284C7] text-white'
                : 'text-[#475569] hover:text-[#0F172A]'
            }`}
          >
            <LayoutGrid className="h-3 w-3" />
            Cards
          </button>
          <button
            type="button"
            onClick={() => setFleetViewOverride('table')}
            className={`flex items-center gap-1 rounded px-2 py-0.5 ${
              fleetViewOverride === 'table'
                ? 'bg-[#0284C7] text-white'
                : 'text-[#475569] hover:text-[#0F172A]'
            }`}
          >
            <Table2 className="h-3 w-3" />
            Table
          </button>
        </div>
      </div>

      {showTable ? (
        <CompactDroneTable
          drones={drones}
          fault={fault}
          rawFsmState={rawFsmState}
        />
      ) : (
        <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-2 xl:grid-cols-4">
          {drones.map((d) => (
            <DroneTelemetryCard
              key={d.id}
              drone={d}
              fault={fault}
              rawFsmState={rawFsmState}
            />
          ))}
        </div>
      )}
    </section>
  );
};
