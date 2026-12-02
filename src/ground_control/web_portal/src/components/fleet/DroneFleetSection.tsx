import React, { useEffect, useState } from 'react';
import {
  Activity,
  AlertTriangle,
  ArrowDownToLine,
  BatteryCharging,
  Compass,
  Cpu,
  Crosshair,
  Gauge,
  LayoutGrid,
  Power,
  PowerOff,
  Radio,
  RotateCcw,
  Table2,
  X,
} from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { VALIDATOR_THRESHOLDS } from '../../config/validatorConfig';
import { useSwarmStore } from '../../store/swarmStore';
import type { DroneLiveSnapshot, SwarmFaultSnapshot } from '../../types/swarm';

function formatCountdown(sec: number | null): string {
  if (sec === null) return 'N/A';
  const s = Math.max(0, Math.floor(sec));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${String(r).padStart(2, '0')}`;
}

function getBatteryBarColor(
  pct: number | null,
  batteryState: 0 | 1 | 2 | null = null
): string {
  if (batteryState === 2) return 'bg-[#E11D48]';
  if (batteryState === 1) return 'bg-amber-500';
  if (pct === null) return 'bg-slate-300';
  if (pct < SAFETY_THRESHOLDS.batteryCritPct) return 'bg-[#E11D48]';
  if (pct < SAFETY_THRESHOLDS.batteryWarnPct) return 'bg-amber-500';
  return 'bg-emerald-500';
}

function getBatteryStateBadge(state: 0 | 1 | 2 | null): {
  label: string;
  classes: string;
} {
  if (state === 0) {
    return {
      label: '0 · SAFE',
      classes: 'border-emerald-200 bg-emerald-50 text-emerald-700',
    };
  }
  if (state === 1) {
    return {
      label: '1 · WARN',
      classes: 'border-amber-300 bg-amber-50 text-amber-800',
    };
  }
  if (state === 2) {
    return {
      label: '2 · CRIT',
      classes: 'animate-pulse border-rose-400 bg-rose-100 text-rose-800',
    };
  }
  return {
    label: 'STATE N/A',
    classes: 'border-slate-200 bg-slate-100 text-[#475569]',
  };
}

function formatMahConsumed(mah: number | null): string {
  if (mah === null || !Number.isFinite(mah)) return 'N/A';
  if (mah === 0) return '0 mAh';
  return mah < 10 && Math.abs(mah - Math.round(mah)) > 0.05
    ? `${mah.toFixed(1)} mAh`
    : `${Math.round(mah)} mAh`;
}

function getDriftBadgeClasses(errM: number | null): string {
  if (errM === null) {
    return 'bg-slate-100 text-[#475569] border-slate-200';
  }
  if (errM < SAFETY_THRESHOLDS.driftGoodMaxM) {
    return 'bg-emerald-50 text-emerald-700 border-emerald-200';
  }
  if (errM <= SAFETY_THRESHOLDS.driftWarnMaxM) {
    return 'bg-amber-50 text-amber-700 border-amber-200';
  }
  return 'bg-rose-50 text-rose-700 border-rose-200';
}

const ProgressiveSelfHealingBadge: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
}> = ({ drone, fault }) => {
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
        MONITORING {fault.remaining_to_hover_sec.toFixed(1)}s
      </span>
    );
  }
  return null;
};

const GuardedKillDroneControl: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
  compact?: boolean;
}> = ({ drone, fault, compact = false }) => {
  const armDrone = useSwarmStore((s) => s.armDrone);
  const landDrone = useSwarmStore((s) => s.landDrone);
  const calibrateDroneAcc = useSwarmStore((s) => s.calibrateDroneAcc);
  const alignDroneNosePlusX = useSwarmStore((s) => s.alignDroneNosePlusX);
  const killOrEvictDrone = useSwarmStore((s) => s.killOrEvictDrone);
  const cancelActiveFault = useSwarmStore((s) => s.cancelActiveFault);
  const [confirming, setConfirming] = useState(false);

  // 4.0 s auto-reset on 2-step Confirm / Cancel control
  useEffect(() => {
    if (!confirming) return;
    const t = window.setTimeout(() => setConfirming(false), 4000);
    return () => window.clearTimeout(t);
  }, [confirming]);

  if (drone.selfHealingStatus === 'EVICTED') {
    return (
      <span className="inline-flex items-center gap-1 rounded-md border border-slate-200 bg-slate-100 px-2 py-0.5 font-mono text-[10px] font-bold text-slate-500">
        ✕ Evicted
      </span>
    );
  }

  const isSuspectCountdown =
    drone.selfHealingStatus === 'SUSPECT' &&
    fault?.suspect_drone === drone.namespace &&
    (fault.stage === 'FAULT_FLY_GRACE' || fault.stage === 'FAULT_HOVER_WAIT');

  if (isSuspectCountdown) {
    return (
      <div className="inline-flex items-center gap-1">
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

  if (confirming) {
    return (
      <div className="inline-flex items-center gap-1">
        <button
          type="button"
          onClick={() => {
            setConfirming(false);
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
          onClick={() => setConfirming(false)}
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
    <div className="inline-flex flex-wrap items-center gap-1">
      {drone.armed !== true && (
        <button
          type="button"
          onClick={() => void armDrone(drone.namespace)}
          title={`Arm ${drone.namespace} (SetBool true)`}
          className={`inline-flex items-center gap-1 rounded-md border border-emerald-200 bg-emerald-50 font-bold text-emerald-700 hover:bg-emerald-100 transition ${
            compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[11px]'
          }`}
        >
          <Power className="h-3 w-3" />
          <span>Arm</span>
        </button>
      )}
      <button
        type="button"
        onClick={() => void landDrone(drone.namespace)}
        title={`Safe Land ${drone.namespace} (/${drone.namespace}_land)`}
        className={`inline-flex items-center gap-1 rounded-md border border-sky-200 bg-sky-50 font-bold text-[#0284C7] hover:bg-sky-100 transition ${
          compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[11px]'
        }`}
      >
        <ArrowDownToLine className="h-3 w-3" />
        <span>Land</span>
      </button>
      <button
        type="button"
        onClick={() => setConfirming(true)}
        title={`Disarm / Kill ${drone.namespace}`}
        className={`inline-flex items-center gap-1 rounded-md border font-bold transition ${
          compact ? 'px-2 py-0.5 text-[10px]' : 'px-2 py-1 text-[11px]'
        } ${
          drone.armed === true
            ? 'border-rose-200 bg-rose-50 text-rose-700 hover:bg-rose-100'
            : 'border-rose-200 bg-white text-rose-700 hover:bg-rose-50'
        }`}
      >
        <PowerOff className="h-3 w-3" />
        <span>Disarm</span>
      </button>
      {!compact && drone.armed !== true && (
        <>
          <button
            type="button"
            onClick={() => void calibrateDroneAcc(drone.namespace)}
            title={`Calibrate flat accelerometer on ${drone.namespace} (disarmed only)`}
            className="inline-flex items-center gap-0.5 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-1.5 py-1 text-[10px] font-bold text-[#475569] hover:bg-[#EBF4FF] hover:text-[#0284C7] transition"
          >
            <Gauge className="h-2.5 w-2.5" />
            <span>Cal ACC</span>
          </button>
          <button
            type="button"
            onClick={() => void alignDroneNosePlusX(drone.namespace)}
            title={`Align ${drone.namespace} ArUco marker nose offset to World +X`}
            className="inline-flex items-center gap-0.5 rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-1.5 py-1 text-[10px] font-bold text-[#475569] hover:bg-[#EBF4FF] hover:text-[#0284C7] transition"
          >
            <Crosshair className="h-2.5 w-2.5" />
            <span>+X</span>
          </button>
        </>
      )}
    </div>
  );
};

const ArtificialHorizonDial: React.FC<{
  rollDeg: number | null;
  pitchDeg: number | null;
  yawDeg: number | null;
}> = ({ rollDeg, pitchDeg, yawDeg }) => {
  const r = Math.max(-45, Math.min(45, rollDeg ?? 0));
  const p = Math.max(-30, Math.min(30, pitchDeg ?? 0));
  const y = yawDeg ?? 0;
  const pitchOffsetPx = (p / 30) * 12;
  const clipId = React.useId();

  return (
    <svg
      width="46"
      height="46"
      viewBox="0 0 46 46"
      className="shrink-0 rounded-full border border-[#CBDCEB] bg-[#F8FBFF] shadow-2xs"
      aria-label="Artificial Horizon Attitude Dial"
    >
      <defs>
        <clipPath id={clipId}>
          <circle cx="23" cy="23" r="18.5" />
        </clipPath>
      </defs>
      <g clipPath={`url(#${clipId})`}>
        <g transform={`rotate(${-r} 23 23) translate(0 ${pitchOffsetPx})`}>
          <rect x="-10" y="-20" width="66" height="43" fill="#BAE6FD" />
          <rect x="-10" y="23" width="66" height="43" fill="#CBD5E1" />
          <line x1="-10" y1="23" x2="56" y2="23" stroke="#0284C7" strokeWidth="1.4" />
          <line x1="17" y1="17" x2="29" y2="17" stroke="#0369A1" strokeWidth="0.9" opacity="0.65" />
          <line x1="17" y1="29" x2="29" y2="29" stroke="#334155" strokeWidth="0.9" opacity="0.65" />
        </g>
        {/* Fixed aircraft wing reticle */}
        <line x1="11" y1="23" x2="19" y2="23" stroke="#0F172A" strokeWidth="1.8" strokeLinecap="round" />
        <line x1="27" y1="23" x2="35" y2="23" stroke="#0F172A" strokeWidth="1.8" strokeLinecap="round" />
        <circle cx="23" cy="23" r="1.8" fill="#E11D48" />
      </g>
      <circle cx="23" cy="23" r="18.5" fill="none" stroke="#94A3B8" strokeWidth="1" />
      {/* Outer Yaw Compass Pointer */}
      <g transform={`rotate(${y} 23 23)`}>
        <polygon points="23,1.2 20.6,5.4 25.4,5.4" fill="#0284C7" />
      </g>
    </svg>
  );
};

const AxisMiniBar: React.FC<{ axis: string; deltaM: number | null }> = ({
  axis,
  deltaM,
}) => {
  const hasVal = deltaM !== null;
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
      <span className="w-12 text-right font-mono tabular-nums text-[#0F172A]">
        {hasVal
          ? `${deltaM! >= 0 ? '+' : ''}${(deltaM! * 100).toFixed(1)}`
          : 'N/A'}
      </span>
    </div>
  );
};

const DroneTelemetryCard: React.FC<{
  drone: DroneLiveSnapshot;
  fault: SwarmFaultSnapshot | null;
}> = ({ drone, fault }) => {
  const isEvicted = drone.selfHealingStatus === 'EVICTED';
  const armLabel = isEvicted
    ? 'EVICTED'
    : drone.armed === null
      ? 'N/A'
      : drone.armed
        ? 'ARMED'
        : 'DISARMED';
  const locLabel = isEvicted
    ? 'OFFLINE'
    : !drone.hasOdom
      ? 'N/A'
      : drone.locLost
        ? 'LOC LOST'
        : `${(drone.locHz ?? 0).toFixed(0)} Hz`;

  const controlOutText = isEvicted
    ? 'Setpoints Halted'
    : !drone.hasCmdFeedback
      ? 'N/A'
      : drone.rcPwm
        ? `PWM ${drone.rcPwm.roll}/${drone.rcPwm.pitch}/${drone.rcPwm.throttle}`
        : drone.cmdVel
          ? `v=(${drone.cmdVel.x.toFixed(1)},${drone.cmdVel.y.toFixed(1)},${drone.cmdVel.z.toFixed(1)})`
          : 'N/A';

  return (
    <div
      className={`relative flex flex-col justify-between overflow-hidden rounded-xl border p-3 shadow-studio transition ${
        isEvicted
          ? 'border-slate-300 bg-slate-50/90 opacity-75'
          : drone.selfHealingStatus === 'SUSPECT'
            ? 'border-amber-400 bg-amber-50/30 ring-1 ring-amber-300'
            : 'border-[#D6E6F7] bg-white'
      }`}
    >
      <div
        className="absolute inset-x-0 top-0 h-1"
        style={{ backgroundColor: isEvicted ? '#94A3B8' : drone.color }}
      />

      {/* Header Row */}
      <div className="mt-0.5 flex flex-wrap items-center justify-between gap-1.5">
        <div className="flex min-w-0 items-center gap-1.5">
          <span
            className="h-2.5 w-2.5 shrink-0 rounded-full"
            style={{ backgroundColor: isEvicted ? '#94A3B8' : drone.color }}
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
          {drone.slotAngleDeg !== null && !isEvicted && (
            <span className="rounded bg-sky-50 px-1.5 py-0.2 font-mono text-[10px] font-bold text-sky-800 border border-sky-200">
              {drone.slotAngleDeg.toFixed(0)}°
            </span>
          )}
          {drone.slotLineOffsetM !== null && !isEvicted && (
            <span className="rounded bg-sky-50 px-1.5 py-0.2 font-mono text-[10px] font-bold text-sky-800 border border-sky-200">
              s={drone.slotLineOffsetM >= 0 ? '+' : ''}
              {drone.slotLineOffsetM.toFixed(2)}m
            </span>
          )}
        </div>

        <div className="flex flex-wrap items-center gap-1">
          <ProgressiveSelfHealingBadge drone={drone} fault={fault} />
          {!isEvicted && (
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
              isEvicted || !drone.hasOdom
                ? 'border-slate-200 bg-slate-100 text-[#475569]'
                : drone.locLost
                  ? 'animate-pulse border-rose-300 bg-rose-100 text-rose-800'
                  : 'border-emerald-200 bg-emerald-50 text-emerald-700'
            }`}
          >
            {locLabel}
          </span>
        </div>
      </div>

      {/* Battery State, Voltage & mAh Consumed Since Armed */}
      <div className="mt-2.5 rounded-lg border border-[#E6F0FA] bg-[#F8FBFF] px-2.5 py-1.5">
        {(() => {
          const batStateBadge = getBatteryStateBadge(drone.batteryState);
          const isBatCrit =
            drone.batteryState === 2 ||
            (drone.batteryV !== null &&
              drone.batteryV < VALIDATOR_THRESHOLDS.batteryInFlightCriticalV);
          return (
            <>
              <div className="flex items-center justify-between gap-1 text-[11px]">
                <span className="flex items-center gap-1 font-semibold text-[#475569]">
                  <BatteryCharging className="h-3.5 w-3.5 text-[#0284C7]" />
                  {drone.batteryV !== null ? (
                    <>
                      <span className="font-mono tabular-nums font-bold text-[#0F172A]">
                        {drone.batteryV.toFixed(2)} V
                      </span>
                      <span className="font-mono tabular-nums text-[10px]">
                        ({drone.batteryPct}%)
                      </span>
                    </>
                  ) : (
                    <span className="font-mono font-bold text-[#475569]">
                      Battery: N/A
                    </span>
                  )}
                </span>
                <div className="flex items-center gap-1.5">
                  <span
                    className={`rounded-full border px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${batStateBadge.classes}`}
                    title="Drone BMS battery state (0=Safe, 1=Warning, 2=Critical)"
                  >
                    {batStateBadge.label}
                  </span>
                  <span className="font-mono tabular-nums text-[10px] font-semibold text-[#475569]">
                    Win {formatCountdown(drone.flightRemainingSec)}
                  </span>
                </div>
              </div>
              <div className="mt-1 h-1.5 w-full overflow-hidden rounded-full bg-slate-200">
                <div
                  className={`h-full rounded-full ${getBatteryBarColor(drone.batteryPct, drone.batteryState)}`}
                  style={{ width: `${drone.batteryPct ?? 0}%` }}
                />
              </div>
              <div className="mt-1 flex items-center justify-between font-mono tabular-nums text-[10px] text-[#475569]">
                <span>
                  Used (Arm):{' '}
                  <strong className="text-[#0F172A]">
                    {formatMahConsumed(drone.mahConsumedSinceArm)}
                  </strong>
                </span>
                <span>
                  {drone.currentMa !== null
                    ? `${(drone.currentMa / 1000).toFixed(2)}A`
                    : '—'}
                  {drone.mahDrawnTotal !== null
                    ? ` · Σ${Math.round(drone.mahDrawnTotal)}mAh`
                    : ''}
                </span>
              </div>
              {drone.armed === true && isBatCrit && (
                <div className="mt-1.5 flex items-center justify-between rounded-md border border-rose-300 bg-rose-600 px-2 py-0.5 text-[10px] font-extrabold text-white animate-pulse">
                  <span className="flex items-center gap-1">
                    <AlertTriangle className="h-3 w-3" />
                    CRITICAL BAT (
                    {drone.batteryV !== null ? `${drone.batteryV.toFixed(2)}V` : 'State 2'})
                  </span>
                  <span>SAFE LAND NOW</span>
                </div>
              )}
              {drone.armed === true && !isBatCrit && drone.batteryState === 1 && (
                <div className="mt-1.5 flex items-center justify-between rounded-md border border-amber-300 bg-amber-100 px-2 py-0.5 text-[10px] font-extrabold text-amber-900">
                  <span className="flex items-center gap-1">
                    <AlertTriangle className="h-3 w-3 text-amber-700" />
                    BATTERY WARNING (STATE 1)
                  </span>
                  <span>PREPARE LAND</span>
                </div>
              )}
            </>
          );
        })()}
      </div>

      {/* Live Attitude Horizon + 3-Axis Gyroscope & MagisV2 FC Strip */}
      <div className="mt-2 flex items-center gap-2 rounded-lg border border-[#E6F0FA] bg-[#F8FBFF] p-2">
        <ArtificialHorizonDial
          rollDeg={drone.rollDeg ?? null}
          pitchDeg={drone.pitchDeg ?? null}
          yawDeg={drone.yawDeg}
        />
        <div className="min-w-0 flex-1 space-y-1">
          <div className="flex items-center justify-between font-mono tabular-nums text-[10px]">
            <span className="font-bold text-[#0F172A]">
              R {drone.rollDeg != null ? `${drone.rollDeg >= 0 ? '+' : ''}${drone.rollDeg.toFixed(1)}°` : 'N/A'}{' '}
              · P {drone.pitchDeg != null ? `${drone.pitchDeg >= 0 ? '+' : ''}${drone.pitchDeg.toFixed(1)}°` : 'N/A'}
            </span>
            <span className="font-semibold text-[#0284C7]">
              ||a|| {drone.accNormMps2 != null ? `${drone.accNormMps2.toFixed(2)}` : '—'}
            </span>
          </div>
          <div className="flex items-center justify-between rounded bg-white px-1.5 py-0.5 font-mono tabular-nums text-[9px] text-[#334155] border border-[#E6F0FA]">
            <span className="flex items-center gap-0.5 font-bold text-[#475569]">
              <Activity className="h-2.5 w-2.5 text-[#0284C7]" />
              ω(dps)
            </span>
            <span>
              {drone.gyroDps
                ? `${drone.gyroDps.x >= 0 ? '+' : ''}${drone.gyroDps.x.toFixed(1)} / ${drone.gyroDps.y >= 0 ? '+' : ''}${drone.gyroDps.y.toFixed(1)} / ${drone.gyroDps.z >= 0 ? '+' : ''}${drone.gyroDps.z.toFixed(1)}`
                : 'N/A'}
            </span>
          </div>
          {drone.fcDiag && (
            <div className="flex flex-wrap items-center justify-between gap-1 font-mono tabular-nums text-[9px] text-[#475569]">
              <span className="rounded bg-sky-100/80 px-1 py-0.1 font-bold text-sky-900">
                {drone.fcDiag.activeModes.length > 0
                  ? drone.fcDiag.activeModes.join('+')
                  : 'ANGLE'}
              </span>
              {drone.fcDiag.cycleTimeUs !== null && (
                <span>{drone.fcDiag.cycleTimeUs}µs</span>
              )}
              {drone.fcDiag.i2cErrors !== null && (
                <span title="MagisV2 I2C counter (advisory warning only)">
                  I²C:{drone.fcDiag.i2cErrors}
                </span>
              )}
              {drone.fcDiag.motorsPwm.length >= 8 && (
                <span className="inline-flex items-end gap-0.5 h-2.5" title="Live M5–M8 PWM">
                  {drone.fcDiag.motorsPwm.slice(4, 8).map((pwm, mIdx) => {
                    const pct = Math.max(15, Math.min(100, ((pwm - 1000) / 1000) * 100));
                    return (
                      <span
                        key={mIdx}
                        className="w-1 rounded-t bg-[#0284C7]"
                        style={{ height: `${pct}%` }}
                      />
                    );
                  })}
                </span>
              )}
            </div>
          )}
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
        <div className="font-semibold text-[#0F172A]">
          {drone.position ? drone.position.x.toFixed(2) : 'N/A'}
        </div>
        <div className="font-semibold text-[#0F172A]">
          {drone.position ? drone.position.y.toFixed(2) : 'N/A'}
        </div>
        <div className="font-semibold text-[#0F172A]">
          {drone.position ? drone.position.z.toFixed(2) : 'N/A'}
        </div>

        <div className="text-left font-sans text-[#475569]">Tgt</div>
        <div className="text-[#475569]">
          {drone.targetPosition ? drone.targetPosition.x.toFixed(2) : '—'}
        </div>
        <div className="text-[#475569]">
          {drone.targetPosition ? drone.targetPosition.y.toFixed(2) : '—'}
        </div>
        <div className="text-[#475569]">
          {drone.targetPosition ? drone.targetPosition.z.toFixed(2) : '—'}
        </div>
      </div>

      {/* Per-Axis Drift Breakdown (cm) */}
      <div className="mt-2 space-y-1">
        <div className="flex items-center justify-between text-[10px]">
          <span className="font-semibold text-[#475569]">
            {isEvicted
              ? `Evicted (${drone.evictedReason ?? 'isolated'})`
              : '3D Drift Error (cm)'}
          </span>
          <span
            className={`rounded border px-1.5 py-0.2 font-mono tabular-nums font-bold ${getDriftBadgeClasses(
              drone.drift3dM
            )}`}
          >
            {drone.drift3dM !== null
              ? `${(drone.drift3dM * 100).toFixed(1)} cm`
              : 'N/A'}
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

      {/* Footer: Yaw + Control Out + 2-Step Confirmed Kill / Disarm */}
      <div className="mt-2.5 flex items-center justify-between gap-1 border-t border-[#E8F1FB] pt-2">
        <div className="min-w-0 text-[10px] text-[#475569]">
          <div className="flex items-center gap-1 font-mono tabular-nums">
            <Compass className="h-3 w-3 text-[#0284C7]" />
            <span>
              ψ{' '}
              {drone.yawDeg !== null ? `${drone.yawDeg.toFixed(0)}°` : 'N/A'}
            </span>
          </div>
          <div className="truncate font-mono tabular-nums text-[9px] text-[#475569]">
            <Cpu className="mr-0.5 inline h-2.5 w-2.5 text-slate-400" />
            {controlOutText}
          </div>
        </div>

        <GuardedKillDroneControl drone={drone} fault={fault} />
      </div>
    </div>
  );
};

const CompactDroneTable: React.FC<{
  drones: DroneLiveSnapshot[];
  fault: SwarmFaultSnapshot | null;
}> = ({ drones, fault }) => {
  return (
    <div className="overflow-x-auto rounded-xl border border-[#D6E6F7] bg-white shadow-studio">
      <table className="w-full border-collapse text-left text-xs">
        <thead>
          <tr className="border-b border-[#D6E6F7] bg-[#F8FBFF] text-[10px] font-bold uppercase tracking-wider text-[#475569]">
            <th className="px-3 py-2">Drone / Tag</th>
            <th className="px-2.5 py-2">Self-Healing / State</th>
            <th className="px-2.5 py-2">Loc Rate</th>
            <th className="px-2.5 py-2">Battery / State / mAh</th>
            <th className="px-2.5 py-2">Actual (X, Y, Z) m</th>
            <th className="px-2.5 py-2">Target (X*, Y*, Z*) m</th>
            <th className="px-2.5 py-2">Slot / Yaw</th>
            <th className="px-2.5 py-2">3D Err & Axis (cm)</th>
            <th className="px-2.5 py-2">Control Out</th>
            <th className="px-3 py-2 text-right">Override</th>
          </tr>
        </thead>
        <tbody className="divide-y divide-[#EFF5FC] font-mono tabular-nums text-[11px]">
          {drones.map((d) => {
            const isEvicted = d.selfHealingStatus === 'EVICTED';
            const armLabel = isEvicted
              ? 'EVICTED'
              : d.armed === null
                ? 'N/A'
                : d.armed
                  ? 'ARMED'
                  : 'DISARMED';
            const locLabel = isEvicted
              ? 'OFFLINE'
              : !d.hasOdom
                ? 'N/A'
                : d.locLost
                  ? 'LOC LOST'
                  : `${(d.locHz ?? 0).toFixed(0)} Hz`;
            const controlOut = isEvicted
              ? 'Setpoints Halted'
              : !d.hasCmdFeedback
                ? 'N/A'
                : d.rcPwm
                  ? `${d.rcPwm.roll}/${d.rcPwm.pitch}/${d.rcPwm.throttle}`
                  : d.cmdVel
                    ? `${d.cmdVel.x.toFixed(1)},${d.cmdVel.y.toFixed(1)},${d.cmdVel.z.toFixed(1)} m/s`
                    : 'N/A';

            return (
              <tr
                key={d.id}
                className={
                  isEvicted
                    ? 'bg-slate-50 opacity-70'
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
                        backgroundColor: isEvicted ? '#94A3B8' : d.color,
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
                    <ProgressiveSelfHealingBadge drone={d} fault={fault} />
                    {!isEvicted && (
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
                      isEvicted || !d.hasOdom
                        ? 'border-slate-200 bg-slate-100 text-[#475569]'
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
                    <div className="flex flex-wrap items-center gap-1.5">
                      <span className="font-bold text-[#0F172A]">
                        {d.batteryV.toFixed(2)}V
                      </span>
                      <span className="text-[10px] text-[#475569]">
                        ({d.batteryPct}% · {formatMahConsumed(d.mahConsumedSinceArm)})
                      </span>
                      <span
                        className={`rounded border px-1 py-0.2 text-[9px] font-bold ${
                          getBatteryStateBadge(d.batteryState).classes
                        }`}
                      >
                        {getBatteryStateBadge(d.batteryState).label}
                      </span>
                    </div>
                  ) : (
                    <span className="text-[#475569]">N/A</span>
                  )}
                </td>
                <td className="px-2.5 py-2 text-[#0F172A]">
                  {d.position
                    ? `(${d.position.x.toFixed(2)}, ${d.position.y.toFixed(2)}, ${d.position.z.toFixed(2)})`
                    : 'N/A'}
                </td>
                <td className="px-2.5 py-2 text-[#475569]">
                  {d.targetPosition
                    ? `(${d.targetPosition.x.toFixed(2)}, ${d.targetPosition.y.toFixed(2)}, ${d.targetPosition.z.toFixed(2)})`
                    : '—'}
                </td>
                <td className="px-2.5 py-2 text-[#0F172A]">
                  {d.slotAngleDeg !== null && !isEvicted
                    ? `${d.slotAngleDeg.toFixed(0)}° / `
                    : d.slotLineOffsetM !== null && !isEvicted
                      ? `s=${d.slotLineOffsetM >= 0 ? '+' : ''}${d.slotLineOffsetM.toFixed(2)}m / `
                      : ''}
                  {d.yawDeg !== null ? `${d.yawDeg.toFixed(0)}°` : 'N/A'}
                </td>
                <td className="px-2.5 py-2">
                  {d.drift3dM !== null && d.driftDelta !== null ? (
                    <>
                      <span
                        className={`mr-1.5 rounded border px-1.5 py-0.2 text-[10px] font-bold ${getDriftBadgeClasses(
                          d.drift3dM
                        )}`}
                      >
                        {(d.drift3dM * 100).toFixed(1)}cm
                      </span>
                      <span className="text-[10px] text-[#475569]">
                        Δ({(d.driftDelta.x * 100).toFixed(0)},
                        {(d.driftDelta.y * 100).toFixed(0)},
                        {(d.driftDelta.z * 100).toFixed(0)})
                      </span>
                    </>
                  ) : (
                    <span className="text-[#475569]">N/A</span>
                  )}
                </td>
                <td className="px-2.5 py-2 text-[10px] text-[#475569]">
                  {controlOut}
                </td>
                <td className="px-3 py-2 text-right font-sans">
                  <GuardedKillDroneControl drone={d} fault={fault} compact />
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
            Swarm Fleet Telemetry & Per-Drone Overrides ({activeCount}/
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
        <CompactDroneTable drones={drones} fault={fault} />
      ) : (
        <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-2 xl:grid-cols-4">
          {drones.map((d) => (
            <DroneTelemetryCard key={d.id} drone={d} fault={fault} />
          ))}
        </div>
      )}
    </section>
  );
};
