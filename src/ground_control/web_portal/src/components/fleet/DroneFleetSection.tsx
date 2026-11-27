import React, { useEffect, useState } from 'react';
import {
  BatteryCharging,
  Compass,
  Cpu,
  LayoutGrid,
  PowerOff,
  Radio,
  Table2,
} from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import type { DroneLiveSnapshot } from '../../types/swarm';

function formatCountdown(sec: number): string {
  const s = Math.max(0, Math.floor(sec));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${String(r).padStart(2, '0')}`;
}

function getBatteryBarColor(pct: number): string {
  if (pct < SAFETY_THRESHOLDS.batteryCritPct) return 'bg-[#E11D48]';
  if (pct < SAFETY_THRESHOLDS.batteryWarnPct) return 'bg-amber-500';
  return 'bg-emerald-500';
}

function getDriftBadgeClasses(errM: number): string {
  if (errM < SAFETY_THRESHOLDS.driftGoodMaxM) {
    return 'bg-emerald-50 text-emerald-700 border-emerald-200';
  }
  if (errM <= SAFETY_THRESHOLDS.driftWarnMaxM) {
    return 'bg-amber-50 text-amber-700 border-amber-200';
  }
  return 'bg-rose-50 text-rose-700 border-rose-200';
}

const GuardedDisarmButton: React.FC<{
  droneIndex: number;
  armed: boolean;
  compact?: boolean;
}> = ({ droneIndex, armed, compact = false }) => {
  const executeCommand = useSwarmStore((s) => s.executeCommand);
  const [confirming, setConfirming] = useState(false);

  useEffect(() => {
    if (!confirming) return;
    const t = window.setTimeout(() => setConfirming(false), 2800);
    return () => window.clearTimeout(t);
  }, [confirming]);

  const handleClick = () => {
    if (!confirming) {
      setConfirming(true);
      return;
    }
    setConfirming(false);
    void executeCommand('per_drone_disarm', droneIndex);
  };

  return (
    <button
      type="button"
      onClick={handleClick}
      className={`inline-flex items-center gap-1 rounded-md border font-bold transition ${
        compact ? 'px-2 py-0.5 text-[10px]' : 'px-2.5 py-1 text-[11px]'
      } ${
        confirming
          ? 'border-rose-500 bg-[#E11D48] text-white animate-pulse'
          : armed
            ? 'border-rose-200 bg-rose-50 text-rose-700 hover:bg-rose-100'
            : 'border-slate-200 bg-slate-50 text-slate-500 hover:bg-slate-100'
      }`}
    >
      <PowerOff className="h-3 w-3" />
      <span>{confirming ? 'Confirm Kill?' : 'Disarm'}</span>
    </button>
  );
};

const AxisMiniBar: React.FC<{ axis: string; deltaM: number }> = ({
  axis,
  deltaM,
}) => {
  const absCm = Math.abs(deltaM * 100);
  const widthPct = Math.min(100, (absCm / 20) * 100);
  const color =
    absCm > 15 ? '#E11D48' : absCm > 5 ? '#D97706' : '#059669';

  return (
    <div className="flex items-center gap-1.5 text-[10px]">
      <span className="w-4 font-mono font-bold text-[#475569]">{axis}</span>
      <div className="h-1.5 flex-1 overflow-hidden rounded-full bg-[#E8F1FB]">
        <div
          className="h-full rounded-full transition-all duration-150"
          style={{ width: `${widthPct}%`, backgroundColor: color }}
        />
      </div>
      <span className="w-12 text-right font-mono tabular-nums text-[#0F172A]">
        {deltaM >= 0 ? '+' : ''}
        {(deltaM * 100).toFixed(1)}
      </span>
    </div>
  );
};

const DroneTelemetryCard: React.FC<{
  drone: DroneLiveSnapshot;
  index: number;
}> = ({ drone, index }) => {
  return (
    <div className="relative flex flex-col justify-between overflow-hidden rounded-xl border border-[#D6E6F7] bg-white p-3 shadow-studio">
      {/* Identity Color Top Accent Stripe */}
      <div
        className="absolute inset-x-0 top-0 h-1"
        style={{ backgroundColor: drone.color }}
      />

      {/* Header Row */}
      <div className="mt-0.5 flex items-center justify-between gap-2">
        <div className="flex items-center gap-1.5 min-w-0">
          <span
            className="h-2.5 w-2.5 shrink-0 rounded-full"
            style={{ backgroundColor: drone.color }}
          />
          <span className="truncate font-mono text-xs font-extrabold text-[#0F172A]">
            {drone.namespace}
          </span>
          <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] font-semibold text-[#475569]">
            Tag #{drone.arucoId}
          </span>
        </div>

        <div className="flex items-center gap-1">
          <span
            className={`rounded-full border px-2 py-0.2 text-[10px] font-bold ${
              drone.armed
                ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                : 'border-slate-200 bg-slate-100 text-slate-600'
            }`}
          >
            {drone.armed ? 'ARMED' : 'DISARMED'}
          </span>
          <span
            className={`rounded-full border px-2 py-0.2 font-mono tabular-nums text-[10px] font-bold ${
              drone.locLost
                ? 'border-rose-300 bg-rose-100 text-rose-800 animate-pulse'
                : 'border-emerald-200 bg-emerald-50 text-emerald-700'
            }`}
          >
            {drone.locLost ? 'LOC LOST' : `${drone.locHz.toFixed(0)} Hz`}
          </span>
        </div>
      </div>

      {/* Battery & 7.5 min Flight Window */}
      <div className="mt-2.5 rounded-lg border border-[#E6F0FA] bg-[#F8FBFF] px-2.5 py-1.5">
        <div className="flex items-center justify-between text-[11px]">
          <span className="flex items-center gap-1 font-semibold text-[#475569]">
            <BatteryCharging className="h-3.5 w-3.5 text-[#0284C7]" />
            <span className="font-mono tabular-nums font-bold text-[#0F172A]">
              {drone.batteryV.toFixed(2)} V
            </span>
            <span className="font-mono tabular-nums text-[10px]">
              ({drone.batteryPct}%)
            </span>
          </span>
          <span className="font-mono tabular-nums text-[10px] font-semibold text-[#475569]">
            Win {formatCountdown(drone.flightRemainingSec)}
          </span>
        </div>
        <div className="mt-1 h-1.5 w-full overflow-hidden rounded-full bg-slate-200">
          <div
            className={`h-full rounded-full ${getBatteryBarColor(drone.batteryPct)}`}
            style={{ width: `${drone.batteryPct}%` }}
          />
        </div>
      </div>

      {/* Coordinates Table: Actual vs Target & Yaw */}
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
          {drone.position.x.toFixed(2)}
        </div>
        <div className="font-semibold text-[#0F172A]">
          {drone.position.y.toFixed(2)}
        </div>
        <div className="font-semibold text-[#0F172A]">
          {drone.position.z.toFixed(2)}
        </div>

        <div className="text-left font-sans text-[#475569]">Tgt</div>
        <div className="text-[#475569]">
          {drone.targetPosition.x.toFixed(2)}
        </div>
        <div className="text-[#475569]">
          {drone.targetPosition.y.toFixed(2)}
        </div>
        <div className="text-[#475569]">
          {drone.targetPosition.z.toFixed(2)}
        </div>
      </div>

      {/* Per-Axis Drift Breakdown (cm) */}
      <div className="mt-2 space-y-1">
        <div className="flex items-center justify-between text-[10px]">
          <span className="font-semibold text-[#475569]">
            3D Drift Error (cm)
          </span>
          <span
            className={`rounded border px-1.5 py-0.2 font-mono tabular-nums font-bold ${getDriftBadgeClasses(
              drone.drift3dM
            )}`}
          >
            {(drone.drift3dM * 100).toFixed(1)} cm
          </span>
        </div>
        <AxisMiniBar axis="ΔX" deltaM={drone.driftDelta.x} />
        <AxisMiniBar axis="ΔY" deltaM={drone.driftDelta.y} />
        <AxisMiniBar axis="ΔZ" deltaM={drone.driftDelta.z} />
      </div>

      {/* Footer: Yaw + Closed-Loop Control Output + Guarded Disarm */}
      <div className="mt-2.5 flex items-center justify-between gap-1 border-t border-[#E8F1FB] pt-2">
        <div className="min-w-0 text-[10px] text-[#475569]">
          <div className="flex items-center gap-1 font-mono tabular-nums">
            <Compass className="h-3 w-3 text-[#0284C7]" />
            <span>ψ {drone.yawDeg.toFixed(0)}°</span>
          </div>
          <div className="truncate font-mono tabular-nums text-[9px] text-[#475569]">
            <Cpu className="mr-0.5 inline h-2.5 w-2.5 text-slate-400" />
            {drone.rcPwm
              ? `PWM ${drone.rcPwm.roll}/${drone.rcPwm.pitch}/${drone.rcPwm.throttle}`
              : `v=(${drone.cmdVel.x.toFixed(1)},${drone.cmdVel.y.toFixed(1)},${drone.cmdVel.z.toFixed(1)})`}
          </div>
        </div>

        <GuardedDisarmButton droneIndex={index} armed={drone.armed} />
      </div>
    </div>
  );
};

const CompactDroneTable: React.FC<{ drones: DroneLiveSnapshot[] }> = ({
  drones,
}) => {
  return (
    <div className="overflow-x-auto rounded-xl border border-[#D6E6F7] bg-white shadow-studio">
      <table className="w-full border-collapse text-left text-xs">
        <thead>
          <tr className="border-b border-[#D6E6F7] bg-[#F8FBFF] text-[10px] font-bold uppercase tracking-wider text-[#475569]">
            <th className="px-3 py-2">Drone / Tag</th>
            <th className="px-2.5 py-2">State</th>
            <th className="px-2.5 py-2">Loc Rate</th>
            <th className="px-2.5 py-2">Battery / Win</th>
            <th className="px-2.5 py-2">Actual (X, Y, Z) m</th>
            <th className="px-2.5 py-2">Target (X*, Y*, Z*) m</th>
            <th className="px-2.5 py-2">Yaw</th>
            <th className="px-2.5 py-2">3D Err & Axis (cm)</th>
            <th className="px-2.5 py-2">Control Out</th>
            <th className="px-3 py-2 text-right">Override</th>
          </tr>
        </thead>
        <tbody className="divide-y divide-[#EFF5FC] font-mono tabular-nums text-[11px]">
          {drones.map((d, idx) => (
            <tr key={d.id} className="hover:bg-[#F8FBFF]">
              <td className="px-3 py-2 font-sans">
                <div className="flex items-center gap-2">
                  <span
                    className="h-3 w-1.5 rounded-full"
                    style={{ backgroundColor: d.color }}
                  />
                  <span className="font-mono font-bold text-[#0F172A]">
                    {d.namespace}
                  </span>
                  <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] text-[#475569]">
                    #{d.arucoId}
                  </span>
                </div>
              </td>
              <td className="px-2.5 py-2 font-sans">
                <span
                  className={`rounded-full border px-2 py-0.5 text-[10px] font-bold ${
                    d.armed
                      ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                      : 'border-slate-200 bg-slate-100 text-slate-600'
                  }`}
                >
                  {d.armed ? 'ARMED' : 'DISARMED'}
                </span>
              </td>
              <td className="px-2.5 py-2">
                <span
                  className={`rounded border px-1.5 py-0.5 text-[10px] font-bold ${
                    d.locLost
                      ? 'border-rose-300 bg-rose-100 text-rose-800'
                      : 'border-emerald-200 bg-emerald-50 text-emerald-700'
                  }`}
                >
                  {d.locLost ? 'LOC LOST' : `${d.locHz.toFixed(0)} Hz`}
                </span>
              </td>
              <td className="px-2.5 py-2">
                <div className="flex items-center gap-1.5">
                  <span className="font-bold text-[#0F172A]">
                    {d.batteryV.toFixed(2)}V
                  </span>
                  <span className="text-[10px] text-[#475569]">
                    ({d.batteryPct}% · {formatCountdown(d.flightRemainingSec)})
                  </span>
                </div>
              </td>
              <td className="px-2.5 py-2 text-[#0F172A]">
                ({d.position.x.toFixed(2)}, {d.position.y.toFixed(2)},{' '}
                {d.position.z.toFixed(2)})
              </td>
              <td className="px-2.5 py-2 text-[#475569]">
                ({d.targetPosition.x.toFixed(2)}, {d.targetPosition.y.toFixed(2)},{' '}
                {d.targetPosition.z.toFixed(2)})
              </td>
              <td className="px-2.5 py-2 text-[#0F172A]">
                {d.yawDeg.toFixed(0)}°
              </td>
              <td className="px-2.5 py-2">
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
              </td>
              <td className="px-2.5 py-2 text-[10px] text-[#475569]">
                {d.rcPwm
                  ? `${d.rcPwm.roll}/${d.rcPwm.pitch}/${d.rcPwm.throttle}`
                  : `${d.cmdVel.x.toFixed(1)},${d.cmdVel.y.toFixed(1)},${d.cmdVel.z.toFixed(1)} m/s`}
              </td>
              <td className="px-3 py-2 text-right font-sans">
                <GuardedDisarmButton
                  droneIndex={idx}
                  armed={d.armed}
                  compact
                />
              </td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
};

export const DroneFleetSection: React.FC = () => {
  const drones = useSwarmStore((s) => s.drones);
  const fleetViewOverride = useSwarmStore((s) => s.fleetViewOverride);
  const setFleetViewOverride = useSwarmStore((s) => s.setFleetViewOverride);

  const showTable =
    fleetViewOverride === 'table' ||
    (fleetViewOverride === 'auto' && drones.length > 4);

  return (
    <section className="mx-auto max-w-[1920px] px-3.5 pb-5 pt-3">
      <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <Radio className="h-4 w-4 text-[#0284C7]" />
          <h2 className="text-xs font-bold uppercase tracking-wider text-[#0F172A]">
            Swarm Fleet Telemetry & Per-Drone Overrides ({drones.length}{' '}
            {drones.length === 1 ? 'Drone' : 'Drones'})
          </h2>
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
        <CompactDroneTable drones={drones} />
      ) : (
        <div className="grid grid-cols-1 gap-2.5 sm:grid-cols-2 xl:grid-cols-4">
          {drones.map((d, idx) => (
            <DroneTelemetryCard key={d.id} drone={d} index={idx} />
          ))}
        </div>
      )}
    </section>
  );
};
