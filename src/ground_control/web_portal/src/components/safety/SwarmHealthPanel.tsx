import React from 'react';
import { Crosshair, Radar, Shield, Target } from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';

export const SwarmHealthPanel: React.FC = () => {
  const kpis = useSwarmStore((s) => s.kpis);
  const dSafe = useSwarmStore((s) => s.formationParams.dSafe);

  const rmsSeverity =
    kpis.rmsDriftCm < 5
      ? 'text-emerald-600'
      : kpis.rmsDriftCm <= 15
        ? 'text-amber-600'
        : 'text-[#E11D48]';

  const sepBreach = kpis.totalDrones >= 2 && kpis.minSeparationM < dSafe;
  const sepWarn =
    !sepBreach && kpis.totalDrones >= 2 && kpis.minSeparationM < dSafe * 1.2;

  const boundarySafe = !kpis.geofenceBreached && !kpis.fovBreached;
  const allTracked = kpis.trackedCount === kpis.totalDrones && kpis.originTagLocked;

  return (
    <div className="rounded-xl border border-[#D6E6F7] bg-white p-3 shadow-studio">
      <div className="mb-2 flex items-center justify-between">
        <h2 className="text-xs font-bold uppercase tracking-wider text-[#0F172A]">
          Swarm Health & Safety KPIs
        </h2>
        <span className="font-mono tabular-nums text-[11px] font-semibold text-[#475569]">
          Peak Err: {kpis.peakDriftCm.toFixed(1)} cm
        </span>
      </div>

      <div className="grid grid-cols-2 gap-2">
        {/* Tile 1: RMS Formation Error */}
        <div className="rounded-lg border border-[#E2EDF8] bg-[#F8FBFF] p-2.5">
          <div className="flex items-center justify-between text-[10px] font-semibold uppercase text-[#475569]">
            <span>RMS Drift Error</span>
            <Target className="h-3.5 w-3.5 text-[#0284C7]" />
          </div>
          <div
            className={`mt-1 font-mono tabular-nums text-lg font-extrabold ${rmsSeverity}`}
          >
            {kpis.rmsDriftCm.toFixed(1)} cm
          </div>
          <div className="text-[10px] text-[#475569]">
            Target &lt; 5.0 cm nominal
          </div>
        </div>

        {/* Tile 2: Min Pairwise Separation */}
        <div
          className={`rounded-lg border p-2.5 ${
            sepBreach
              ? 'border-rose-300 bg-rose-50'
              : sepWarn
                ? 'border-amber-300 bg-amber-50/70'
                : 'border-[#E2EDF8] bg-[#F8FBFF]'
          }`}
        >
          <div className="flex items-center justify-between text-[10px] font-semibold uppercase text-[#475569]">
            <span>Min Separation d_min</span>
            <Radar className="h-3.5 w-3.5 text-[#0284C7]" />
          </div>
          <div
            className={`mt-1 font-mono tabular-nums text-lg font-extrabold ${
              sepBreach
                ? 'text-[#E11D48]'
                : sepWarn
                  ? 'text-amber-600'
                  : 'text-emerald-600'
            }`}
          >
            {kpis.totalDrones >= 2 ? `${kpis.minSeparationM.toFixed(2)} m` : 'N/A'}
          </div>
          <div className="truncate font-mono text-[10px] text-[#475569]">
            {kpis.closestPairLabel} (d_safe {dSafe.toFixed(2)}m)
          </div>
        </div>

        {/* Tile 3: Geofence & Camera FOV */}
        <div
          className={`rounded-lg border p-2.5 ${
            boundarySafe
              ? 'border-[#E2EDF8] bg-[#F8FBFF]'
              : 'border-rose-300 bg-rose-50'
          }`}
        >
          <div className="flex items-center justify-between text-[10px] font-semibold uppercase text-[#475569]">
            <span>Geofence & 10ft FOV</span>
            <Shield className="h-3.5 w-3.5 text-[#0284C7]" />
          </div>
          <div
            className={`mt-1 font-mono text-base font-extrabold ${
              boundarySafe ? 'text-emerald-600' : 'text-[#E11D48]'
            }`}
          >
            {boundarySafe ? 'SAFE IN BOUNDS' : 'BREACH ALERT'}
          </div>
          <div className="truncate text-[10px] text-[#475569]">
            {kpis.breachReason ?? 'All drones inside camera frustum'}
          </div>
        </div>

        {/* Tile 4: Tracking & Origin Lock */}
        <div
          className={`rounded-lg border p-2.5 ${
            allTracked
              ? 'border-[#E2EDF8] bg-[#F8FBFF]'
              : 'border-rose-300 bg-rose-50'
          }`}
        >
          <div className="flex items-center justify-between text-[10px] font-semibold uppercase text-[#475569]">
            <span>ArUco Tracking</span>
            <Crosshair className="h-3.5 w-3.5 text-[#0284C7]" />
          </div>
          <div
            className={`mt-1 font-mono tabular-nums text-base font-extrabold ${
              allTracked ? 'text-emerald-600' : 'text-[#E11D48]'
            }`}
          >
            {kpis.trackedCount}/{kpis.totalDrones} OK (
            {kpis.localizationUptimePct.toFixed(0)}%)
          </div>
          <div className="font-mono text-[10px] text-[#475569]">
            Origin ID {SAFETY_THRESHOLDS.originArucoTagId}:{' '}
            {kpis.originTagLocked ? 'LOCKED' : 'UNSET'}
          </div>
        </div>
      </div>
    </div>
  );
};
