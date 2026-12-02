import React from 'react';
import { Crosshair, Radar, Shield, Target } from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import { fmtNum } from '../../utils/format';

export const SwarmHealthPanel: React.FC = () => {
  const kpis = useSwarmStore((s) => s.kpis);
  const dSafe = useSwarmStore((s) => s.formationParams.dSafe);

  const hasRms = kpis.rmsDriftCm !== null;
  const rmsSeverity = !hasRms
    ? 'text-[#475569]'
    : kpis.rmsDriftCm! < 5
      ? 'text-emerald-600'
      : kpis.rmsDriftCm! <= 15
        ? 'text-amber-600'
        : 'text-[#E11D48]';

  const hasSep = kpis.minSeparationM !== null;
  const sepBreach = hasSep && kpis.minSeparationM! < dSafe;
  const sepWarn =
    hasSep && !sepBreach && kpis.minSeparationM! < dSafe * 1.2;

  const boundarySafe = !kpis.geofenceBreached && !kpis.fovBreached;
  const allTracked =
    kpis.receivedAnyOdomCount > 0 &&
    kpis.trackedCount === kpis.activeDroneCount &&
    kpis.originTagLocked !== false;

  return (
    <div
      data-tour="swarm-health"
      className="rounded-xl border border-[#D6E6F7] bg-white p-3 shadow-studio"
    >
      <div className="mb-2 flex items-center justify-between">
        <h2 className="text-xs font-bold uppercase tracking-wider text-[#0F172A]">
          Swarm Health & Safety KPIs
        </h2>
        <span className="font-mono tabular-nums text-[11px] font-semibold text-[#475569]">
          Peak Err:{' '}
          <span className={kpis.peakDriftCm !== null ? 'text-[#0F172A]' : 'text-slate-400'}>
            {fmtNum(kpis.peakDriftCm, 1, ' cm')}
          </span>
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
            className={`mt-1 font-mono tabular-nums text-lg font-extrabold ${
              hasRms ? rmsSeverity : 'text-slate-400'
            }`}
          >
            {fmtNum(kpis.rmsDriftCm, 1, ' cm')}
          </div>
          <div className="text-[10px] text-[#475569]">
            {hasRms ? 'Target < 5.0 cm nominal' : 'Awaiting odom + target pose'}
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
            <div className="flex items-center gap-1">
              <span>Min Separation</span>
              <span
                title={
                  kpis.proximityMode === '2d_xy'
                    ? 'Planar horizontal separation ignoring ΔZ; excludes confirmed grounded drones <= floor threshold'
                    : '3D Euclidean separation for Line Wave'
                }
                className={`rounded border px-1 py-0.2 font-mono text-[9px] font-extrabold ${
                  kpis.proximityMode === '2d_xy'
                    ? 'border-sky-300 bg-sky-50 text-[#0284C7]'
                    : 'border-slate-300 bg-slate-100 text-slate-600'
                }`}
              >
                {kpis.proximityMode === '2d_xy' ? '2D XY' : '3D'}
              </span>
            </div>
            <Radar className="h-3.5 w-3.5 text-[#0284C7]" />
          </div>
          <div
            className={`mt-1 font-mono tabular-nums text-lg font-extrabold ${
              !hasSep
                ? 'text-slate-400'
                : sepBreach
                  ? 'text-[#E11D48]'
                  : sepWarn
                    ? 'text-amber-600'
                    : 'text-emerald-600'
            }`}
          >
            {fmtNum(kpis.minSeparationM, 2, ' m')}
          </div>
          <div className="truncate font-mono text-[10px] text-[#475569]">
            {hasSep
              ? `${kpis.closestPairLabel} (d_safe ${dSafe.toFixed(2)}m)`
              : kpis.closestPairLabel}
          </div>
        </div>

        {/* Tile 3: Geofence & Camera FOV */}
        <div
          className={`rounded-lg border p-2.5 ${
            !kpis.hasBoundaryData || boundarySafe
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
              !kpis.hasBoundaryData
                ? 'text-slate-400'
                : boundarySafe
                  ? 'text-emerald-600'
                  : 'text-[#E11D48]'
            }`}
          >
            {!kpis.hasBoundaryData
              ? 'NA'
              : boundarySafe
                ? 'SAFE IN BOUNDS'
                : 'BREACH ALERT'}
          </div>
          <div className="truncate text-[10px] text-[#475569]">
            {!kpis.hasBoundaryData
              ? 'Awaiting live odometry'
              : (kpis.breachReason ?? 'All drones inside camera frustum')}
          </div>
        </div>

        {/* Tile 4: Tracking & Origin Lock */}
        <div
          className={`rounded-lg border p-2.5 ${
            kpis.receivedAnyOdomCount === 0 || allTracked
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
              kpis.receivedAnyOdomCount === 0
                ? 'text-slate-400'
                : allTracked
                  ? 'text-emerald-600'
                  : 'text-[#E11D48]'
            }`}
          >
            {kpis.receivedAnyOdomCount === 0
              ? 'NA'
              : `${kpis.trackedCount}/${kpis.activeDroneCount} OK (${fmtNum(kpis.localizationUptimePct, 0, '%')})`}
          </div>
          <div className="font-mono text-[10px] text-[#475569]">
            {kpis.evictedCount > 0 ? (
              <span className="font-bold text-slate-600">
                {kpis.evictedCount} Evicted ·{' '}
              </span>
            ) : null}
            Origin ID {SAFETY_THRESHOLDS.originArucoTagId}:{' '}
            {kpis.originTagLocked === null
              ? 'NA'
              : kpis.originTagLocked
                ? 'LOCKED'
                : 'UNSET'}
          </div>
        </div>
      </div>
    </div>
  );
};
