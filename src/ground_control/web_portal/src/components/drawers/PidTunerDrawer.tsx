import React, { useEffect, useState } from 'react';
import { RefreshCw, RotateCcw, Save, SlidersHorizontal, X, Zap } from 'lucide-react';
import { DEFAULT_PID_GAINS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import type { PidGainsMap } from '../../types/swarm';

const PID_ROWS: { key: keyof PidGainsMap; label: string; hint: string }[] = [
  { key: 'kp_pos', label: 'Position P (kp_pos)', hint: 'Outer loop m -> m/s' },
  { key: 'ki_pos', label: 'Position I (ki_pos)', hint: 'Outer steady-state trim' },
  { key: 'kp_vel', label: 'Velocity P (kp_vel)', hint: 'Inner loop m/s -> m/s²' },
  { key: 'ki_vel', label: 'Velocity I (ki_vel)', hint: 'Inner drift integral' },
  { key: 'kd_vel', label: 'Velocity D (kd_vel)', hint: 'Velocity damping' },
];

const AXES = ['X', 'Y', 'Z'] as const;

export const PidTunerDrawer: React.FC = () => {
  const open = useSwarmStore((s) => s.pidDrawerOpen);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const pidGains = useSwarmStore((s) => s.pidGains);
  const pidLoading = useSwarmStore((s) => s.pidLoading);
  const pidOnlineControllers = useSwarmStore((s) => s.pidOnlineControllers);
  const pidConfigPath = useSwarmStore((s) => s.pidConfigPath);
  const pidStatusMsg = useSwarmStore((s) => s.pidStatusMsg);
  const drones = useSwarmStore((s) => s.topicConfig.drones);

  const setPidDrawerOpen = useSwarmStore((s) => s.setPidDrawerOpen);
  const loadPidGains = useSwarmStore((s) => s.loadPidGains);
  const applyPidGains = useSwarmStore((s) => s.applyPidGains);

  const [draft, setDraft] = useState<PidGainsMap>(() => structuredClone(pidGains));
  const [targetScope, setTargetScope] = useState<'all' | number>('all');

  useEffect(() => {
    setDraft(structuredClone(pidGains));
  }, [pidGains]);

  useEffect(() => {
    if (open) {
      void loadPidGains();
    }
  }, [open, loadPidGains]);

  if (!open) return null;

  const updateCell = (key: keyof PidGainsMap, axisIdx: 0 | 1 | 2, raw: string) => {
    const num = Number(raw);
    if (!Number.isFinite(num)) return;
    setDraft((prev) => {
      const nextArr: [number, number, number] = [...prev[key]] as [number, number, number];
      nextArr[axisIdx] = num;
      return { ...prev, [key]: nextArr };
    });
  };

  const targetDroneIds =
    targetScope === 'all'
      ? drones.map((_, idx) => idx + 1)
      : [targetScope];

  return (
    <div className="fixed inset-0 z-50 flex justify-end bg-slate-900/30 backdrop-blur-xs">
      <div className="flex h-full w-full max-w-xl flex-col border-l border-[#D6E6F7] bg-white shadow-2xl">
        <div className="flex items-center justify-between border-b border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3.5">
          <div className="flex items-center gap-2">
            <SlidersHorizontal className="h-4 w-4 text-[#0284C7]" />
            <div>
              <h2 className="text-sm font-bold text-[#0F172A]">
                Live Cascaded PID Tuner
              </h2>
              <p className="text-[11px] text-[#475569]">
                Replaces desktop pid_tuner_gui · live ROS 2 SetParameters + YAML save
              </p>
            </div>
          </div>
          <button
            type="button"
            onClick={() => setPidDrawerOpen(false)}
            className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB]"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <div className="flex-1 space-y-4 overflow-y-auto p-5 text-xs">
          {/* Controller Target + Discovery Status */}
          <div className="flex flex-wrap items-center justify-between gap-2 rounded-xl border border-[#D6E6F7] bg-[#F8FBFF] p-3">
            <div className="flex items-center gap-2">
              <span className="font-bold text-[#0F172A]">Target Controller:</span>
              <select
                value={targetScope}
                onChange={(e) =>
                  setTargetScope(
                    e.target.value === 'all' ? 'all' : Number(e.target.value)
                  )
                }
                className="rounded-lg border border-[#CBE0F5] bg-white px-2.5 py-1 font-mono text-xs font-bold text-[#0F172A]"
              >
                <option value="all">
                  All Active Controllers ({drones.length})
                </option>
                {drones.map((slot, idx) => (
                  <option key={slot.id} value={idx + 1}>
                    Drone {idx + 1} (/pluto_trajectory_controller_d{idx + 1})
                  </option>
                ))}
              </select>
            </div>
            <div className="flex flex-wrap items-center gap-1.5">
              <button
                type="button"
                disabled={pidLoading}
                onClick={() => void loadPidGains('live')}
                className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1 text-[11px] font-bold text-[#0284C7] hover:bg-[#EFF6FF] disabled:opacity-50"
              >
                <RefreshCw className={`h-3 w-3 ${pidLoading ? 'animate-spin' : ''}`} />
                <span>Sync Live</span>
              </button>
              <button
                type="button"
                disabled={pidLoading}
                onClick={() => void loadPidGains('yaml')}
                className="inline-flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1 text-[11px] font-bold text-[#475569] hover:bg-[#F1F6FC] disabled:opacity-50"
              >
                <span>Load YAML</span>
              </button>
            </div>
          </div>

          {/* 5x3 Cascaded Gain Grid */}
          <div className="overflow-hidden rounded-xl border border-[#D6E6F7]">
            <table className="w-full border-collapse text-left">
              <thead>
                <tr className="border-b border-[#D6E6F7] bg-[#F1F6FC] text-[10px] font-bold uppercase tracking-wider text-[#475569]">
                  <th className="px-3 py-2">Gain Parameter</th>
                  {AXES.map((ax) => (
                    <th key={ax} className="px-2 py-2 text-center">
                      {ax} Axis
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody className="divide-y divide-[#E8F1FB]">
                {PID_ROWS.map((row) => (
                  <tr key={row.key} className="bg-white hover:bg-[#FAFCFF]">
                    <td className="px-3 py-2">
                      <div className="font-bold text-[#0F172A]">{row.label}</div>
                      <div className="text-[10px] text-[#64748B]">{row.hint}</div>
                    </td>
                    {([0, 1, 2] as const).map((axIdx) => (
                      <td key={axIdx} className="px-2 py-2">
                        <input
                          type="number"
                          step={0.01}
                          value={draft[row.key][axIdx]}
                          onChange={(e) => updateCell(row.key, axIdx, e.target.value)}
                          className="w-full rounded-md border border-[#D6E6F7] bg-[#F8FBFF] px-2 py-1 text-center font-mono text-xs font-bold text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
                        />
                      </td>
                    ))}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>

          {/* Live Status Readout */}
          <div className="space-y-1.5 rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3 text-[11px]">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="font-bold text-[#475569]">Online ROS Controllers:</span>
              <span className="font-mono font-bold text-[#0F172A]">
                {sourceMode === 'mock'
                  ? `MOCK (${drones.map((_, i) => `d${i + 1}`).join(', ')})`
                  : pidOnlineControllers.length > 0
                    ? pidOnlineControllers.join(', ')
                    : 'None detected (will save YAML for next launch)'}
              </span>
            </div>
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="font-bold text-[#475569]">Persistent File:</span>
              <span className="font-mono text-[10px] text-[#0284C7]">
                {pidConfigPath || '~/.ros/pluto_trajectory_controller/pid_gains.yaml'}
              </span>
            </div>
            {pidStatusMsg && (
              <div className="mt-1 rounded-md border border-sky-200 bg-white px-2.5 py-1.5 font-mono text-[10px] text-[#0F172A]">
                {pidStatusMsg}
              </div>
            )}
          </div>
        </div>

        {/* Footer Buttons */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-t border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3">
          <button
            type="button"
            disabled={pidLoading}
            onClick={() => setDraft(structuredClone(DEFAULT_PID_GAINS))}
            className="inline-flex items-center gap-1 rounded-lg border border-[#CBDCEB] bg-white px-3 py-1.5 text-xs font-bold text-[#475569] hover:bg-[#F1F6FC] disabled:opacity-50"
          >
            <RotateCcw className="h-3.5 w-3.5" />
            <span>Reset Defaults</span>
          </button>

          <div className="flex items-center gap-2">
            <button
              type="button"
              disabled={pidLoading}
              onClick={() => void applyPidGains(draft, targetDroneIds, false)}
              className="inline-flex items-center gap-1 rounded-lg border border-[#0284C7] bg-white px-3 py-1.5 text-xs font-bold text-[#0284C7] hover:bg-[#EFF6FF] disabled:opacity-50"
            >
              <Zap className="h-3.5 w-3.5" />
              <span>Apply Live Only</span>
            </button>
            <button
              type="button"
              disabled={pidLoading}
              onClick={() => void applyPidGains(draft, targetDroneIds, true)}
              className="inline-flex items-center gap-1 rounded-lg bg-[#0284C7] px-3.5 py-1.5 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1] disabled:opacity-50"
            >
              <Save className="h-3.5 w-3.5" />
              <span>Apply &amp; Save YAML</span>
            </button>
          </div>
        </div>
      </div>
    </div>
  );
};
