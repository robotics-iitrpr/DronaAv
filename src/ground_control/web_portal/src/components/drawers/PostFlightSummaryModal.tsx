import React from 'react';
import { Award, Download, FileJson, X } from 'lucide-react';
import {
  downloadEventLogJson,
  downloadFlightCsv,
} from '../../services/flightRecorder';
import { useSwarmStore } from '../../store/swarmStore';

export const PostFlightSummaryModal: React.FC = () => {
  const open = useSwarmStore((s) => s.postFlightModalOpen);
  const summary = useSwarmStore((s) => s.postFlightSummary);
  const rows = useSwarmStore((s) => s.lastRecordedRows);
  const events = useSwarmStore((s) => s.events);
  const setPostFlightModalOpen = useSwarmStore((s) => s.setPostFlightModalOpen);

  if (!open || !summary) return null;

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/30 p-4 backdrop-blur-sm"
      role="dialog"
      aria-modal="true"
      aria-label="Post-Flight Telemetry Summary"
    >
      <div className="w-full max-w-xl overflow-hidden rounded-2xl border border-[#D6E6F7] bg-white shadow-2xl">
        <div className="flex items-center justify-between border-b border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3.5">
          <div className="flex items-center gap-2">
            <Award className="h-5 w-5 text-[#0284C7]" />
            <div>
              <h2 className="text-sm font-bold text-[#0F172A]">
                Post-Flight Telemetry & Accuracy Report
              </h2>
              <p className="text-[11px] text-[#475569]">
                {summary.mode === 'hover'
                  ? 'Hover Hold'
                  : summary.mode === 'move_x'
                    ? 'Move +X Step'
                    : summary.mode === 'line_wave'
                      ? 'Task 1: Line Formation Wave'
                      : 'Task 2: Circular Formation Wave'}{' '}
                · {summary.droneCount} Drones · {summary.sampleCount} Rows
              </p>
            </div>
          </div>
          <button
            type="button"
            onClick={() => setPostFlightModalOpen(false)}
            className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB]"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <div className="grid grid-cols-2 gap-3 p-5 sm:grid-cols-3">
          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Flight Duration
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-[#0F172A]">
              {summary.durationSec.toFixed(1)} s
            </div>
          </div>

          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Overall RMS Drift
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-emerald-600">
              {summary.rmsDriftCm !== null
                ? `${summary.rmsDriftCm.toFixed(2)} cm`
                : 'N/A'}
            </div>
          </div>

          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Peak 3D Drift
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-[#0F172A]">
              {summary.peakDriftCm !== null
                ? `${summary.peakDriftCm.toFixed(2)} cm`
                : 'N/A'}
            </div>
          </div>

          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Min Separation d_ij
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-[#0284C7]">
              {summary.minSeparationM !== null
                ? `${summary.minSeparationM.toFixed(3)} m`
                : 'N/A'}
            </div>
          </div>

          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Localization Uptime
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-emerald-600">
              {summary.localizationUptimePct !== null
                ? `${summary.localizationUptimePct.toFixed(1)}%`
                : 'N/A'}
            </div>
          </div>

          <div className="rounded-xl border border-[#E2EDF8] bg-[#F8FBFF] p-3">
            <div className="text-[10px] font-semibold uppercase text-[#475569]">
              Fault Alerts Logged
            </div>
            <div className="mt-1 font-mono tabular-nums text-lg font-extrabold text-[#0F172A]">
              {summary.totalFaultAlerts}
            </div>
          </div>
        </div>

        <div className="flex flex-wrap items-center justify-end gap-2 border-t border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3">
          <button
            type="button"
            onClick={() => downloadEventLogJson(events, summary)}
            className="flex items-center gap-1.5 rounded-lg border border-[#D6E6F7] bg-white px-3.5 py-2 text-xs font-semibold text-[#0F172A] hover:bg-[#F1F6FC]"
          >
            <FileJson className="h-4 w-4 text-[#0284C7]" />
            Download Event Log JSON
          </button>

          <button
            type="button"
            onClick={() => downloadFlightCsv(rows, summary)}
            className="flex items-center gap-1.5 rounded-lg bg-[#0284C7] px-4 py-2 text-xs font-bold text-white shadow-sm hover:bg-[#0369A1]"
          >
            <Download className="h-4 w-4" />
            Download CSV ({rows.length} rows)
          </button>
        </div>
      </div>
    </div>
  );
};
