import React, { useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  OctagonAlert,
  ShieldAlert,
  SlidersHorizontal,
  X,
} from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';
import type { CheckStatus } from '../../types/validator';

function statusBadgeCls(st: CheckStatus): string {
  if (st === 'CRITICAL') return 'bg-[#E11D48] text-white';
  if (st === 'ADVISORY') return 'bg-amber-500 text-white';
  return 'bg-slate-600 text-white';
}

export const PreFlightOverrideModal: React.FC = () => {
  const overrideModal = useSwarmStore((s) => s.overrideModal);
  const snapshot = useSwarmStore((s) => s.preflightSnapshot);
  const cancelPreFlightOverride = useSwarmStore(
    (s) => s.cancelPreFlightOverride
  );
  const confirmPreFlightOverrideAndProceed = useSwarmStore(
    (s) => s.confirmPreFlightOverrideAndProceed
  );
  const openPreFlightToFirstFailure = useSwarmStore(
    (s) => s.openPreFlightToFirstFailure
  );

  const [riskAccepted, setRiskAccepted] = useState(false);
  const returnBtnRef = useRef<HTMLButtonElement | null>(null);

  useEffect(() => {
    if (!overrideModal.open) {
      setRiskAccepted(false);
      return;
    }
    setRiskAccepted(false);
    returnBtnRef.current?.focus();

    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        cancelPreFlightOverride();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [overrideModal.open, cancelPreFlightOverride]);

  if (!overrideModal.open || !overrideModal.pendingCommand) return null;

  const cmdUpper = overrideModal.pendingCommand.toUpperCase();
  const warnings = snapshot.warnings;

  const handleReturnToPreFlight = () => {
    cancelPreFlightOverride();
    openPreFlightToFirstFailure();
  };

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-rose-950/35 p-4 backdrop-blur-md"
      role="alertdialog"
      aria-modal="true"
      aria-labelledby="preflight-override-title"
      aria-describedby="preflight-override-desc"
    >
      <div className="flex max-h-[88vh] w-full max-w-2xl flex-col overflow-hidden rounded-2xl border-2 border-[#E11D48] bg-white shadow-2xl">
        {/* Coral-Red Safety Header */}
        <div className="flex items-center justify-between bg-[#E11D48] px-5 py-3.5 text-white">
          <div className="flex items-center gap-2.5">
            <span className="flex h-8 w-8 items-center justify-center rounded-lg bg-white/20">
              <ShieldAlert className="h-5 w-5" />
            </span>
            <div>
              <h2
                id="preflight-override-title"
                className="text-sm font-extrabold tracking-tight"
              >
                PRE-FLIGHT SAFETY WARNING — MANUAL OVERRIDE REQUIRED
              </h2>
              <p className="text-[11px] font-medium text-rose-100">
                Requested Command: {cmdUpper} · Verdict: {snapshot.swarm_verdict}{' '}
                ({warnings.length} active item{warnings.length === 1 ? '' : 's'})
              </p>
            </div>
          </div>
          <button
            type="button"
            onClick={cancelPreFlightOverride}
            aria-label="Close override warning"
            className="rounded-lg p-1 text-rose-100 hover:bg-white/15 hover:text-white transition"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        {/* Body */}
        <div
          id="preflight-override-desc"
          className="flex-1 space-y-3 overflow-y-auto px-5 py-4 text-xs text-[#0F172A]"
        >
          <p className="leading-relaxed text-[#334155]">
            One or more pre-flight validation checks are incomplete or outside
            nominal limits. Proceeding may compromise flight stability, overhead
            ArUco tracking lock, or inter-drone clearance.
          </p>

          {/* Categorized Active Warnings List */}
          <div className="max-h-56 space-y-1.5 overflow-y-auto rounded-xl border border-rose-200 bg-[#FFF5F7] p-3">
            {warnings.length === 0 ? (
              <div className="flex items-center gap-2 font-semibold text-rose-900">
                <AlertTriangle className="h-4 w-4 text-[#E11D48]" />
                <span>
                  Validator status is {snapshot.swarm_verdict} (warmup{' '}
                  {snapshot.warmup_pct}%). Wait for 2.5 s buffer lock or inspect
                  Pre-Flight workspace.
                </span>
              </div>
            ) : (
              warnings.map((w, idx) => (
                <div
                  key={`${w.scope}_${w.check_id}_${idx}`}
                  className="rounded-lg border border-rose-200/80 bg-white px-3 py-2 shadow-2xs"
                >
                  <div className="flex flex-wrap items-center justify-between gap-2">
                    <div className="flex items-center gap-1.5">
                      <span
                        className={`rounded px-1.5 py-0.5 font-mono text-[9px] font-extrabold ${statusBadgeCls(
                          w.status
                        )}`}
                      >
                        {w.status}
                      </span>
                      <span className="font-mono text-[11px] font-extrabold text-[#0F172A]">
                        {w.scope} · {w.check_id}
                      </span>
                    </div>
                    <span className="font-mono tabular-nums text-[10px] font-semibold text-[#475569]">
                      Measured:{' '}
                      <strong className="text-[#0F172A]">
                        {String(w.value ?? 'N/A')}{' '}
                        {w.unit !== 'ack' ? w.unit : ''}
                      </strong>{' '}
                      | Limit: {w.limit}
                    </span>
                  </div>
                  <div className="mt-1 text-[11px] text-[#334155]">
                    {w.reason}
                  </div>
                  {w.possible_cause && (
                    <div className="mt-1 rounded border border-amber-200 bg-amber-50/70 px-2 py-1 text-[10px] text-amber-950">
                      <strong className="font-extrabold">Possible Cause:</strong>{' '}
                      {w.possible_cause}
                    </div>
                  )}
                  {w.action && w.action !== 'None' && (
                    <div className="mt-1 rounded border border-sky-200 bg-sky-50/80 px-2 py-1 text-[10px] text-sky-950">
                      <strong className="font-extrabold">Fix:</strong>{' '}
                      {w.action}
                    </div>
                  )}
                </div>
              ))
            )}
          </div>

          {/* Mandatory Risk Confirmation Checkbox */}
          <label className="flex cursor-pointer items-start gap-2.5 rounded-xl border-2 border-rose-300 bg-rose-50/70 p-3 transition hover:bg-rose-50">
            <input
              type="checkbox"
              checked={riskAccepted}
              onChange={(e) => setRiskAccepted(e.target.checked)}
              className="mt-0.5 h-4 w-4 rounded accent-[#E11D48]"
            />
            <span className="text-[11px] font-bold leading-relaxed text-rose-950">
              I have verified arena safety, reviewed all active warnings listed
              above, and accept manual flight override risk (logged to Event
              Console &amp; CSV audit trail).
            </span>
          </label>
        </div>

        {/* Footer Actions */}
        <div className="flex flex-wrap items-center justify-between gap-2.5 border-t border-[#E2EDF8] bg-[#F8FBFF] px-5 py-3">
          <button
            ref={returnBtnRef}
            type="button"
            onClick={handleReturnToPreFlight}
            className="flex items-center gap-1.5 rounded-lg border border-[#0284C7] bg-white px-4 py-2 text-xs font-extrabold text-[#0284C7] shadow-2xs hover:bg-[#F0F7FF] focus:ring-2 focus:ring-[#0284C7] focus:outline-none transition"
          >
            <SlidersHorizontal className="h-3.5 w-3.5" />
            <span>Return to Pre-Flight</span>
          </button>

          <div className="flex items-center gap-2">
            <button
              type="button"
              onClick={cancelPreFlightOverride}
              className="rounded-lg border border-[#CBDCEB] bg-white px-3.5 py-2 text-xs font-bold text-[#475569] hover:bg-[#F1F6FC] transition"
            >
              Cancel
            </button>
            <button
              type="button"
              disabled={!riskAccepted}
              onClick={() => void confirmPreFlightOverrideAndProceed()}
              className="flex items-center gap-1.5 rounded-lg bg-[#E11D48] px-4 py-2 text-xs font-extrabold text-white shadow-sm ring-2 ring-rose-200 hover:bg-rose-700 disabled:cursor-not-allowed disabled:opacity-45 active:scale-[0.99] transition"
            >
              <OctagonAlert className="h-3.5 w-3.5" />
              <span>Proceed Anyway — Acknowledge Risk &amp; {cmdUpper}</span>
            </button>
          </div>
        </div>
      </div>
    </div>
  );
};
