import React, { useEffect, useRef } from 'react';
import { OctagonAlert, ShieldAlert, X } from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';

export const ArmedDroneGuardModal: React.FC = () => {
  const safetyGuard = useSwarmStore((s) => s.safetyGuard);
  const cancelSafetyGuard = useSwarmStore((s) => s.cancelSafetyGuard);
  const confirmSafetyGuardAndSwitch = useSwarmStore(
    (s) => s.confirmSafetyGuardAndSwitch
  );
  const estopTopic = useSwarmStore(
    (s) => s.topicConfig.commands.estop.targetTemplate
  );

  const cancelBtnRef = useRef<HTMLButtonElement | null>(null);

  useEffect(() => {
    if (!safetyGuard.open) return;
    cancelBtnRef.current?.focus();

    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        cancelSafetyGuard();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [safetyGuard.open, cancelSafetyGuard]);

  if (!safetyGuard.open) return null;

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/35 p-4 backdrop-blur-xs"
      role="alertdialog"
      aria-modal="true"
      aria-labelledby="armed-guard-title"
      aria-describedby="armed-guard-desc"
    >
      <div className="w-full max-w-lg overflow-hidden rounded-2xl border-2 border-[#E11D48] bg-white shadow-2xl">
        {/* Coral-Red Safety Header */}
        <div className="flex items-center justify-between bg-[#E11D48] px-5 py-3.5 text-white">
          <div className="flex items-center gap-2.5">
            <span className="flex h-8 w-8 items-center justify-center rounded-lg bg-white/20">
              <ShieldAlert className="h-5 w-5" />
            </span>
            <div>
              <h2
                id="armed-guard-title"
                className="text-sm font-extrabold tracking-tight"
              >
                Warning: Drones Are Currently ARMED
              </h2>
              <p className="text-[11px] font-medium text-rose-100">
                Active Flight Control Interlock — Live ROS 2 Mode
              </p>
            </div>
          </div>
          <button
            type="button"
            onClick={cancelSafetyGuard}
            aria-label="Cancel and keep flying"
            className="rounded-lg p-1 text-rose-100 hover:bg-white/15 hover:text-white transition"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        {/* Body */}
        <div id="armed-guard-desc" className="space-y-3.5 px-5 py-4 text-xs text-[#0F172A]">
          <p className="leading-relaxed text-[#334155]">
            You requested to switch into{' '}
            <span className="font-bold text-[#0F172A]">
              {safetyGuard.targetSummary}
            </span>{' '}
            while the following vehicle(s) are actively{' '}
            <span className="font-bold text-[#E11D48]">ARMED</span>:
          </p>

          <div className="flex flex-wrap items-center gap-1.5 rounded-xl border border-rose-200 bg-rose-50/80 px-3 py-2.5">
            {safetyGuard.armedDroneLabels.map((ns) => (
              <span
                key={ns}
                className="inline-flex items-center gap-1 rounded-md border border-rose-300 bg-white px-2 py-0.5 font-mono tabular-nums text-[11px] font-extrabold text-[#E11D48] shadow-2xs"
              >
                <span className="h-1.5 w-1.5 rounded-full bg-[#E11D48]" />
                {ns}
              </span>
            ))}
          </div>

          <div className="rounded-xl border border-rose-200 bg-[#FFF5F7] px-3.5 py-2.5 text-[11px] leading-relaxed text-rose-950">
            <strong className="font-extrabold text-[#E11D48]">
              Safety Notice:
            </strong>{' '}
            Proceeding will{' '}
            <strong>immediately dispatch a global E-Stop</strong> (
            <code className="rounded bg-rose-100 px-1 font-mono text-[10px]">
              {estopTopic}
            </code>
            ) and cut active flight setpoints before flushing telemetry buffers
            and restarting into the new mode.
          </div>
        </div>

        {/* Actions */}
        <div className="flex flex-wrap items-center justify-end gap-2.5 border-t border-[#E2EDF8] bg-[#F8FBFF] px-5 py-3">
          <button
            ref={cancelBtnRef}
            type="button"
            onClick={cancelSafetyGuard}
            className="rounded-lg border border-[#CBDCEB] bg-white px-4 py-2 text-xs font-bold text-[#0F172A] shadow-2xs hover:bg-[#F1F6FC] focus:ring-2 focus:ring-[#0284C7] focus:outline-none transition"
          >
            Cancel (Keep Flying)
          </button>
          <button
            type="button"
            onClick={confirmSafetyGuardAndSwitch}
            className="flex items-center gap-1.5 rounded-lg bg-[#E11D48] px-4 py-2 text-xs font-extrabold text-white shadow-sm ring-2 ring-rose-200 hover:bg-rose-700 active:scale-[0.99] transition"
          >
            <OctagonAlert className="h-3.5 w-3.5" />
            <span>Confirm E-Stop &amp; Switch</span>
          </button>
        </div>
      </div>
    </div>
  );
};
