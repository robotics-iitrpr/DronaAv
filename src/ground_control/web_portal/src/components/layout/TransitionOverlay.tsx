import React, { useEffect } from 'react';
import { AlertTriangle, Loader2, OctagonAlert } from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';

export const TransitionOverlay: React.FC = () => {
  const transitionState = useSwarmStore((s) => s.transitionState);
  const forceClearTransitionOverlay = useSwarmStore(
    (s) => s.forceClearTransitionOverlay
  );

  // Independent defense-in-depth watchdog ensuring the overlay can never stay stuck >4.2s
  useEffect(() => {
    if (!transitionState.active) return;
    const watchdog = window.setTimeout(() => {
      forceClearTransitionOverlay();
    }, 4200);
    return () => window.clearTimeout(watchdog);
  }, [transitionState.active, transitionState.startedAtMs, forceClearTransitionOverlay]);

  if (!transitionState.active) return null;

  const phaseBadge =
    transitionState.phase === 'stopping'
      ? 'STEP 1/3 · STOPPING'
      : transitionState.phase === 'flushing'
        ? 'STEP 2/3 · FLUSHING'
        : 'STEP 3/3 · RESTARTING';

  return (
    <div
      className="pointer-events-auto fixed inset-0 z-50 flex items-center justify-center bg-white/45 p-4 backdrop-blur-md transition-opacity duration-200 select-none"
      role="status"
      aria-live="assertive"
      aria-busy="true"
    >
      <div className="w-full max-w-md overflow-hidden rounded-2xl border-2 border-[#E11D48] bg-white shadow-2xl ring-4 ring-rose-500/15">
        {/* High-Contrast Coral Red Alert Sign Header */}
        <div className="flex items-center justify-between bg-[#E11D48] px-4 py-3 text-white">
          <div className="flex items-center gap-2">
            <span className="relative flex h-7 w-7 items-center justify-center rounded-lg bg-white/20">
              <OctagonAlert className="h-4 w-4 animate-pulse" />
            </span>
            <span className="text-xs font-extrabold tracking-wider uppercase">
              Mode Transition Safety Hold
            </span>
          </div>
          <span className="rounded-full bg-white/20 px-2.5 py-0.5 font-mono tabular-nums text-[10px] font-bold">
            {phaseBadge}
          </span>
        </div>

        {/* Crisp White & Coral-Red Wait Body */}
        <div className="space-y-3.5 px-5 py-5 text-center">
          <div className="mx-auto flex h-12 w-12 items-center justify-center rounded-full border-2 border-rose-200 bg-rose-50 text-[#E11D48]">
            <Loader2 className="h-6 w-6 animate-spin" />
          </div>

          <div className="space-y-1">
            <h2 className="text-base font-extrabold tracking-tight text-[#E11D48]">
              {transitionState.title || 'Please wait a few seconds...'}
            </h2>
            <p className="font-mono text-xs font-semibold text-[#0F172A]">
              {transitionState.detail}
            </p>
          </div>

          {/* Smooth Animated Progress Bar */}
          <div className="space-y-1.5 pt-1">
            <div className="h-2 w-full overflow-hidden rounded-full border border-rose-200 bg-rose-50">
              <div
                className="h-full rounded-full bg-gradient-to-r from-[#E11D48] to-rose-500 transition-all duration-300 ease-out"
                style={{
                  width: `${Math.max(12, Math.min(100, transitionState.progressPct))}%`,
                }}
              />
            </div>
            <div className="flex items-center justify-center gap-1.5 text-[11px] font-medium text-[#475569]">
              <AlertTriangle className="h-3 w-3 text-[#E11D48]" />
              <span>Controls locked until clean buffer flush &amp; restart complete</span>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};
