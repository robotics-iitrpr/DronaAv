import React, { useEffect, useState } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  ChevronDown,
  ChevronUp,
  Network,
  XCircle,
} from 'lucide-react';
import type { CheckStatus, PipelineHealthSnapshot } from '../../types/validator';

interface PipelineHealthStripProps {
  pipeline: PipelineHealthSnapshot;
  forcedHopKey?: string | null;
  forcedHopSeq?: number;
  onSelectHop?: (hopKey: string | null) => void;
}

function hopStyle(status: CheckStatus): {
  pill: string;
  dot: string;
  icon: React.ReactNode;
} {
  if (status === 'NOMINAL') {
    return {
      pill: 'border-emerald-200 bg-emerald-50/90 text-emerald-900 hover:bg-emerald-100/80',
      dot: 'bg-emerald-500',
      icon: <CheckCircle2 className="h-3.5 w-3.5 text-emerald-600" />,
    };
  }
  if (status === 'ADVISORY' || status === 'PENDING') {
    return {
      pill: 'border-amber-300 bg-amber-50/90 text-amber-900 hover:bg-amber-100/80',
      dot: 'bg-amber-500',
      icon: <AlertTriangle className="h-3.5 w-3.5 text-amber-600" />,
    };
  }
  if (status === 'CRITICAL') {
    return {
      pill: 'border-rose-300 bg-rose-50 text-rose-950 hover:bg-rose-100/80',
      dot: 'bg-[#E11D48]',
      icon: <XCircle className="h-3.5 w-3.5 text-[#E11D48]" />,
    };
  }
  return {
    pill: 'border-slate-200 bg-slate-50 text-slate-700 hover:bg-slate-100',
    dot: 'bg-slate-400',
    icon: <Activity className="h-3.5 w-3.5 text-slate-500" />,
  };
}

export const PipelineHealthStrip: React.FC<PipelineHealthStripProps> = ({
  pipeline,
  forcedHopKey,
  forcedHopSeq,
  onSelectHop,
}) => {
  const [selectedHopKey, setSelectedHopKey] = useState<string | null>(null);

  useEffect(() => {
    if (forcedHopKey) {
      setSelectedHopKey(forcedHopKey);
    }
  }, [forcedHopKey, forcedHopSeq]);

  const hops = pipeline.hops ?? {};
  const hopEntries = Object.entries(hops);
  const activeHop = selectedHopKey ? hops[selectedHopKey] : null;

  const handleToggleHop = (key: string) => {
    const next = selectedHopKey === key ? null : key;
    setSelectedHopKey(next);
    onSelectHop?.(next);
  };

  return (
    <div
      data-tour="pipeline-strip"
      className="border-b border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2"
    >
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-1.5 text-[11px] font-extrabold uppercase tracking-wider text-[#475569]">
          <Network className="h-3.5 w-3.5 text-[#0284C7]" />
          <span>ROS 2 Pipeline Health (4-Layer Audit)</span>
        </div>

        <div className="flex flex-1 flex-wrap items-center justify-end gap-1.5">
          {hopEntries.map(([key, hop], idx) => {
            const style = hopStyle(hop.status);
            const isSelected = selectedHopKey === key;
            const metricLabel =
              hop.edge_type === 'continuous'
                ? `${hop.hz.toFixed(1)} Hz · ${hop.age_ms !== null ? `${Math.round(hop.age_ms)} ms` : 'STALE'}`
                : hop.publishable
                  ? 'CMD READY'
                  : 'LOCKED';

            return (
              <React.Fragment key={key}>
                <button
                  type="button"
                  onClick={() => handleToggleHop(key)}
                  className={`flex items-center gap-1.5 rounded-lg border px-2.5 py-1 text-[11px] font-bold transition ${style.pill} ${
                    isSelected ? 'ring-2 ring-[#0284C7]' : ''
                  }`}
                  title="Click to inspect ROS 2 graph topology, QoS match, and data-plane proof"
                >
                  {style.icon}
                  <span>[{hop.label}]</span>
                  <span className="rounded bg-white/85 px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-semibold text-[#0F172A]">
                    {metricLabel}
                  </span>
                  {isSelected ? (
                    <ChevronUp className="h-3 w-3 opacity-70" />
                  ) : (
                    <ChevronDown className="h-3 w-3 opacity-70" />
                  )}
                </button>
                {idx < hopEntries.length - 1 && (
                  <span className="hidden xl:inline text-xs font-bold text-slate-300">
                    →
                  </span>
                )}
              </React.Fragment>
            );
          })}
        </div>
      </div>

      {activeHop && (
        <div className="mt-2 rounded-xl border border-[#CBE0F5] bg-white p-3 text-[11px] shadow-2xs">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#E8F1FB] pb-2">
            <div className="flex items-center gap-2">
              <span className="font-extrabold text-[#0F172A]">
                {activeHop.label}
              </span>
              <code className="rounded bg-[#F1F6FC] px-1.5 py-0.5 font-mono text-[10px] font-semibold text-[#0284C7]">
                {activeHop.topic}
              </code>
              <span className="rounded border border-[#D6E6F7] bg-[#F8FBFF] px-1.5 py-0.5 font-mono text-[10px] font-bold uppercase text-[#475569]">
                Edge: {activeHop.edge_type}
              </span>
            </div>
            <div className="font-mono tabular-nums text-[10px] font-bold text-[#475569]">
              Code:{' '}
              <span
                className={
                  activeHop.failure_code === 'NONE'
                    ? 'text-emerald-700'
                    : 'text-[#E11D48]'
                }
              >
                {activeHop.failure_code}
              </span>
            </div>
          </div>

          <div className="mt-2 grid grid-cols-1 gap-2 sm:grid-cols-4 font-mono tabular-nums text-[10px]">
            <div className="rounded-lg bg-[#F8FBFF] p-2">
              <div className="font-sans font-bold text-[#475569]">
                Publishers ({activeHop.pub_count})
              </div>
              <div className="mt-0.5 truncate font-semibold text-[#0F172A]">
                {activeHop.publisher_nodes.length > 0
                  ? activeHop.publisher_nodes.join(', ')
                  : 'NONE (0)'}
              </div>
            </div>

            <div className="rounded-lg bg-[#F8FBFF] p-2">
              <div className="font-sans font-bold text-[#475569]">
                Subscribers ({activeHop.sub_count})
              </div>
              <div className="mt-0.5 truncate font-semibold text-[#0F172A]">
                {activeHop.subscriber_nodes.length > 0
                  ? activeHop.subscriber_nodes.join(', ')
                  : 'NONE (0)'}
              </div>
            </div>

            <div className="rounded-lg bg-[#F8FBFF] p-2">
              <div className="font-sans font-bold text-[#475569]">
                DDS QoS Compatibility
              </div>
              <div
                className={`mt-0.5 font-semibold ${
                  activeHop.qos_match ? 'text-emerald-700' : 'text-[#E11D48]'
                }`}
              >
                {activeHop.qos_summary}
              </div>
            </div>

            <div className="rounded-lg bg-[#F8FBFF] p-2">
              <div className="font-sans font-bold text-[#475569]">
                Data-Plane Proof
              </div>
              <div className="mt-0.5 font-semibold text-[#0F172A]">
                {activeHop.edge_type === 'continuous'
                  ? `${activeHop.hz.toFixed(1)} Hz | age ${activeHop.age_ms !== null ? `${Math.round(activeHop.age_ms)} ms` : 'N/A'}`
                  : `Allowlisted: ${activeHop.publishable ? 'YES' : 'NO'} (0 Hz idle OK)`}
              </div>
            </div>
          </div>

          <div className="mt-2 space-y-1.5 text-[11px]">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="text-[#334155]">{activeHop.check.reason}</span>
              {activeHop.check.action !== 'None' && (
                <span className="font-bold text-[#E11D48]">
                  Fix: {activeHop.check.action}
                </span>
              )}
            </div>
            {activeHop.check.possible_cause && (
              <div className="rounded-lg border border-amber-200 bg-amber-50/70 px-2.5 py-1.5 text-[10px] text-amber-950">
                <strong className="font-extrabold">Possible Cause:</strong>{' '}
                {activeHop.check.possible_cause}
              </div>
            )}
          </div>
        </div>
      )}
    </div>
  );
};
