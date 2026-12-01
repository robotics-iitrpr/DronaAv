import React, { useMemo, useState } from 'react';
import { Bell, Terminal, Trash2 } from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';
import type { EventCategory } from '../../types/swarm';

type FilterTab = 'ALL' | EventCategory;

export const EventConsole: React.FC = () => {
  const events = useSwarmStore((s) => s.events);
  const clearEvents = useSwarmStore((s) => s.clearEvents);
  const [filter, setFilter] = useState<FilterTab>('ALL');

  const filtered = useMemo(
    () =>
      filter === 'ALL' ? events : events.filter((e) => e.category === filter),
    [events, filter]
  );

  const alertCount = useMemo(
    () => events.filter((e) => e.category === 'ALERTS').length,
    [events]
  );

  return (
    <div
      data-tour="event-console"
      className="flex flex-col rounded-xl border border-[#D6E6F7] bg-white shadow-studio"
    >
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] px-3 py-2">
        <div className="flex items-center gap-1.5">
          <Terminal className="h-3.5 w-3.5 text-[#0284C7]" />
          <h2 className="text-xs font-bold uppercase tracking-wider text-[#0F172A]">
            Event & Fault Console
          </h2>
          {alertCount > 0 && (
            <span className="flex items-center gap-0.5 rounded-full bg-rose-50 px-1.5 py-0.2 font-mono tabular-nums text-[10px] font-bold text-rose-700 border border-rose-200">
              <Bell className="h-2.5 w-2.5" />
              {alertCount}
            </span>
          )}
        </div>

        <div className="flex items-center gap-1">
          {(['ALL', 'ALERTS', 'COMMANDS', 'FSM'] as FilterTab[]).map((tab) => (
            <button
              key={tab}
              type="button"
              onClick={() => setFilter(tab)}
              className={`rounded px-2 py-0.5 text-[10px] font-bold transition ${
                filter === tab
                  ? 'bg-[#0284C7] text-white'
                  : 'bg-[#F1F6FC] text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              {tab}
            </button>
          ))}
          <button
            type="button"
            onClick={clearEvents}
            title="Clear Console"
            className="ml-1 rounded p-1 text-[#475569] hover:bg-[#F1F6FC] hover:text-[#0F172A]"
          >
            <Trash2 className="h-3 w-3" />
          </button>
        </div>
      </div>

      <div className="h-[132px] overflow-y-auto divide-y divide-[#EFF5FC] px-3 py-1">
        {filtered.length === 0 ? (
          <div className="flex h-full items-center justify-center text-xs text-[#475569]">
            No events in {filter} view.
          </div>
        ) : (
          filtered.map((ev) => {
            const pillColor =
              ev.severity === 'error'
                ? 'bg-rose-100 text-rose-800 border-rose-200'
                : ev.severity === 'warn'
                  ? 'bg-amber-100 text-amber-800 border-amber-200'
                  : ev.severity === 'success'
                    ? 'bg-emerald-100 text-emerald-800 border-emerald-200'
                    : 'bg-sky-100 text-sky-800 border-sky-200';

            return (
              <div key={ev.id} className="py-1.5 text-[11px]">
                <div className="flex items-center justify-between gap-2">
                  <div className="flex items-center gap-1.5 min-w-0">
                    <span
                      className={`shrink-0 rounded border px-1.5 py-0.2 text-[9px] font-bold ${pillColor}`}
                    >
                      {ev.category}
                    </span>
                    <span className="truncate font-semibold text-[#0F172A]">
                      {ev.title}
                    </span>
                  </div>
                  <span className="shrink-0 font-mono tabular-nums text-[10px] text-[#475569]">
                    {ev.timeFormatted}
                  </span>
                </div>
                <p className="mt-0.5 truncate text-[10px] text-[#475569]">
                  {ev.detail}
                </p>
              </div>
            );
          })
        )}
      </div>
    </div>
  );
};
