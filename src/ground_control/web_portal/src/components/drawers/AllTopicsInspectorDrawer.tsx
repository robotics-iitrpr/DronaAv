import React, { useMemo, useState } from 'react';
import {
  ChevronDown,
  ChevronRight,
  ListTree,
  Pause,
  Play,
  Search,
  X,
} from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';

export const AllTopicsInspectorDrawer: React.FC = () => {
  const open = useSwarmStore((s) => s.topicsDrawerOpen);
  const topicStats = useSwarmStore((s) => s.topicStats);
  const inspectorPaused = useSwarmStore((s) => s.inspectorPaused);

  const setTopicsDrawerOpen = useSwarmStore((s) => s.setTopicsDrawerOpen);
  const setInspectorPaused = useSwarmStore((s) => s.setInspectorPaused);

  const [query, setQuery] = useState('');
  const [expandedTopic, setExpandedTopic] = useState<string | null>(null);

  const filtered = useMemo(() => {
    const q = query.trim().toLowerCase();
    if (!q) return topicStats;
    return topicStats.filter(
      (t) =>
        t.name.toLowerCase().includes(q) || t.type.toLowerCase().includes(q)
    );
  }, [topicStats, query]);

  if (!open) return null;

  return (
    <div className="fixed inset-0 z-50 flex justify-end bg-slate-900/25 backdrop-blur-xs">
      <div className="flex h-full w-full max-w-xl flex-col border-l border-[#D6E6F7] bg-white shadow-2xl">
        {/* Header */}
        <div className="flex items-center justify-between border-b border-[#D6E6F7] bg-[#F8FBFF] px-5 py-3.5">
          <div className="flex items-center gap-2">
            <ListTree className="h-5 w-5 text-[#0284C7]" />
            <div>
              <h2 className="text-sm font-bold text-[#0F172A]">
                All ROS 2 Topics Live Inspector ({topicStats.length})
              </h2>
              <p className="text-[11px] text-[#475569]">
                Live discovery feed, message rates, and JSON payload inspector
              </p>
            </div>
          </div>

          <div className="flex items-center gap-2">
            <button
              type="button"
              onClick={() => setInspectorPaused(!inspectorPaused)}
              className={`flex items-center gap-1 rounded-lg border px-2.5 py-1 text-xs font-bold ${
                inspectorPaused
                  ? 'border-amber-300 bg-amber-50 text-amber-800'
                  : 'border-[#D6E6F7] bg-white text-[#0F172A]'
              }`}
            >
              {inspectorPaused ? (
                <Play className="h-3.5 w-3.5" />
              ) : (
                <Pause className="h-3.5 w-3.5" />
              )}
              <span>{inspectorPaused ? 'Resume JSON' : 'Pause JSON'}</span>
            </button>
            <button
              type="button"
              onClick={() => setTopicsDrawerOpen(false)}
              className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB]"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Search Bar */}
        <div className="border-b border-[#D6E6F7] px-5 py-2.5">
          <div className="relative">
            <Search className="pointer-events-none absolute left-3 top-2.5 h-3.5 w-3.5 text-[#475569]" />
            <input
              type="text"
              placeholder="Filter topics by name or ROS interface type..."
              value={query}
              onChange={(e) => setQuery(e.target.value)}
              className="w-full rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] py-1.5 pl-8 pr-3 text-xs text-[#0F172A] focus:border-[#0284C7] focus:bg-white focus:outline-none"
            />
          </div>
        </div>

        {/* Topic List */}
        <div className="flex-1 divide-y divide-[#EFF5FC] overflow-y-auto px-5 py-2">
          {filtered.length === 0 ? (
            <div className="py-10 text-center text-xs text-[#475569]">
              No matching topics discovered.
            </div>
          ) : (
            filtered.map((item) => {
              const isOpen = expandedTopic === item.name;
              return (
                <div key={item.name} className="py-2">
                  <button
                    type="button"
                    onClick={() =>
                      setExpandedTopic(isOpen ? null : item.name)
                    }
                    className="flex w-full items-center justify-between gap-2 text-left"
                  >
                    <div className="flex items-center gap-1.5 min-w-0">
                      {isOpen ? (
                        <ChevronDown className="h-3.5 w-3.5 shrink-0 text-[#0284C7]" />
                      ) : (
                        <ChevronRight className="h-3.5 w-3.5 shrink-0 text-[#475569]" />
                      )}
                      <span className="truncate font-mono text-xs font-bold text-[#0F172A]">
                        {item.name}
                      </span>
                    </div>

                    <div className="flex shrink-0 items-center gap-1.5">
                      {item.isImage && (
                        <span className="rounded border border-sky-200 bg-sky-50 px-1.5 py-0.2 text-[9px] font-bold text-sky-700">
                          MJPEG LANE
                        </span>
                      )}
                      {item.publishable && (
                        <span className="rounded border border-emerald-200 bg-emerald-50 px-1.5 py-0.2 text-[9px] font-bold text-emerald-700">
                          PUBLISHABLE
                        </span>
                      )}
                      <span className="w-14 text-right font-mono tabular-nums text-[11px] font-bold text-[#0284C7]">
                        {item.isImage ? 'video' : `${item.hz.toFixed(1)} Hz`}
                      </span>
                    </div>
                  </button>

                  <div className="mt-0.5 pl-5 font-mono text-[10px] text-[#475569]">
                    {item.type}
                  </div>

                  {isOpen && (
                    <pre className="mt-2 max-h-56 overflow-auto rounded-lg border border-[#D6E6F7] bg-[#F8FBFF] p-2.5 font-mono text-[10px] text-[#0F172A]">
                      {item.isImage
                        ? '// Pixel payloads excluded from JSON WebSocket lane.\n// Streamed at 24-30 FPS via local MJPEG video_server (port 8080).'
                        : item.lastPayload
                          ? JSON.stringify(item.lastPayload, null, 2)
                          : '// Waiting for message on this topic...'}
                    </pre>
                  )}
                </div>
              );
            })
          )}
        </div>
      </div>
    </div>
  );
};
