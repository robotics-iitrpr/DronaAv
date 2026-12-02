import React from 'react';
import { Box, Layers, LineChart } from 'lucide-react';
import { useSwarmStore } from '../../store/swarmStore';
import { Arena3D } from './Arena3D';
import { Circle2DView } from './Circle2DView';
import { Line2DView } from './Line2DView';
import type { OverlayVisibility } from '../../types/swarm';

const OVERLAY_ITEMS: { key: keyof OverlayVisibility; label: string }[] = [
  { key: 'expectedPath', label: 'Expected Path' },
  { key: 'actualTrails', label: 'Actual Trails' },
  { key: 'driftTethers', label: 'Drift Tethers' },
  { key: 'cameraFovCone', label: 'Camera FOV Cone' },
  { key: 'geofenceBox', label: 'Geofence Box' },
];

export const VizStage: React.FC = () => {
  const vizTab = useSwarmStore((s) => s.vizTab);
  const activeMode = useSwarmStore((s) => s.activeMode);
  const linePlane = useSwarmStore((s) => s.linePlane);
  const overlays = useSwarmStore((s) => s.overlays);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const receivedAnyOdomCount = useSwarmStore((s) => s.kpis.receivedAnyOdomCount);

  const setVizTab = useSwarmStore((s) => s.setVizTab);
  const setLinePlane = useSwarmStore((s) => s.setLinePlane);
  const toggleOverlay = useSwarmStore((s) => s.toggleOverlay);

  return (
    <div
      data-tour="viz-stage"
      className="flex flex-col rounded-xl border border-[#D6E6F7] bg-white shadow-studio"
    >
      {/* Stage Toolbar */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] px-3.5 py-2">
        <div className="flex flex-wrap items-center gap-2">
          {/* 3D Arena | 2D Projection Tab Toggle */}
          <div
            className="inline-flex rounded-lg border border-[#D6E6F7] bg-[#F1F6FC] p-0.5"
            role="tablist"
            aria-label="Visualization Stage Mode"
          >
            <button
              type="button"
              role="tab"
              aria-selected={vizTab === '3d'}
              onClick={() => setVizTab('3d')}
              className={`flex items-center gap-1.5 rounded-md px-3 py-1 text-xs font-bold transition ${
                vizTab === '3d'
                  ? 'bg-[#0284C7] text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              <Box className="h-3.5 w-3.5" />
              3D Arena
            </button>
            <button
              type="button"
              role="tab"
              aria-selected={vizTab === '2d'}
              onClick={() => setVizTab('2d')}
              className={`flex items-center gap-1.5 rounded-md px-3 py-1 text-xs font-bold transition ${
                vizTab === '2d'
                  ? 'bg-[#0284C7] text-white shadow-sm'
                  : 'text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              <LineChart className="h-3.5 w-3.5" />
              2D Projection
            </button>
          </div>

          <span className="rounded-md border border-sky-200 bg-sky-50 px-2 py-0.5 text-[11px] font-semibold text-sky-800">
            {activeMode === 'line_wave'
              ? 'Active: Task 1 — Line Wave'
              : 'Active: Task 2 — Circular Wave'}
          </span>

          {/* Side-elevation axis switch for Line Wave 2D */}
          {vizTab === '2d' && activeMode === 'line_wave' && (
            <div className="inline-flex rounded-md border border-[#D6E6F7] bg-[#F1F6FC] p-0.5 text-[11px] font-semibold">
              <button
                type="button"
                onClick={() => setLinePlane('YZ')}
                className={`rounded px-2 py-0.5 ${
                  linePlane === 'YZ'
                    ? 'bg-white text-[#0284C7] shadow-sm'
                    : 'text-[#475569]'
                }`}
              >
                Y–Z Plane
              </button>
              <button
                type="button"
                onClick={() => setLinePlane('XZ')}
                className={`rounded px-2 py-0.5 ${
                  linePlane === 'XZ'
                    ? 'bg-white text-[#0284C7] shadow-sm'
                    : 'text-[#475569]'
                }`}
              >
                X–Z Plane
              </button>
            </div>
          )}
        </div>

        {/* Overlay Checkboxes */}
        <div className="flex flex-wrap items-center gap-2 text-[11px]">
          <Layers className="h-3.5 w-3.5 text-[#475569]" />
          {OVERLAY_ITEMS.map((item) => (
            <label
              key={item.key}
              className="flex cursor-pointer select-none items-center gap-1 rounded border border-[#E2EDF8] bg-[#F8FBFF] px-2 py-0.5 font-medium text-[#0F172A] hover:bg-[#EDF5FE]"
            >
              <input
                type="checkbox"
                checked={overlays[item.key]}
                onChange={() => toggleOverlay(item.key)}
                className="h-3 w-3 rounded accent-[#0284C7]"
              />
              <span>{item.label}</span>
            </label>
          ))}
        </div>
      </div>

      {/* Strictly renders ONLY the active tab & ONLY the active swarm mode */}
      <div className="relative">
        {vizTab === '3d' ? (
          <Arena3D />
        ) : activeMode === 'line_wave' ? (
          <Line2DView />
        ) : (
          <Circle2DView />
        )}
        {sourceMode === 'live' && receivedAnyOdomCount === 0 && (
          <div className="pointer-events-none absolute top-3 right-3 z-10 rounded-lg border border-[#CBDCEB] bg-white/95 px-2.5 py-1 font-mono text-[10px] font-bold text-[#475569] shadow-sm backdrop-blur-xs">
            Live ROS WS — Awaiting Drone Telemetry (NA)
          </div>
        )}
      </div>
    </div>
  );
};
