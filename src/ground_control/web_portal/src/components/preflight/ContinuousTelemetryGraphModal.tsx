import React, { useEffect, useMemo, useRef, useState } from 'react';
import {
  Activity,
  Download,
  LineChart,
  Pause,
  Play,
  X,
} from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { VALIDATOR_THRESHOLDS } from '../../config/validatorConfig';
import { downloadContinuousWindowCsv } from '../../services/flightRecorder';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';
import type { ContinuousTelemetrySample } from '../../types/swarm';

type GraphTabId = 'attitude' | 'position' | 'drift_sep' | 'power_vision' | 'speed_rc';
type AxisChoice = 'Z' | 'X' | 'Y';

interface SeriesSpec {
  id: string;
  label: string;
  color: string;
  dashed?: boolean;
  values: (number | null)[];
}

interface GuideLine {
  y: number;
  label: string;
  color: string;
  dashed?: boolean;
}

interface ChartPlotProps {
  title: string;
  unit: string;
  tValues: number[];
  series: SeriesSpec[];
  guides: GuideLine[];
  heightPx: number;
  emptyNote?: string;
  suggestedRange?: [number, number];
  hoverIdx: number | null;
  onHoverIdx: (idx: number | null) => void;
}

const StudioTimeSeriesCanvas: React.FC<ChartPlotProps> = ({
  title,
  unit,
  tValues,
  series,
  guides,
  heightPx,
  emptyNote,
  suggestedRange,
  hoverIdx,
  onHoverIdx,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const [widthPx, setWidthPx] = useState(760);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const ro = new ResizeObserver((entries) => {
      const w = entries[0]?.contentRect.width;
      if (w && w > 120) setWidthPx(Math.floor(w));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const hasAnyNumeric = useMemo(
    () =>
      series.some((s) =>
        s.values.some((v) => v !== null && Number.isFinite(v))
      ),
    [series]
  );

  const bounds = useMemo(() => {
    let minY = suggestedRange ? suggestedRange[0] : Infinity;
    let maxY = suggestedRange ? suggestedRange[1] : -Infinity;
    for (const s of series) {
      for (const v of s.values) {
        if (v !== null && Number.isFinite(v)) {
          if (v < minY) minY = v;
          if (v > maxY) maxY = v;
        }
      }
    }
    for (const g of guides) {
      if (g.y < minY) minY = g.y;
      if (g.y > maxY) maxY = g.y;
    }
    if (!Number.isFinite(minY) || !Number.isFinite(maxY)) {
      return { minY: -1, maxY: 1 };
    }
    const rawSpan = maxY - minY;
    const span =
      rawSpan < 1e-3 ? Math.max(0.2, Math.abs(minY) * 0.05) : rawSpan;
    const pad = span * 0.12;
    const mid = (minY + maxY) * 0.5;
    return rawSpan < 1e-3
      ? { minY: mid - span * 0.5 - pad, maxY: mid + span * 0.5 + pad }
      : { minY: minY - pad, maxY: maxY + pad };
  }, [guides, series, suggestedRange]);

  const padL = 54;
  const padR = 16;
  const padT = 16;
  const padB = 26;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const dpr = Math.min(2.5, window.devicePixelRatio || 1);
    canvas.width = Math.round(widthPx * dpr);
    canvas.height = Math.round(heightPx * dpr);
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, widthPx, heightPx);

    const plotW = Math.max(40, widthPx - padL - padR);
    const plotH = Math.max(40, heightPx - padT - padB);

    // Background & plot frame
    ctx.fillStyle = '#F8FBFF';
    ctx.fillRect(padL, padT, plotW, plotH);
    ctx.strokeStyle = '#D6E6F7';
    ctx.lineWidth = 1;
    ctx.strokeRect(padL, padT, plotW, plotH);

    const { minY, maxY } = bounds;
    const toY = (v: number) =>
      padT + plotH - ((v - minY) / Math.max(1e-6, maxY - minY)) * plotH;

    // Horizontal grid & Y ticks
    const yTicks = 4;
    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let i = 0; i <= yTicks; i += 1) {
      const frac = i / yTicks;
      const val = minY + frac * (maxY - minY);
      const y = padT + plotH - frac * plotH;
      ctx.strokeStyle = '#E6F0FA';
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();

      ctx.fillStyle = '#475569';
      const formatted =
        Math.abs(val) >= 100
          ? val.toFixed(0)
          : Math.abs(val) >= 10
            ? val.toFixed(1)
            : val.toFixed(2);
      ctx.fillText(formatted, padL - 6, y);
    }

    // Time X grid & labels
    const nPts = tValues.length;
    const tMin = nPts > 0 ? tValues[0] : 0;
    const tMax = nPts > 1 ? tValues[nPts - 1] : tMin + 1;
    const tSpan = Math.max(0.1, tMax - tMin);
    const toX = (idx: number) => {
      if (nPts <= 1) return padL + plotW * 0.5;
      return padL + ((tValues[idx] - tMin) / tSpan) * plotW;
    };

    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    const xTicks = 5;
    for (let i = 0; i <= xTicks; i += 1) {
      const frac = i / xTicks;
      const x = padL + frac * plotW;
      const tVal = tMin + frac * tSpan;
      ctx.strokeStyle = '#E6F0FA';
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();
      ctx.fillStyle = '#64748B';
      ctx.fillText(`${tVal.toFixed(1)}s`, x, padT + plotH + 6);
    }

    // Threshold Guide Lines
    ctx.save();
    for (const g of guides) {
      const gy = toY(g.y);
      if (gy < padT || gy > padT + plotH) continue;
      ctx.strokeStyle = g.color;
      ctx.lineWidth = 1.25;
      ctx.setLineDash(g.dashed === false ? [] : [5, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, gy);
      ctx.lineTo(padL + plotW, gy);
      ctx.stroke();

      ctx.setLineDash([]);
      ctx.font = 'bold 9px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'right';
      ctx.textBaseline = 'bottom';
      ctx.fillStyle = g.color;
      ctx.fillText(g.label, padL + plotW - 4, gy - 2);
    }
    ctx.restore();

    // Data Series
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();

    for (const s of series) {
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.dashed ? 1.6 : 2.1;
      ctx.setLineDash(s.dashed ? [5, 3] : []);
      ctx.beginPath();
      let started = false;
      for (let i = 0; i < nPts; i += 1) {
        const v = s.values[i];
        if (v === null || !Number.isFinite(v)) {
          started = false;
          continue;
        }
        const px = toX(i);
        const py = toY(v);
        if (!started) {
          ctx.moveTo(px, py);
          started = true;
        } else {
          ctx.lineTo(px, py);
        }
      }
      ctx.stroke();
    }
    ctx.restore();

    // Hover Crosshair
    if (hoverIdx !== null && hoverIdx >= 0 && hoverIdx < nPts) {
      const hx = toX(hoverIdx);
      ctx.save();
      ctx.strokeStyle = '#0F172A';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, padT + plotH);
      ctx.stroke();
      ctx.setLineDash([]);

      for (const s of series) {
        const val = s.values[hoverIdx];
        if (val === null || !Number.isFinite(val)) continue;
        const hy = toY(val);
        if (hy >= padT && hy <= padT + plotH) {
          ctx.fillStyle = '#FFFFFF';
          ctx.strokeStyle = s.color;
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(hx, hy, 3.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
        }
      }
      ctx.restore();
    }
  }, [bounds, guides, heightPx, hoverIdx, series, tValues, widthPx]);

  const handleMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const effW = rect.width || widthPx;
    const x = e.clientX - rect.left;
    const plotW = Math.max(40, effW - padL - padR);
    if (x < padL || x > padL + plotW || tValues.length === 0) {
      onHoverIdx(null);
      return;
    }
    if (tValues.length === 1) {
      onHoverIdx(0);
      return;
    }
    const tMin = tValues[0];
    const tMax = tValues[tValues.length - 1];
    const tSpan = Math.max(0.1, tMax - tMin);
    const targetT = tMin + ((x - padL) / plotW) * tSpan;
    let bestIdx = 0;
    let bestDist = Infinity;
    for (let i = 0; i < tValues.length; i += 1) {
      const d = Math.abs(tValues[i] - targetT);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    onHoverIdx(bestIdx);
  };

  const tooltipValues =
    hoverIdx !== null && hoverIdx >= 0 && hoverIdx < tValues.length
      ? series
          .map((s) => ({
            id: s.id,
            label: s.label,
            color: s.color,
            val: s.values[hoverIdx],
          }))
          .filter((x) => x.val !== null && Number.isFinite(x.val))
      : [];

  return (
    <div
      ref={wrapRef}
      className="relative rounded-xl border border-[#D6E6F7] bg-white p-2.5 shadow-2xs"
    >
      <div className="mb-1.5 flex flex-wrap items-center justify-between gap-2 px-1">
        <div className="flex items-center gap-2">
          <span className="text-xs font-extrabold text-[#0F172A]">{title}</span>
          <span className="rounded bg-[#F1F6FC] px-1.5 py-0.2 font-mono text-[10px] font-bold text-[#0284C7]">
            {unit}
          </span>
        </div>
        <div className="flex flex-wrap items-center gap-2 font-mono text-[10px]">
          {series.slice(0, 8).map((s) => (
            <span key={s.id} className="flex items-center gap-1 text-[#475569]">
              <span
                className="inline-block h-0.5 w-3"
                style={{
                  backgroundColor: s.color,
                  borderTop: s.dashed ? `1.5px dashed ${s.color}` : undefined,
                }}
              />
              <span>{s.label}</span>
            </span>
          ))}
        </div>
      </div>

      <div className="relative">
        <canvas
          ref={canvasRef}
          onMouseMove={handleMouseMove}
          onMouseLeave={() => onHoverIdx(null)}
          style={{ width: '100%', height: `${heightPx}px` }}
          className="block cursor-crosshair"
        />

        {(!hasAnyNumeric || tValues.length === 0) && (
          <div className="pointer-events-none absolute inset-0 flex items-center justify-center">
            <span className="rounded-lg border border-[#D6E6F7] bg-white/95 px-3 py-1.5 font-mono text-xs font-bold text-[#475569] shadow-2xs">
              {tValues.length === 0
                ? 'Awaiting continuous telemetry...'
                : (emptyNote ?? 'N/A — Sensor stream inactive in current profile')}
            </span>
          </div>
        )}

        {hoverIdx !== null && tooltipValues.length > 0 && (() => {
          const nPts = tValues.length;
          const tMin = nPts > 0 ? tValues[0] : 0;
          const tMax = nPts > 1 ? tValues[nPts - 1] : tMin + 1;
          const hoverFrac =
            nPts > 1
              ? (tValues[hoverIdx] - tMin) / Math.max(0.1, tMax - tMin)
              : 0.5;
          const flipToLeft = hoverFrac > 0.62;
          return (
            <div
              className="pointer-events-none absolute top-4 z-10 max-w-[230px] rounded-lg border border-[#CBDCEB] bg-white/95 px-2.5 py-1.5 font-mono tabular-nums text-[10px] shadow-md"
              style={
                flipToLeft
                  ? { left: `${padL + 8}px` }
                  : { right: `${padR + 8}px` }
              }
            >
              <div className="border-b border-[#E8F1FB] pb-0.5 font-extrabold text-[#0F172A]">
                t = {tValues[hoverIdx].toFixed(2)} s
              </div>
              <div className="mt-1 space-y-0.5">
                {tooltipValues.map((item) => (
                  <div
                    key={item.id}
                    className="flex items-center justify-between gap-3"
                  >
                    <span className="flex items-center gap-1 text-[#334155]">
                      <span
                        className="h-2 w-2 rounded-full"
                        style={{ backgroundColor: item.color }}
                      />
                      {item.label}
                    </span>
                    <span className="font-bold text-[#0F172A]">
                      {item.val !== null ? item.val.toFixed(2) : 'N/A'} {unit}
                    </span>
                  </div>
                ))}
              </div>
            </div>
          );
        })()}
      </div>
    </div>
  );
};

export const ContinuousTelemetryGraphModal: React.FC = () => {
  const open = useSwarmStore((s) => s.liveGraphsModalOpen);
  const setOpen = useSwarmStore((s) => s.setLiveGraphsModalOpen);
  const drones = useSwarmStore((s) => s.drones);
  const params = useSwarmStore((s) => s.formationParams);
  const kpis = useSwarmStore((s) => s.kpis);
  const sourceMode = useSwarmStore((s) => s.sourceMode);

  const [activeTab, setActiveTab] = useState<GraphTabId>('attitude');
  const [posAxis, setPosAxis] = useState<AxisChoice>('Z');
  const [showYaw, setShowYaw] = useState(false);
  const [selectedNs, setSelectedNs] = useState<string>('ALL');
  const [paused, setPaused] = useState(false);
  const [frozenSamples, setFrozenSamples] = useState<ContinuousTelemetrySample[]>(
    []
  );
  const [hoverIdx, setHoverIdx] = useState<number | null>(null);

  useEffect(() => {
    if (!open) {
      setPaused(false);
      setHoverIdx(null);
      return;
    }
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        setOpen(false);
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [open, setOpen]);

  if (!open) return null;

  // Re-evaluated at 10 Hz via kpis subscription unless frozen with Pause
  const samples = paused ? frozenSamples : telemetryBuffer.continuousHistory;
  const _tickMarker = kpis.trackedCount;
  void _tickMarker;

  const tValues = samples.map((s) => s.tSec);
  const visibleDrones =
    selectedNs === 'ALL'
      ? drones
      : drones.filter((d) => d.namespace === selectedNs);

  const togglePause = () => {
    if (!paused) {
      setFrozenSamples([...telemetryBuffer.continuousHistory]);
      setPaused(true);
    } else {
      setPaused(false);
    }
  };

  const extractDroneSeries = (
    ns: string,
    pick: (pt: ContinuousTelemetrySample['drones'][number]) => number | null
  ): (number | null)[] =>
    samples.map((s) => {
      const found = s.drones.find((d) => d.namespace === ns);
      return found ? pick(found) : null;
    });

  const tabs: { id: GraphTabId; label: string }[] = [
    { id: 'attitude', label: '1. Attitude & 3-Axis Gyro' },
    { id: 'position', label: '2. Position & Alt (Z/X/Y)' },
    { id: 'drift_sep', label: '3. Drift & Separation d_min' },
    { id: 'power_vision', label: '4. 1S LiPo & Vision Hz' },
    { id: 'speed_rc', label: '5. Speed & RC Throttle' },
  ];

  return (
    <div
      className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/35 p-3 backdrop-blur-xs"
      role="dialog"
      aria-modal="true"
      aria-label="Continuous Telemetry Line Graphs"
    >
      <div className="flex max-h-[92vh] w-full max-w-[1280px] flex-col overflow-hidden rounded-2xl border border-[#D6E6F7] bg-[#F4F9FF] shadow-2xl">
        {/* Header */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] bg-white px-4 py-2.5">
          <div className="flex items-center gap-2.5">
            <div className="flex h-8 w-8 items-center justify-center rounded-xl bg-gradient-to-br from-[#0284C7] to-[#2563EB] text-white shadow-2xs">
              <LineChart className="h-4 w-4" />
            </div>
            <div>
              <div className="flex items-center gap-2">
                <h2 className="text-sm font-extrabold text-[#0F172A]">
                  Continuous Telemetry Live Graphs (30 s Rolling Window)
                </h2>
                <span className="rounded-full border border-[#D6E6F7] bg-[#F1F6FC] px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold text-[#0284C7]">
                  {samples.length} / 300 samples ·{' '}
                  {sourceMode === 'mock' ? 'MOCK SIM' : 'LIVE WS'}
                </span>
              </div>
              <p className="text-[11px] text-[#475569]">
                10 Hz continuous ring buffer · Hover for crosshair values ·
                Dynamic threshold guides from active validator config
              </p>
            </div>
          </div>

          <div className="flex flex-wrap items-center gap-1.5">
            <button
              type="button"
              onClick={togglePause}
              className={`flex items-center gap-1 rounded-lg border px-2.5 py-1.5 text-[11px] font-bold transition ${
                paused
                  ? 'border-amber-400 bg-amber-500 text-white'
                  : 'border-[#D6E6F7] bg-white text-[#0F172A] hover:bg-[#F1F6FC]'
              }`}
            >
              {paused ? (
                <Play className="h-3.5 w-3.5" />
              ) : (
                <Pause className="h-3.5 w-3.5 text-[#0284C7]" />
              )}
              <span>{paused ? 'Resume Live' : 'Pause'}</span>
            </button>

            <button
              type="button"
              onClick={() => downloadContinuousWindowCsv(samples)}
              disabled={samples.length === 0}
              className="flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white px-2.5 py-1.5 text-[11px] font-bold text-[#0F172A] hover:bg-[#F1F6FC] disabled:opacity-40 transition"
            >
              <Download className="h-3.5 w-3.5 text-[#0284C7]" />
              <span>Export Window CSV</span>
            </button>

            <button
              type="button"
              onClick={() => setOpen(false)}
              className="rounded-lg p-1.5 text-[#475569] hover:bg-[#E8F1FB] hover:text-[#0F172A]"
              aria-label="Close Live Graphs"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Metric Tabs + Drone Filter Pills */}
        <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] bg-[#F8FBFF] px-4 py-2">
          <div className="flex flex-wrap items-center gap-1">
            {tabs.map((t) => (
              <button
                key={t.id}
                type="button"
                onClick={() => setActiveTab(t.id)}
                className={`rounded-lg px-2.5 py-1 text-[11px] font-extrabold transition ${
                  activeTab === t.id
                    ? 'bg-[#0284C7] text-white shadow-2xs'
                    : 'border border-[#D6E6F7] bg-white text-[#475569] hover:text-[#0F172A]'
                }`}
              >
                {t.label}
              </button>
            ))}
          </div>

          <div className="flex flex-wrap items-center gap-1">
            <button
              type="button"
              onClick={() => setSelectedNs('ALL')}
              className={`rounded-md px-2 py-1 text-[10px] font-bold transition ${
                selectedNs === 'ALL'
                  ? 'bg-[#0F172A] text-white'
                  : 'border border-[#D6E6F7] bg-white text-[#475569] hover:text-[#0F172A]'
              }`}
            >
              All Active
            </button>
            {drones.map((d) => (
              <button
                key={d.namespace}
                type="button"
                onClick={() => setSelectedNs(d.namespace)}
                className={`flex items-center gap-1 rounded-md px-2 py-1 font-mono text-[10px] font-bold transition ${
                  selectedNs === d.namespace
                    ? 'bg-[#0284C7] text-white'
                    : 'border border-[#D6E6F7] bg-white text-[#0F172A] hover:bg-[#F1F6FC]'
                }`}
              >
                <span
                  className="h-2 w-2 rounded-full"
                  style={{ backgroundColor: d.color }}
                />
                <span>{d.namespace}</span>
              </button>
            ))}
          </div>
        </div>

        {/* Canvas Workspace */}
        <div className="flex-1 space-y-3 overflow-y-auto p-4">
          {activeTab === 'attitude' && (
            <div className="space-y-2">
              <div className="flex items-center justify-between px-1 text-[11px]">
                <span className="flex items-center gap-1.5 font-semibold text-[#475569]">
                  <Activity className="h-3.5 w-3.5 text-[#0284C7]" />
                  <span>
                    Solid = Roll (°) · Dashed = Pitch (°){showYaw ? ' · Dotted = Yaw (°)' : ''}
                  </span>
                </span>
                <label className="flex cursor-pointer items-center gap-1.5 rounded-md border border-[#D6E6F7] bg-white px-2.5 py-1 text-[11px] font-bold text-[#0F172A]">
                  <input
                    type="checkbox"
                    checked={showYaw}
                    onChange={(e) => setShowYaw(e.target.checked)}
                    className="h-3.5 w-3.5 accent-[#0284C7]"
                  />
                  <span>Overlay Yaw (°)</span>
                </label>
              </div>
              <StudioTimeSeriesCanvas
                title="IMU Attitude (Roll / Pitch / Yaw)"
                unit="deg"
                tValues={tValues}
                heightPx={205}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                emptyNote="N/A — Awaiting Roll/Pitch IMU attitude from FC or Odometry"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.imuTiltNominalDeg,
                    label: `+${VALIDATOR_THRESHOLDS.imuTiltNominalDeg}° Nominal`,
                    color: '#059669',
                  },
                  {
                    y: -VALIDATOR_THRESHOLDS.imuTiltNominalDeg,
                    label: `-${VALIDATOR_THRESHOLDS.imuTiltNominalDeg}° Nominal`,
                    color: '#059669',
                  },
                  {
                    y: VALIDATOR_THRESHOLDS.imuTiltAdvisoryDeg,
                    label: `+${VALIDATOR_THRESHOLDS.imuTiltAdvisoryDeg}° Crit`,
                    color: '#E11D48',
                  },
                  {
                    y: -VALIDATOR_THRESHOLDS.imuTiltAdvisoryDeg,
                    label: `-${VALIDATOR_THRESHOLDS.imuTiltAdvisoryDeg}° Crit`,
                    color: '#E11D48',
                  },
                ]}
                series={visibleDrones.flatMap((d) => {
                  const list: SeriesSpec[] = [
                    {
                      id: `${d.namespace}_roll`,
                      label: `${d.namespace} R`,
                      color: d.color,
                      values: extractDroneSeries(d.namespace, (p) => p.rollDeg),
                    },
                    {
                      id: `${d.namespace}_pitch`,
                      label: `${d.namespace} P`,
                      color: d.color,
                      dashed: true,
                      values: extractDroneSeries(d.namespace, (p) => p.pitchDeg),
                    },
                  ];
                  if (showYaw) {
                    list.push({
                      id: `${d.namespace}_yaw`,
                      label: `${d.namespace} Y`,
                      color: '#64748B',
                      dashed: true,
                      values: extractDroneSeries(d.namespace, (p) => p.yawDeg),
                    });
                  }
                  return list;
                })}
              />

              <StudioTimeSeriesCanvas
                title="Live 3-Axis Gyroscope Rates (ωx Roll · ωy Pitch · ωz Yaw)"
                unit="dps"
                tValues={tValues}
                heightPx={195}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[-8, 8]}
                emptyNote="N/A — Awaiting MagisV2 / SensorMsg 3-axis gyroscope telemetry"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.gyroBiasNominalDps,
                    label: `+${VALIDATOR_THRESHOLDS.gyroBiasNominalDps} dps Idle`,
                    color: '#059669',
                  },
                  {
                    y: -VALIDATOR_THRESHOLDS.gyroBiasNominalDps,
                    label: `-${VALIDATOR_THRESHOLDS.gyroBiasNominalDps} dps Idle`,
                    color: '#059669',
                  },
                  {
                    y: VALIDATOR_THRESHOLDS.gyroBiasAdvisoryDps,
                    label: `+${VALIDATOR_THRESHOLDS.gyroBiasAdvisoryDps} dps Bias`,
                    color: '#D97706',
                  },
                  {
                    y: -VALIDATOR_THRESHOLDS.gyroBiasAdvisoryDps,
                    label: `-${VALIDATOR_THRESHOLDS.gyroBiasAdvisoryDps} dps Bias`,
                    color: '#D97706',
                  },
                ]}
                series={visibleDrones.flatMap((d) => [
                  {
                    id: `${d.namespace}_gx`,
                    label: `${d.namespace} ωx`,
                    color: d.color,
                    values: extractDroneSeries(d.namespace, (p) => p.gyroXDps ?? null),
                  },
                  {
                    id: `${d.namespace}_gy`,
                    label: `${d.namespace} ωy`,
                    color: d.color,
                    dashed: true,
                    values: extractDroneSeries(d.namespace, (p) => p.gyroYDps ?? null),
                  },
                  {
                    id: `${d.namespace}_gz`,
                    label: `${d.namespace} ωz`,
                    color: '#64748B',
                    dashed: true,
                    values: extractDroneSeries(d.namespace, (p) => p.gyroZDps ?? null),
                  },
                ])}
              />

              <StudioTimeSeriesCanvas
                title="Accelerometer Gravity Norm ||a||"
                unit="m/s²"
                tValues={tValues}
                heightPx={150}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[9.0, 10.6]}
                emptyNote="N/A — Awaiting accelerometer telemetry"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.gravityMps2,
                    label: `1g = ${VALIDATOR_THRESHOLDS.gravityMps2.toFixed(2)} m/s²`,
                    color: '#059669',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_acc`,
                  label: `${d.namespace} ||a||`,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.accNormMps2 ?? null),
                }))}
              />
            </div>
          )}

          {activeTab === 'position' && (
            <div className="space-y-2">
              <div className="flex items-center justify-between px-1 text-[11px]">
                <span className="font-semibold text-[#475569]">
                  Solid = Actual Position (m) · Dashed = Target Setpoint (m)
                </span>
                <div className="inline-flex rounded-lg border border-[#D6E6F7] bg-white p-0.5">
                  {(['Z', 'X', 'Y'] as AxisChoice[]).map((ax) => (
                    <button
                      key={ax}
                      type="button"
                      onClick={() => setPosAxis(ax)}
                      className={`rounded-md px-2.5 py-0.5 font-mono text-[11px] font-extrabold ${
                        posAxis === ax
                          ? 'bg-[#0284C7] text-white'
                          : 'text-[#475569] hover:text-[#0F172A]'
                      }`}
                    >
                      Axis {ax}
                    </button>
                  ))}
                </div>
              </div>
              <StudioTimeSeriesCanvas
                title={`3D Position Tracking (${posAxis}-Axis Actual vs Target)`}
                unit="m"
                tValues={tValues}
                heightPx={360}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                emptyNote="N/A — Awaiting odometry / target pose stream"
                guides={
                  posAxis === 'Z'
                    ? [
                        {
                          y: params.minFloorZ,
                          label: `Floor ${params.minFloorZ.toFixed(2)}m`,
                          color: '#D97706',
                        },
                        {
                          y: params.zBase + params.amplitude,
                          label: `Crest ${(params.zBase + params.amplitude).toFixed(2)}m`,
                          color: '#0284C7',
                        },
                        {
                          y: params.geofenceMaxZ,
                          label: `Max Z ${params.geofenceMaxZ.toFixed(2)}m`,
                          color: '#E11D48',
                        },
                      ]
                    : [
                        {
                          y:
                            posAxis === 'X'
                              ? params.geofenceHalfX
                              : params.geofenceHalfY,
                          label: `+Geofence`,
                          color: '#E11D48',
                        },
                        {
                          y: -(posAxis === 'X'
                            ? params.geofenceHalfX
                            : params.geofenceHalfY),
                          label: `-Geofence`,
                          color: '#E11D48',
                        },
                      ]
                }
                series={visibleDrones.flatMap((d) => [
                  {
                    id: `${d.namespace}_act`,
                    label: `${d.namespace}`,
                    color: d.color,
                    values: extractDroneSeries(d.namespace, (p) =>
                      posAxis === 'Z' ? p.z : posAxis === 'X' ? p.x : p.y
                    ),
                  },
                  {
                    id: `${d.namespace}_tgt`,
                    label: `${d.namespace} tgt`,
                    color: d.color,
                    dashed: true,
                    values: extractDroneSeries(d.namespace, (p) =>
                      posAxis === 'Z'
                        ? p.tz
                        : posAxis === 'X'
                          ? (p.tx ?? null)
                          : (p.ty ?? null)
                    ),
                  },
                ])}
              />
            </div>
          )}

          {activeTab === 'drift_sep' && (
            <div className="space-y-3">
              <StudioTimeSeriesCanvas
                title="3D Tracking Drift Error"
                unit="cm"
                tValues={tValues}
                heightPx={195}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[0, SAFETY_THRESHOLDS.driftWarnMaxM * 100 + 4]}
                emptyNote="N/A — Awaiting odometry + target pose for drift calculation"
                guides={[
                  {
                    y: SAFETY_THRESHOLDS.driftGoodMaxM * 100,
                    label: `Good ${(SAFETY_THRESHOLDS.driftGoodMaxM * 100).toFixed(0)} cm`,
                    color: '#059669',
                  },
                  {
                    y: SAFETY_THRESHOLDS.driftWarnMaxM * 100,
                    label: `Warn ${(SAFETY_THRESHOLDS.driftWarnMaxM * 100).toFixed(0)} cm`,
                    color: '#E11D48',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_drift`,
                  label: d.namespace,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.driftCm),
                }))}
              />

              <StudioTimeSeriesCanvas
                title="Swarm Minimum Pairwise Separation (d_min)"
                unit="m"
                tValues={tValues}
                heightPx={185}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[0, Math.max(1.0, params.dSafe * 2)]}
                emptyNote="N/A — Requires >= 2 active drones with odometry"
                guides={[
                  {
                    y: params.dSafe,
                    label: `d_safe ${params.dSafe.toFixed(2)} m`,
                    color: '#E11D48',
                  },
                ]}
                series={[
                  {
                    id: 'swarm_min_sep',
                    label: 'Swarm d_min',
                    color: '#0284C7',
                    values: samples.map((s) => s.minSepM),
                  },
                ]}
              />
            </div>
          )}

          {activeTab === 'power_vision' && (
            <div className="space-y-3">
              <StudioTimeSeriesCanvas
                title="1S LiPo Resting / Load Cell Voltage"
                unit="V"
                tValues={tValues}
                heightPx={195}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[
                  SAFETY_THRESHOLDS.batteryMinV,
                  SAFETY_THRESHOLDS.batteryFullV,
                ]}
                emptyNote="N/A — Battery voltage stream inactive in current profile"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.batteryNominalV,
                    label: `Nominal ${VALIDATOR_THRESHOLDS.batteryNominalV.toFixed(2)} V`,
                    color: '#059669',
                  },
                  {
                    y: VALIDATOR_THRESHOLDS.batteryAdvisoryV,
                    label: `Crit ${VALIDATOR_THRESHOLDS.batteryAdvisoryV.toFixed(2)} V`,
                    color: '#E11D48',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_bat`,
                  label: d.namespace,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.batteryV),
                }))}
              />

              <StudioTimeSeriesCanvas
                title="Overhead Vision / Odometry Rate"
                unit="Hz"
                tValues={tValues}
                heightPx={185}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[0, 35]}
                emptyNote="N/A — Awaiting localization rate telemetry"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.visionHzNominal,
                    label: `Nominal ${VALIDATOR_THRESHOLDS.visionHzNominal} Hz`,
                    color: '#059669',
                  },
                  {
                    y: VALIDATOR_THRESHOLDS.visionHzAdvisory,
                    label: `Crit ${VALIDATOR_THRESHOLDS.visionHzAdvisory} Hz`,
                    color: '#E11D48',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_hz`,
                  label: d.namespace,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.locHz),
                }))}
              />
            </div>
          )}

          {activeTab === 'speed_rc' && (
            <div className="space-y-3">
              <StudioTimeSeriesCanvas
                title="3D Vehicle Speed ||v||"
                unit="m/s"
                tValues={tValues}
                heightPx={195}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[0, SAFETY_THRESHOLDS.plutoMaxHorizVelMps + 0.2]}
                emptyNote="N/A — Awaiting velocity twist telemetry"
                guides={[
                  {
                    y: SAFETY_THRESHOLDS.plutoMaxHorizVelMps,
                    label: `Max ${SAFETY_THRESHOLDS.plutoMaxHorizVelMps.toFixed(2)} m/s`,
                    color: '#E11D48',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_spd`,
                  label: d.namespace,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.speedMps),
                }))}
              />

              <StudioTimeSeriesCanvas
                title="Outbound RC Throttle Command"
                unit="us"
                tValues={tValues}
                heightPx={185}
                hoverIdx={hoverIdx}
                onHoverIdx={setHoverIdx}
                suggestedRange={[
                  VALIDATOR_THRESHOLDS.rcMinPwm,
                  VALIDATOR_THRESHOLDS.rcMaxPwm,
                ]}
                emptyNote="N/A — RC PWM throttle channel inactive in current profile"
                guides={[
                  {
                    y: VALIDATOR_THRESHOLDS.rcIdleThrottleMax,
                    label: `Idle <= ${VALIDATOR_THRESHOLDS.rcIdleThrottleMax} us`,
                    color: '#059669',
                  },
                  {
                    y: VALIDATOR_THRESHOLDS.rcNeutralPwm,
                    label: `Hover ~${VALIDATOR_THRESHOLDS.rcNeutralPwm} us`,
                    color: '#0284C7',
                  },
                ]}
                series={visibleDrones.map((d) => ({
                  id: `${d.namespace}_rc_thr`,
                  label: d.namespace,
                  color: d.color,
                  values: extractDroneSeries(d.namespace, (p) => p.rcThrottle),
                }))}
              />
            </div>
          )}
        </div>
      </div>
    </div>
  );
};
