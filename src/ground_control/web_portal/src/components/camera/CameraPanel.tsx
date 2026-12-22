import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Camera, Crosshair, Maximize2, Minimize2, RefreshCw, RotateCcw, Scan, Target, Trash2, Undo2 } from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { buildVideoStreamUrl } from '../../config/topicConfig';
import { PROFILE_CAMERA_DEFAULTS } from '../../config/validatorConfig';
import { computeVisibleFootprintAtHeight } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';

function drawSyntheticArucoTag(
  ctx: CanvasRenderingContext2D,
  cx: number,
  cy: number,
  size: number,
  yawRad: number,
  tagId: number,
  boxColor: string
): void {
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-yawRad);

  // White quiet border + black ArUco body
  ctx.fillStyle = '#FFFFFF';
  ctx.fillRect(-size * 0.62, -size * 0.62, size * 1.24, size * 1.24);
  ctx.fillStyle = '#0F172A';
  ctx.fillRect(-size * 0.5, -size * 0.5, size, size);

  // Deterministic 4x4 bit cells from tagId
  const cell = (size * 0.72) / 4;
  const start = -size * 0.36;
  ctx.fillStyle = '#FFFFFF';
  for (let r = 0; r < 4; r += 1) {
    for (let c = 0; c < 4; c += 1) {
      const bit = ((tagId * 7 + r * 3 + c * 5 + 1) >> ((r + c) % 3)) & 1;
      if (bit === 1) {
        ctx.fillRect(start + c * cell, start + r * cell, cell - 0.5, cell - 0.5);
      }
    }
  }

  // OpenCV detected green/accent bounding box + red front corner dot
  ctx.strokeStyle = boxColor;
  ctx.lineWidth = 2;
  ctx.strokeRect(-size * 0.66, -size * 0.66, size * 1.32, size * 1.32);
  ctx.fillStyle = '#E11D48';
  ctx.beginPath();
  ctx.arc(size * 0.66, -size * 0.66, 2.6, 0, Math.PI * 2);
  ctx.fill();

  ctx.restore();
}

export type CameraScaleMode = 'fit' | 'native';

const MockOverheadArucoCanvas: React.FC<{
  fps: number;
  aspectRatio: number;
  scaleMode: CameraScaleMode;
  expanded: boolean;
}> = ({ fps, aspectRatio, scaleMode, expanded }) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const params = useSwarmStore((s) => s.formationParams);
  const selectedTopic = useSwarmStore((s) => s.selectedCameraTopic);

  const w = 640;
  const h = Math.max(200, Math.round(640 / Math.max(0.5, aspectRatio)));

  useEffect(() => {
    const intervalMs = Math.round(1000 / Math.max(5, Math.min(30, fps)));
    const timer = window.setInterval(() => {
      const canvas = canvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }

      // Studio bright matte floor seen from overhead camera
      ctx.fillStyle = '#EEF5FC';
      ctx.fillRect(0, 0, w, h);

      const floorFp = computeVisibleFootprintAtHeight(
        params.ceilingHeight,
        0,
        params.cameraHfovDeg,
        aspectRatio
      );
      const scaleX = (w * 0.46) / Math.max(1.2, floorFp.halfWidthX);
      const scaleY = (h * 0.46) / Math.max(1.0, floorFp.halfWidthY);
      const scale = Math.min(scaleX, scaleY);

      const cx = w * 0.5;
      const cy = h * 0.5;

      // Floor grid tiles
      ctx.strokeStyle = '#D5E4F3';
      ctx.lineWidth = 1;
      for (let gx = -2.5; gx <= 2.5; gx += 0.5) {
        ctx.beginPath();
        ctx.moveTo(cx + gx * scale, 0);
        ctx.lineTo(cx + gx * scale, h);
        ctx.stroke();
      }
      for (let gy = -2.0; gy <= 2.0; gy += 0.5) {
        ctx.beginPath();
        ctx.moveTo(0, cy - gy * scale);
        ctx.lineTo(w, cy - gy * scale);
        ctx.stroke();
      }

      // Ground Origin Tag
      drawSyntheticArucoTag(
        ctx,
        cx,
        cy,
        24,
        0,
        SAFETY_THRESHOLDS.originArucoTagId,
        '#059669'
      );
      ctx.font = 'bold 10px ui-monospace, monospace';
      ctx.fillStyle = '#047857';
      ctx.fillText(
        `ID:${SAFETY_THRESHOLDS.originArucoTagId} ORIGIN`,
        cx + 18,
        cy + 4
      );

      const nowMs = performance.now();
      const debugOverlay = !selectedTopic.toLowerCase().includes('raw');

      for (const id of telemetryBuffer.orderedIds) {
        const d = telemetryBuffer.drones.get(id);
        if (!d || !d.hasOdom) continue;
        const isLost =
          d.lastOdomMs === 0 ||
          nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

        // Perspective projection from z=ceilingHeight
        const camDist = Math.max(0.35, params.ceilingHeight - d.position.z);
        const persp = params.ceilingHeight / camDist;
        const px = cx + d.position.x * scale * persp;
        const py = cy - d.position.y * scale * persp;
        const markerPx = Math.min(46, Math.max(16, 17 * persp));

        if (!isLost) {
          drawSyntheticArucoTag(
            ctx,
            px,
            py,
            markerPx,
            ((d.yawDeg ?? 0) * Math.PI) / 180,
            d.arucoId,
            debugOverlay ? '#10B981' : '#94A3B8'
          );
          if (debugOverlay) {
            ctx.fillStyle = '#0F172A';
            ctx.font = 'bold 10px ui-monospace, monospace';
            ctx.fillText(
              `ID:${d.arucoId} z=${d.position.z.toFixed(2)}m`,
              px + markerPx * 0.75,
              py - 4
            );
          }
        } else if (debugOverlay) {
          ctx.strokeStyle = '#E11D48';
          ctx.setLineDash([3, 3]);
          ctx.strokeRect(px - 14, py - 14, 28, 28);
          ctx.setLineDash([]);
          ctx.fillStyle = '#E11D48';
          ctx.font = 'bold 10px ui-monospace, monospace';
          ctx.fillText(`ID:${d.arucoId} DROPOUT`, px + 16, py);
        }
      }

      // HUD Top Banner (dynamically sized to prevent long topic overflow)
      const hudText = `SIM CAM ${w}x${h} | ${selectedTopic} | ${fps} FPS`;
      ctx.font = 'bold 10px ui-monospace, monospace';
      const hudWidth = Math.min(w - 16, Math.max(220, ctx.measureText(hudText).width + 14));
      ctx.fillStyle = 'rgba(255, 255, 255, 0.88)';
      ctx.fillRect(8, 8, hudWidth, 22);
      ctx.strokeStyle = '#CBDCEB';
      ctx.strokeRect(8, 8, hudWidth, 22);
      ctx.fillStyle = '#0F172A';
      ctx.fillText(hudText, 14, 22, hudWidth - 10);
    }, intervalMs);

    return () => window.clearInterval(timer);
  }, [aspectRatio, fps, h, params, selectedTopic, w]);

  return (
    <canvas
      ref={canvasRef}
      width={w}
      height={h}
      style={
        scaleMode === 'native'
          ? { width: `${w}px`, height: `${h}px` }
          : {
              aspectRatio: `${w} / ${h}`,
              maxWidth: expanded ? '100%' : `${w}px`,
            }
      }
      className={
        scaleMode === 'native'
          ? 'block rounded-lg bg-[#EEF5FC]'
          : 'mx-auto block h-auto w-full rounded-lg bg-[#EEF5FC]'
      }
    />
  );
};

export interface CameraViewportProps {
  show80Fov: boolean;
  scaleMode: CameraScaleMode;
  expanded?: boolean;
  pickCenterMode?: boolean;
  onPickCenterNorm?: (nx: number, ny: number) => void;
  onStatusChange?: (loaded: boolean, errored: boolean, dims: { w: number; h: number } | null) => void;
}

export const CameraViewport: React.FC<CameraViewportProps> = ({
  show80Fov,
  scaleMode,
  expanded = false,
  pickCenterMode = false,
  onPickCenterNorm,
  onStatusChange,
}) => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const videoUrl = useSwarmStore((s) => s.topicConfig.videoUrl);
  const profileId = useSwarmStore((s) => s.topicConfig.profileId);
  const params = useSwarmStore((s) => s.formationParams);
  const selectedCameraTopic = useSwarmStore((s) => s.selectedCameraTopic);
  const cameraFps = useSwarmStore((s) => s.cameraFps);
  const cameraReconnectNonce = useSwarmStore((s) => s.cameraReconnectNonce);
  const reconnectCamera = useSwarmStore((s) => s.reconnectCamera);

  const [streamError, setStreamError] = useState(false);
  const [streamLoaded, setStreamLoaded] = useState(false);
  const [naturalDims, setNaturalDims] = useState<{ w: number; h: number } | null>(
    null
  );

  const activeAspect =
    params.cameraAspectRatio ??
    PROFILE_CAMERA_DEFAULTS[profileId]?.aspectRatio ??
    4 / 3;

  const mjpegUrl = useMemo(
    () =>
      buildVideoStreamUrl(
        videoUrl,
        selectedCameraTopic,
        cameraFps,
        960,
        75,
        cameraReconnectNonce
      ),
    [videoUrl, selectedCameraTopic, cameraFps, cameraReconnectNonce]
  );

  useEffect(() => {
    setStreamError(false);
    setStreamLoaded(false);
    setNaturalDims(null);
    onStatusChange?.(false, false, null);
  }, [mjpegUrl, sourceMode]);

  useEffect(() => {
    if (sourceMode !== 'live' || !streamError) return;
    const retry = window.setTimeout(() => {
      reconnectCamera();
    }, 3500);
    return () => window.clearTimeout(retry);
  }, [sourceMode, streamError, reconnectCamera]);

  const inner80Overlay = show80Fov ? (
    <div
      className="pointer-events-none absolute border-2 border-dashed border-emerald-500/90 bg-emerald-400/5"
      style={{ inset: '10%' }}
    >
      <span className="absolute left-1.5 top-1 rounded bg-emerald-600/90 px-1.5 py-0.5 font-mono text-[9px] font-extrabold tracking-wide text-white shadow-2xs">
        INNER 80% SAFE PLACEMENT ZONE
      </span>
    </div>
  ) : null;

  if (sourceMode === 'mock') {
    const nativeW = 640;
    const nativeH = Math.max(
      200,
      Math.round(640 / Math.max(0.5, activeAspect))
    );
    return (
      <div
        className={
          scaleMode === 'native'
            ? 'max-h-[420px] w-full overflow-auto rounded-lg border border-[#D6E6F7] bg-[#F1F6FC] p-1'
            : 'w-full overflow-hidden rounded-lg border border-[#D6E6F7] bg-[#F1F6FC]'
        }
      >
        <div
          className="relative mx-auto"
          style={
            scaleMode === 'native'
              ? { width: `${nativeW}px`, height: `${nativeH}px` }
              : {
                  aspectRatio: `${nativeW} / ${nativeH}`,
                  maxWidth: expanded ? '100%' : `${nativeW}px`,
                }
          }
        >
          <MockOverheadArucoCanvas
            fps={cameraFps}
            aspectRatio={activeAspect}
            scaleMode={scaleMode}
            expanded={expanded}
          />
          {inner80Overlay}
        </div>
      </div>
    );
  }

  const liveAspectStyle = naturalDims
    ? `${naturalDims.w} / ${naturalDims.h}`
    : `${activeAspect}`;

  return (
    <div
      className={
        scaleMode === 'native'
          ? 'max-h-[420px] w-full overflow-auto rounded-lg border border-[#D6E6F7] bg-[#F1F6FC]'
          : 'w-full overflow-hidden rounded-lg border border-[#D6E6F7] bg-[#F1F6FC]'
      }
    >
      {!streamError ? (
        <div
          className="relative mx-auto"
          style={
            scaleMode === 'native' && naturalDims
              ? {
                  width: `${naturalDims.w}px`,
                  height: `${naturalDims.h}px`,
                }
              : {
                  aspectRatio: liveAspectStyle,
                  maxWidth:
                    !expanded && naturalDims ? `${naturalDims.w}px` : '100%',
                }
          }
        >
          <img
            src={mjpegUrl}
            alt="ROS 2 Overhead MJPEG Feed"
            onClick={(e) => {
              if (!pickCenterMode || !onPickCenterNorm) return;
              const el = e.currentTarget;
              const rect = el.getBoundingClientRect();
              if (rect.width <= 0 || rect.height <= 0) return;
              const nw = el.naturalWidth || rect.width;
              const nh = el.naturalHeight || rect.height;
              const boxAspect = rect.width / rect.height;
              const imgAspect = nw / Math.max(1, nh);
              let drawW = rect.width;
              let drawH = rect.height;
              let offsetX = 0;
              let offsetY = 0;
              if (boxAspect > imgAspect) {
                drawW = rect.height * imgAspect;
                offsetX = (rect.width - drawW) * 0.5;
              } else {
                drawH = rect.width / imgAspect;
                offsetY = (rect.height - drawH) * 0.5;
              }
              const nx = (e.clientX - rect.left - offsetX) / Math.max(1, drawW);
              const ny = (e.clientY - rect.top - offsetY) / Math.max(1, drawH);
              if (nx < 0 || nx > 1 || ny < 0 || ny > 1) return;
              onPickCenterNorm(nx, ny);
            }}
            onLoad={(e) => {
              const nw = e.currentTarget.naturalWidth;
              const nh = e.currentTarget.naturalHeight;
              const dims = nw > 0 && nh > 0 ? { w: nw, h: nh } : null;
              setNaturalDims(dims);
              setStreamLoaded(true);
              setStreamError(false);
              onStatusChange?.(true, false, dims);
            }}
            onError={() => {
              setStreamError(true);
              setStreamLoaded(false);
              onStatusChange?.(false, true, null);
            }}
            style={
              scaleMode === 'native' && naturalDims
                ? { width: `${naturalDims.w}px`, height: `${naturalDims.h}px` }
                : undefined
            }
            className={`${
              scaleMode === 'native' && naturalDims
                ? 'block object-contain'
                : 'block h-full w-full object-contain'
            } ${pickCenterMode ? 'cursor-crosshair ring-2 ring-fuchsia-500/80' : ''}`}
          />
          {pickCenterMode && (
            <div className="pointer-events-none absolute left-2 top-2 rounded-md border border-fuchsia-400/80 bg-slate-900/80 px-2 py-1 font-mono text-[10px] font-bold text-fuchsia-200 shadow-sm">
              Click anywhere on floor to set circle center (Esc to cancel)
            </div>
          )}
          {streamLoaded && inner80Overlay}
        </div>
      ) : (
        <div
          className="flex w-full flex-col items-center justify-center gap-1.5 px-4 py-8 text-center"
          style={{ aspectRatio: liveAspectStyle }}
        >
          <Camera className="h-6 w-6 text-[#0284C7]" />
          <p className="text-xs font-semibold text-[#0F172A]">
            MJPEG Stream Offline — Retrying automatically...
          </p>
          <p className="font-mono text-[11px] text-[#475569]">
            Start{' '}
            <code className="rounded bg-white px-1 py-0.5">
              ros2 run ground_control video_server
            </code>{' '}
            ({videoUrl})
          </p>
        </div>
      )}
    </div>
  );
};

export const CameraPanel: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const defaultCameraTopic = useSwarmStore(
    (s) => s.topicConfig.defaultCameraTopic
  );
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);
  const videoTopics = useSwarmStore((s) => s.videoTopics);
  const profileId = useSwarmStore((s) => s.topicConfig.profileId);
  const params = useSwarmStore((s) => s.formationParams);
  const selectedCameraTopic = useSwarmStore((s) => s.selectedCameraTopic);
  const cameraFps = useSwarmStore((s) => s.cameraFps);
  const arucoFloorStatus = useSwarmStore((s) => s.arucoFloorStatus);

  const setSelectedCameraTopic = useSwarmStore(
    (s) => s.setSelectedCameraTopic
  );
  const setCameraFps = useSwarmStore((s) => s.setCameraFps);
  const reconnectCamera = useSwarmStore((s) => s.reconnectCamera);
  const sendFloorCalCmd = useSwarmStore((s) => s.sendFloorCalCmd);
  const setCameraCenterNorm = useSwarmStore((s) => s.setCameraCenterNorm);

  const [streamError, setStreamError] = useState(false);
  const [streamLoaded, setStreamLoaded] = useState(false);
  const [naturalDims, setNaturalDims] = useState<{ w: number; h: number } | null>(
    null
  );
  const [expanded, setExpanded] = useState(false);
  const [scaleMode, setScaleMode] = useState<CameraScaleMode>('fit');
  const [show80Fov, setShow80Fov] = useState(false);
  const [pickCenterMode, setPickCenterMode] = useState(false);

  useEffect(() => {
    if (!expanded && !pickCenterMode) return;
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        if (pickCenterMode) {
          setPickCenterMode(false);
        } else {
          setExpanded(false);
        }
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [expanded, pickCenterMode]);

  const activeAspect =
    params.cameraAspectRatio ??
    PROFILE_CAMERA_DEFAULTS[profileId]?.aspectRatio ??
    4 / 3;
  const mockNativeDims = {
    w: 640,
    h: Math.max(200, Math.round(640 / Math.max(0.5, activeAspect))),
  };
  const displayedNativeDims =
    sourceMode === 'mock' ? mockNativeDims : naturalDims;

  const availableImageTopics = useMemo(() => {
    const map = new Map<string, string>();
    for (const vt of videoTopics) {
      map.set(vt.name, vt.type);
    }
    for (const wt of discoveredTopics) {
      if (wt.is_image) {
        map.set(wt.name, wt.type);
      }
    }
    if (defaultCameraTopic && !map.has(defaultCameraTopic)) {
      map.set(defaultCameraTopic, 'sensor_msgs/msg/Image');
    }
    if (selectedCameraTopic && !map.has(selectedCameraTopic)) {
      map.set(selectedCameraTopic, 'sensor_msgs/msg/Image');
    }
    return Array.from(map.entries()).map(([name, type]) => ({ name, type }));
  }, [videoTopics, discoveredTopics, defaultCameraTopic, selectedCameraTopic]);

  const panelBody = (
    <div
      data-tour="camera-panel"
      className={`flex flex-col rounded-xl border border-[#D6E6F7] bg-white shadow-studio ${
        expanded ? 'w-full max-w-5xl' : ''
      }`}
    >
      {/* Header Controls */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#D6E6F7] px-3 py-2">
        <div className="flex items-center gap-1.5">
          <Camera className="h-4 w-4 text-[#0284C7]" />
          <span className="text-xs font-bold text-[#0F172A]">
            Overhead Camera
          </span>
          <span
            className={`rounded-full px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold ${
              sourceMode === 'mock'
                ? 'border border-amber-200 bg-amber-50 text-amber-700'
                : streamLoaded && !streamError
                  ? 'border border-emerald-200 bg-emerald-50 text-emerald-700'
                  : 'border border-rose-200 bg-rose-50 text-rose-700'
            }`}
          >
            {sourceMode === 'mock'
              ? `SIM ${cameraFps} FPS`
              : streamLoaded && !streamError
                ? `LIVE ${cameraFps} FPS${naturalDims ? ` (${naturalDims.w}×${naturalDims.h})` : ''}`
                : 'WAITING'}
          </span>
          {sourceMode === 'live' && (
            <span
              title={
                arucoFloorStatus.processFps !== null
                  ? `Live ArUco localization loop speed (/aruco/diagnostics)${
                      arucoFloorStatus.frameAgeMs !== null
                        ? ` · frame age ${arucoFloorStatus.frameAgeMs.toFixed(0)} ms`
                        : ''
                    }`
                  : 'Awaiting live /aruco/diagnostics process FPS'
              }
              className={`rounded-full border px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold ${
                arucoFloorStatus.processFps === null
                  ? 'border-slate-200 bg-slate-100 text-slate-600'
                  : arucoFloorStatus.processFps >= 20
                    ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
                    : arucoFloorStatus.processFps >= 12
                      ? 'border-amber-300 bg-amber-50 text-amber-800'
                      : 'border-rose-300 bg-rose-50 text-rose-700'
              }`}
            >
              {arucoFloorStatus.processFps !== null
                ? `PROC ${arucoFloorStatus.processFps.toFixed(1)} FPS`
                : 'PROC -- FPS'}
            </span>
          )}
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <select
            aria-label="ROS Image Topic"
            value={selectedCameraTopic}
            onChange={(e) => setSelectedCameraTopic(e.target.value)}
            className="max-w-[165px] truncate rounded-md border border-[#D6E6F7] bg-[#F1F6FC] px-2 py-1 font-mono text-[11px] font-medium text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
          >
            {availableImageTopics.map((t) => (
              <option key={t.name} value={t.name}>
                {t.name}
              </option>
            ))}
          </select>

          <select
            aria-label="Stream FPS"
            value={cameraFps}
            onChange={(e) =>
              setCameraFps(Number(e.target.value) as 15 | 24 | 30)
            }
            className="rounded-md border border-[#D6E6F7] bg-[#F1F6FC] px-1.5 py-1 font-mono tabular-nums text-[11px] font-semibold text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
          >
            <option value={24}>24 FPS</option>
            <option value={30}>30 FPS</option>
            <option value={15}>15 FPS Eco</option>
          </select>

          <button
            type="button"
            onClick={() =>
              setScaleMode((m) => (m === 'fit' ? 'native' : 'fit'))
            }
            title="Toggle proportional Fit vs 1:1 Native pixel scale"
            className={`rounded-md border px-2 py-1 font-mono text-[10px] font-bold transition ${
              scaleMode === 'native'
                ? 'border-[#0284C7] bg-[#0284C7] text-white'
                : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569] hover:bg-[#EBF4FF]'
            }`}
          >
            {scaleMode === 'native' ? '1:1 Native' : 'Fit'}
          </button>

          {scaleMode === 'native' && displayedNativeDims && (
            <span className="rounded border border-[#CBE0F5] bg-[#EFF6FF] px-1.5 py-0.5 font-mono tabular-nums text-[9px] font-bold text-[#0284C7]">
              {displayedNativeDims.w}×{displayedNativeDims.h} native
            </span>
          )}

          <button
            type="button"
            data-tour="camera-80-fov"
            onClick={() => setShow80Fov((v) => !v)}
            title="Toggle Inner 80% Safe Placement Zone Overlay"
            className={`flex items-center gap-1 rounded-md border px-2 py-1 font-mono text-[10px] font-bold transition ${
              show80Fov
                ? 'border-emerald-500 bg-emerald-600 text-white'
                : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569] hover:bg-[#EBF4FF]'
            }`}
          >
            <Scan className="h-3 w-3" />
            <span>80% FOV</span>
          </button>

          <button
            type="button"
            onClick={reconnectCamera}
            title="Reconnect MJPEG Stream"
            className="rounded-md border border-[#D6E6F7] bg-[#F8FBFF] p-1 text-[#475569] hover:bg-[#EBF4FF] hover:text-[#0284C7]"
          >
            <RefreshCw className="h-3.5 w-3.5" />
          </button>

          <button
            type="button"
            onClick={() => setExpanded((v) => !v)}
            title={expanded ? 'Exit Expanded View' : 'Expand Camera View'}
            className="rounded-md border border-[#D6E6F7] bg-[#F8FBFF] p-1 text-[#475569] hover:bg-[#EBF4FF] hover:text-[#0284C7]"
          >
            {expanded ? (
              <Minimize2 className="h-3.5 w-3.5" />
            ) : (
              <Maximize2 className="h-3.5 w-3.5" />
            )}
          </button>
        </div>
      </div>

      {/* Native-Aspect Viewport */}
      <div className="relative p-2.5">
        <CameraViewport
          show80Fov={show80Fov}
          scaleMode={scaleMode}
          expanded={expanded}
          pickCenterMode={pickCenterMode}
          onPickCenterNorm={(nx, ny) => {
            setPickCenterMode(false);
            void setCameraCenterNorm(nx, ny);
          }}
          onStatusChange={(loaded, errored, dims) => {
            setStreamLoaded(loaded);
            setStreamError(errored);
            setNaturalDims(dims);
          }}
        />
      </div>

      {/* Overhead ArUco Floor Calibration & Track Bar (replaces OpenCV GUI hotkeys) */}
      {sourceMode === 'live' && (profileId === 'hardware_pluto' || arucoFloorStatus.hasDiagnostics) && (
        <div className="flex flex-wrap items-center justify-between gap-2 border-t border-[#D6E6F7] bg-[#F8FBFF] px-3 py-2 rounded-b-xl">
          <div className="flex items-center gap-1.5 text-[11px]">
            <span className="font-bold text-[#0F172A]">Floor Calibration:</span>
            {arucoFloorStatus.floorSampling ? (
              <span className="rounded-full border border-amber-300 bg-amber-50 px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold text-amber-800 animate-pulse">
                Sampling {arucoFloorStatus.floorSampleProgress}/{arucoFloorStatus.floorSampleTarget}
              </span>
            ) : !arucoFloorStatus.hasDiagnostics ? (
              <span className="rounded-full border border-slate-200 bg-white px-2 py-0.5 font-mono text-[10px] font-semibold text-[#475569]">
                N/A (awaiting /aruco/diagnostics)
              </span>
            ) : arucoFloorStatus.originLocked ? (
              <span className="rounded-full border border-emerald-200 bg-emerald-50 px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold text-emerald-800">
                Floor OK · {arucoFloorStatus.floorPoints ?? 0} pts
                {arucoFloorStatus.floorRmsCm !== null ? ` · RMS ${arucoFloorStatus.floorRmsCm.toFixed(2)} cm` : ''}
              </span>
            ) : (
              <span className="rounded-full border border-amber-200 bg-amber-50 px-2 py-0.5 font-mono tabular-nums text-[10px] font-bold text-amber-800">
                Uncalibrated ({arucoFloorStatus.floorPoints ?? 0}/6 pts)
              </span>
            )}
          </div>

          <div className="flex flex-wrap items-center gap-1">
            {arucoFloorStatus.floorSampling ? (
              <button
                type="button"
                onClick={() => void sendFloorCalCmd('cancel_sample')}
                title="Cancel in-progress 30-frame floor point sampling"
                className="inline-flex items-center gap-1 rounded-md border border-amber-300 bg-amber-50 px-2 py-1 font-mono text-[10px] font-bold text-amber-800 hover:bg-amber-100"
              >
                <Crosshair className="h-3 w-3" />
                <span>Cancel Sample</span>
              </button>
            ) : (
              <button
                type="button"
                onClick={() => void sendFloorCalCmd('add_point')}
                title="Rest drone on floor and sample 30 frames (replaces OpenCV 'P')"
                className="inline-flex items-center gap-1 rounded-md border border-[#CBE0F5] bg-white px-2 py-1 font-mono text-[10px] font-bold text-[#0284C7] hover:bg-[#EFF6FF]"
              >
                <Crosshair className="h-3 w-3" />
                <span>+ Floor Pt</span>
              </button>
            )}
            <button
              type="button"
              onClick={() => void sendFloorCalCmd('undo')}
              disabled={(arucoFloorStatus.floorPoints ?? 0) === 0}
              title="Undo last floor point (replaces OpenCV 'U')"
              className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-white px-2 py-1 font-mono text-[10px] font-bold text-[#475569] hover:bg-[#F1F6FC] disabled:opacity-40"
            >
              <Undo2 className="h-3 w-3" />
              <span>Undo</span>
            </button>
            <button
              type="button"
              onClick={() => void sendFloorCalCmd('clear')}
              disabled={(arucoFloorStatus.floorPoints ?? 0) === 0 && !arucoFloorStatus.floorSampling}
              title="Clear all floor calibration points and stop sampling (replaces OpenCV 'X')"
              className="inline-flex items-center gap-1 rounded-md border border-rose-200 bg-white px-2 py-1 font-mono text-[10px] font-bold text-rose-700 hover:bg-rose-50 disabled:opacity-40"
            >
              <Trash2 className="h-3 w-3" />
              <span>Clear</span>
            </button>
            <button
              type="button"
              onClick={() => void sendFloorCalCmd('reset_tracks')}
              title="Reset Kalman filter tracks (replaces OpenCV 'R')"
              className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-white px-2 py-1 font-mono text-[10px] font-bold text-[#475569] hover:bg-[#F1F6FC]"
            >
              <RotateCcw className="h-3 w-3" />
              <span>Reset Tracks</span>
            </button>
            <button
              type="button"
              onClick={() => setPickCenterMode((v) => !v)}
              disabled={!arucoFloorStatus.originLocked}
              title="Click on the camera feed with mouse pointer to set circular formation center"
              className={`inline-flex items-center gap-1 rounded-md border px-2 py-1 font-mono text-[10px] font-bold transition disabled:opacity-40 ${
                pickCenterMode
                  ? 'border-fuchsia-500 bg-fuchsia-600 text-white'
                  : 'border-fuchsia-300 bg-fuchsia-50 text-fuchsia-800 hover:bg-fuchsia-100'
              }`}
            >
              <Target className="h-3 w-3" />
              <span>{pickCenterMode ? 'Click Feed...' : 'Set Center'}</span>
            </button>
            <button
              type="button"
              onClick={() => {
                setPickCenterMode(false);
                void sendFloorCalCmd('reset_center');
              }}
              disabled={!arucoFloorStatus.originLocked}
              title="Reset circular formation center to world origin (0, 0)"
              className="inline-flex items-center gap-1 rounded-md border border-[#D6E6F7] bg-white px-2 py-1 font-mono text-[10px] font-bold text-[#475569] hover:bg-[#F1F6FC] disabled:opacity-40"
            >
              <span>
                Center ({(arucoFloorStatus.circleCenterM?.[0] ?? 0).toFixed(2)},{' '}
                {(arucoFloorStatus.circleCenterM?.[1] ?? 0).toFixed(2)})m → (0,0)
              </span>
            </button>
          </div>
        </div>
      )}
    </div>
  );

  if (!expanded) return panelBody;

  return (
    <>
      <div className="flex flex-col items-center justify-center rounded-xl border border-dashed border-[#CBE0F5] bg-[#F8FBFF] p-8 text-center">
        <Camera className="h-5 w-5 text-[#0284C7]" />
        <p className="mt-1 text-xs font-bold text-[#0F172A]">
          Camera Expanded in Overlay
        </p>
      </div>
      <div className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/35 p-6 backdrop-blur-sm">
        {panelBody}
      </div>
    </>
  );
};
