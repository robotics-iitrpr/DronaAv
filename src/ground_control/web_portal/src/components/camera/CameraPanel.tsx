import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Camera, Maximize2, Minimize2, RefreshCw } from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { buildVideoStreamUrl } from '../../config/topicConfig';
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

const MockOverheadArucoCanvas: React.FC<{ fps: number }> = ({ fps }) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const params = useSwarmStore((s) => s.formationParams);
  const selectedTopic = useSwarmStore((s) => s.selectedCameraTopic);

  useEffect(() => {
    const intervalMs = Math.round(1000 / Math.max(5, Math.min(30, fps)));
    const timer = window.setInterval(() => {
      const canvas = canvasRef.current;
      if (!canvas) return;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;

      const w = 640;
      const h = 360;
      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }

      // Studio bright matte floor seen from 10ft overhead camera
      ctx.fillStyle = '#EEF5FC';
      ctx.fillRect(0, 0, w, h);

      const floorFp = computeVisibleFootprintAtHeight(
        params.ceilingHeight,
        0,
        params.cameraHfovDeg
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

      // Ground Origin Tag ID 100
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
      ctx.fillText('ID:100 ORIGIN', cx + 18, cy + 4);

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

      // HUD Top Banner
      ctx.fillStyle = 'rgba(255, 255, 255, 0.88)';
      ctx.fillRect(8, 8, 310, 22);
      ctx.strokeStyle = '#CBDCEB';
      ctx.strokeRect(8, 8, 310, 22);
      ctx.fillStyle = '#0F172A';
      ctx.font = 'bold 10px ui-monospace, monospace';
      ctx.fillText(
        `SIM OVERHEAD CAM | ${selectedTopic} | ${fps} FPS`,
        14,
        22
      );
    }, intervalMs);

    return () => window.clearInterval(timer);
  }, [fps, params, selectedTopic]);

  return (
    <canvas
      ref={canvasRef}
      className="aspect-video w-full rounded-lg bg-[#EEF5FC] object-cover"
    />
  );
};

export const CameraPanel: React.FC = () => {
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const videoUrl = useSwarmStore((s) => s.topicConfig.videoUrl);
  const defaultCameraTopic = useSwarmStore(
    (s) => s.topicConfig.defaultCameraTopic
  );
  const discoveredTopics = useSwarmStore((s) => s.discoveredTopics);
  const videoTopics = useSwarmStore((s) => s.videoTopics);
  const selectedCameraTopic = useSwarmStore((s) => s.selectedCameraTopic);
  const cameraFps = useSwarmStore((s) => s.cameraFps);
  const cameraReconnectNonce = useSwarmStore((s) => s.cameraReconnectNonce);

  const setSelectedCameraTopic = useSwarmStore(
    (s) => s.setSelectedCameraTopic
  );
  const setCameraFps = useSwarmStore((s) => s.setCameraFps);
  const reconnectCamera = useSwarmStore((s) => s.reconnectCamera);

  const [streamError, setStreamError] = useState(false);
  const [streamLoaded, setStreamLoaded] = useState(false);
  const [expanded, setExpanded] = useState(false);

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
    if (defaultCameraTopic) {
      if (!map.has(defaultCameraTopic)) {
        map.set(defaultCameraTopic, 'sensor_msgs/msg/Image');
      }
    }
    if (selectedCameraTopic && !map.has(selectedCameraTopic)) {
      map.set(selectedCameraTopic, 'sensor_msgs/msg/Image');
    }
    return Array.from(map.entries()).map(([name, type]) => ({ name, type }));
  }, [videoTopics, discoveredTopics, defaultCameraTopic, selectedCameraTopic]);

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

  // Automatic retry every 3.5s if live MJPEG stream encounters error
  useEffect(() => {
    setStreamError(false);
    setStreamLoaded(false);
  }, [mjpegUrl, sourceMode]);

  useEffect(() => {
    if (sourceMode !== 'live' || !streamError) return;
    const retry = window.setTimeout(() => {
      reconnectCamera();
    }, 3500);
    return () => window.clearTimeout(retry);
  }, [sourceMode, streamError, reconnectCamera]);

  const panelBody = (
    <div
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
                ? 'bg-amber-50 text-amber-700 border border-amber-200'
                : streamLoaded && !streamError
                  ? 'bg-emerald-50 text-emerald-700 border border-emerald-200'
                  : 'bg-rose-50 text-rose-700 border border-rose-200'
            }`}
          >
            {sourceMode === 'mock'
              ? `SIM ${cameraFps} FPS`
              : streamLoaded && !streamError
                ? `LIVE ${cameraFps} FPS`
                : 'WAITING'}
          </span>
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <select
            aria-label="ROS Image Topic"
            value={selectedCameraTopic}
            onChange={(e) => setSelectedCameraTopic(e.target.value)}
            className="max-w-[185px] truncate rounded-md border border-[#D6E6F7] bg-[#F1F6FC] px-2 py-1 font-mono text-[11px] font-medium text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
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

      {/* 16:9 Viewport */}
      <div className="relative p-2.5">
        {sourceMode === 'mock' ? (
          <MockOverheadArucoCanvas fps={cameraFps} />
        ) : (
          <div className="relative aspect-video w-full overflow-hidden rounded-lg border border-[#D6E6F7] bg-[#F1F6FC]">
            {!streamError ? (
              <img
                src={mjpegUrl}
                alt="ROS 2 Overhead MJPEG Feed"
                onLoad={() => {
                  setStreamLoaded(true);
                  setStreamError(false);
                }}
                onError={() => {
                  setStreamError(true);
                  setStreamLoaded(false);
                }}
                className="h-full w-full object-contain"
              />
            ) : (
              <div className="flex h-full flex-col items-center justify-center gap-1.5 px-4 text-center">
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
        )}
      </div>
    </div>
  );

  if (!expanded) return panelBody;

  return (
    <>
      {panelBody}
      <div className="fixed inset-0 z-50 flex items-center justify-center bg-slate-900/35 p-6 backdrop-blur-sm">
        {panelBody}
      </div>
    </>
  );
};
