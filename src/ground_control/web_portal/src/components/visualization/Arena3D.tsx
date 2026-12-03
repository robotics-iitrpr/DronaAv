import React, { useMemo, useRef, useState } from 'react';
import { Canvas, useFrame } from '@react-three/fiber';
import { Billboard, Html, Line, OrbitControls } from '@react-three/drei';
import { ShieldAlert } from 'lucide-react';
import * as THREE from 'three';
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib';
import { SAFETY_THRESHOLDS, TRAIL_HISTORY_POINTS } from '../../config/constants';
import { computeVisibleFootprintAtHeight } from '../../store/analytics';
import { useSwarmStore } from '../../store/swarmStore';
import { telemetryBuffer } from '../../store/telemetryBuffer';
import type {
  FormationParams,
  OverlayVisibility,
  SwarmTaskMode,
  Vec3,
} from '../../types/swarm';

/** Convert ROS ENU (x, y, z_up) to Three.js (x, y_up=z, z_depth=-y) */
function enuToThree(p: Vec3): [number, number, number] {
  return [p.x, p.z, -p.y];
}

function getDriftColorHex(errM: number): string {
  if (errM < SAFETY_THRESHOLDS.driftGoodMaxM) return '#059669';
  if (errM <= SAFETY_THRESHOLDS.driftWarnMaxM) return '#D97706';
  return '#E11D48';
}

interface CameraPreset {
  name: string;
  pos: [number, number, number];
  target: [number, number, number];
}

const CAMERA_PRESETS: Record<'iso' | 'side' | 'top', CameraPreset> = {
  iso: { name: 'Isometric', pos: [3.2, 2.55, 3.2], target: [0, 0.95, 0] },
  side: { name: 'Side Elevation', pos: [4.2, 1.25, 0.01], target: [0, 1.0, 0] },
  top: { name: 'Top-Down', pos: [0.01, 4.9, 0.01], target: [0, 0, 0] },
};

const TARGET_RETICLE_CIRCLE: [number, number, number][] = Array.from(
  { length: 49 },
  (_, idx) => {
    const ang = (idx / 48) * Math.PI * 2;
    const r = 0.092;
    return [Math.cos(ang) * r, Math.sin(ang) * r, 0];
  }
);

/**
 * Fits a phase-coherent sinusoidal wave passing strictly through sorted collinear ROS target poses.
 */
function sampleCollinearWaveThroughTargets(
  sortedTargets: Vec3[],
  denseSamples = 64
): [number, number, number][] {
  const n = sortedTargets.length;
  if (n < 2) return [];

  const pFirst = sortedTargets[0];
  const pLast = sortedTargets[n - 1];
  const meanZ = sortedTargets.reduce((s, p) => s + p.z, 0) / n;

  // Estimate dominant traveling-wave harmonic phase & amplitude across the N collinear stations
  let sinProj = 0;
  let cosProj = 0;
  for (let i = 0; i < n; i += 1) {
    const theta = (-2 * Math.PI * i) / n;
    const dz = sortedTargets[i].z - meanZ;
    sinProj += dz * Math.cos(theta);
    cosProj += dz * Math.sin(theta);
  }
  const estPhase = Math.atan2(sinProj, cosProj);
  const estAmp =
    n === 2
      ? Math.abs(sortedTargets[0].z - meanZ)
      : (2 / n) * Math.hypot(sinProj, cosProj);

  // Compute exact residuals at each discrete drone target so the curve passes 100% through every target
  const knotResiduals = sortedTargets.map((p, i) => {
    const harmonicZ =
      meanZ + estAmp * Math.sin(estPhase - (2 * Math.PI * i) / n);
    return p.z - harmonicZ;
  });

  const out: [number, number, number][] = [];
  for (let s = 0; s <= denseSamples; s += 1) {
    const u = s / denseSamples; // 0..1 from first to last drone
    const continuousIdx = u * (n - 1);
    const segIdx = Math.min(n - 2, Math.floor(continuousIdx));
    const segFrac = continuousIdx - segIdx;

    const x = pFirst.x + (pLast.x - pFirst.x) * u;
    const y = pFirst.y + (pLast.y - pFirst.y) * u;
    const harmonicZ =
      meanZ + estAmp * Math.sin(estPhase - (2 * Math.PI * continuousIdx) / n);
    const blendedResidual =
      knotResiduals[segIdx] * (1 - segFrac) + knotResiduals[segIdx + 1] * segFrac;
    const z = harmonicZ + blendedResidual;
    out.push(enuToThree({ x, y, z }));
  }
  return out;
}

const StudioFloorAndAxes: React.FC<{
  params: FormationParams;
  hideLabels: boolean;
}> = ({ params, hideLabels }) => {
  const gridSpan = Math.max(
    4.4,
    params.geofenceHalfX * 2.2,
    params.geofenceHalfY * 2.2
  );
  const divisions = Math.round(gridSpan * 2);

  return (
    <group>
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.004, 0]}>
        <planeGeometry args={[gridSpan, gridSpan]} />
        <meshBasicMaterial color="#EFF6FF" />
      </mesh>

      <gridHelper
        args={[gridSpan, divisions, '#94B8D7', '#D5E5F5']}
        position={[0, 0, 0]}
      />

      {/* Arena Floor Origin Reference Marker (0,0,0) */}
      <group position={[0, 0.002, 0]}>
        <mesh rotation={[-Math.PI / 2, 0, 0]}>
          <planeGeometry args={[0.24, 0.24]} />
          <meshBasicMaterial color="#FFFFFF" />
        </mesh>
        <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.001, 0]}>
          <planeGeometry args={[0.18, 0.18]} />
          <meshBasicMaterial color="#1E293B" />
        </mesh>
        {!hideLabels && (
          <Html position={[0.22, 0.04, 0.22]} center zIndexRange={[10, 0]}>
            <div className="pointer-events-none whitespace-nowrap rounded border border-[#CBDCEB] bg-white/90 px-1.5 py-0.5 font-mono text-[9px] font-bold text-[#0F172A] shadow-xs">
              ID 100 (0,0,0)
            </div>
          </Html>
        )}
      </group>

      {/* X, Y, Z Axis Beams & Metric Labels */}
      <Line
        points={[
          [0, 0.005, 0],
          [1.6, 0.005, 0],
        ]}
        color="#E11D48"
        lineWidth={2}
      />
      {!hideLabels && (
        <Html position={[1.72, 0.05, 0]} center zIndexRange={[10, 0]}>
          <span className="pointer-events-none whitespace-nowrap rounded bg-rose-50 px-1.5 py-0.5 font-mono text-[9px] font-bold text-rose-700 border border-rose-200">
            +X (m)
          </span>
        </Html>
      )}

      <Line
        points={[
          [0, 0.005, 0],
          [0, 0.005, -1.6],
        ]}
        color="#059669"
        lineWidth={2}
      />
      {!hideLabels && (
        <Html position={[0, 0.05, -1.72]} center zIndexRange={[10, 0]}>
          <span className="pointer-events-none whitespace-nowrap rounded bg-emerald-50 px-1.5 py-0.5 font-mono text-[9px] font-bold text-emerald-700 border border-emerald-200">
            +Y (m)
          </span>
        </Html>
      )}

      <Line
        points={[
          [0, 0, 0],
          [0, 1.8, 0],
        ]}
        color="#0284C7"
        lineWidth={2}
      />
      {!hideLabels && (
        <Html position={[0, 1.9, 0]} center zIndexRange={[10, 0]}>
          <span className="pointer-events-none whitespace-nowrap rounded bg-sky-50 px-1.5 py-0.5 font-mono text-[9px] font-bold text-sky-700 border border-sky-200">
            +Z (m)
          </span>
        </Html>
      )}
    </group>
  );
};

const GeofenceWireframe: React.FC<{ params: FormationParams }> = ({
  params,
}) => {
  const hx = params.geofenceHalfX;
  const hy = params.geofenceHalfY;
  const mz = params.geofenceMaxZ;

  const corners = useMemo(() => {
    const b0: [number, number, number] = [-hx, 0, -hy];
    const b1: [number, number, number] = [hx, 0, -hy];
    const b2: [number, number, number] = [hx, 0, hy];
    const b3: [number, number, number] = [-hx, 0, hy];
    const t0: [number, number, number] = [-hx, mz, -hy];
    const t1: [number, number, number] = [hx, mz, -hy];
    const t2: [number, number, number] = [hx, mz, hy];
    const t3: [number, number, number] = [-hx, mz, hy];
    return { b0, b1, b2, b3, t0, t1, t2, t3 };
  }, [hx, hy, mz]);

  return (
    <group>
      <Line
        points={[corners.b0, corners.b1, corners.b2, corners.b3, corners.b0]}
        color="#64748B"
        lineWidth={1.2}
        dashed
        dashSize={0.12}
        gapSize={0.08}
      />
      <Line
        points={[corners.t0, corners.t1, corners.t2, corners.t3, corners.t0]}
        color="#94A3B8"
        lineWidth={1}
        dashed
        dashSize={0.12}
        gapSize={0.08}
      />
      <Line points={[corners.b0, corners.t0]} color="#CBD5E1" lineWidth={1} />
      <Line points={[corners.b1, corners.t1]} color="#CBD5E1" lineWidth={1} />
      <Line points={[corners.b2, corners.t2]} color="#CBD5E1" lineWidth={1} />
      <Line points={[corners.b3, corners.t3]} color="#CBD5E1" lineWidth={1} />
    </group>
  );
};

/**
 * Renders the 10 ft overhead camera frustum pyramid with its horizontal cross-section square
 * anchored directly at the drones' live formation mean height (instead of floating at wave crest).
 */
const OverheadCameraFovFrustum: React.FC<{
  params: FormationParams;
  modeAvailable: boolean;
  hideLabels: boolean;
}> = ({ params, modeAvailable, hideLabels }) => {
  const [planeZ, setPlaneZ] = useState<number>(params.zBase);
  const lastCheckRef = useRef(0);
  const planeZRef = useRef(params.zBase);

  useFrame(({ clock }) => {
    const t = clock.getElapsedTime();
    if (t - lastCheckRef.current < 0.08) return;
    lastCheckRef.current = t;

    const nextMeanZ = modeAvailable
      ? telemetryBuffer.computeMeanFormationZ(params.zBase, params.ceilingHeight)
      : Math.max(0.12, Math.min(params.ceilingHeight - 0.15, params.zBase));

    if (Math.abs(nextMeanZ - planeZRef.current) > 0.008) {
      planeZRef.current = nextMeanZ;
      setPlaneZ(nextMeanZ);
    }
  });

  const apexY = params.ceilingHeight;
  const aspectRatio = params.cameraAspectRatio ?? 4 / 3;
  const wideAxis = params.cameraWideAxis ?? 'Y';
  const dualCamOffsetX =
    wideAxis === 'Y' && params.numDrones !== 4
      ? (params.cameraOffsetX ?? 0.30)
      : 0;
  const floorFp = computeVisibleFootprintAtHeight(
    params.ceilingHeight,
    0,
    params.cameraHfovDeg,
    aspectRatio,
    wideAxis,
    dualCamOffsetX
  );
  const meanFp = computeVisibleFootprintAtHeight(
    params.ceilingHeight,
    planeZ,
    params.cameraHfovDeg,
    aspectRatio,
    wideAxis,
    dualCamOffsetX
  );

  const apex: [number, number, number] = [0, apexY, 0];
  const f0: [number, number, number] = [
    -floorFp.halfWidthX,
    0.004,
    -floorFp.halfWidthY,
  ];
  const f1: [number, number, number] = [
    floorFp.halfWidthX,
    0.004,
    -floorFp.halfWidthY,
  ];
  const f2: [number, number, number] = [
    floorFp.halfWidthX,
    0.004,
    floorFp.halfWidthY,
  ];
  const f3: [number, number, number] = [
    -floorFp.halfWidthX,
    0.004,
    floorFp.halfWidthY,
  ];

  const m0: [number, number, number] = [
    -meanFp.halfWidthX,
    planeZ,
    -meanFp.halfWidthY,
  ];
  const m1: [number, number, number] = [
    meanFp.halfWidthX,
    planeZ,
    -meanFp.halfWidthY,
  ];
  const m2: [number, number, number] = [
    meanFp.halfWidthX,
    planeZ,
    meanFp.halfWidthY,
  ];
  const m3: [number, number, number] = [
    -meanFp.halfWidthX,
    planeZ,
    meanFp.halfWidthY,
  ];

  return (
    <group>
      <mesh position={apex}>
        <boxGeometry args={[0.14, 0.07, 0.1]} />
        <meshStandardMaterial color="#0284C7" />
      </mesh>
      {!hideLabels && (
        <Html position={[0, apexY + 0.12, 0]} center zIndexRange={[10, 0]}>
          <div className="pointer-events-none whitespace-nowrap rounded border border-sky-200 bg-sky-50/95 px-1.5 py-0.5 font-mono text-[9px] font-bold text-sky-800 shadow-xs">
            10ft Cam ({params.ceilingHeight.toFixed(2)}m, {params.cameraHfovDeg}°)
          </div>
        </Html>
      )}

      <Line
        points={[apex, f0]}
        color="#38BDF8"
        lineWidth={1}
        transparent
        opacity={0.45}
      />
      <Line
        points={[apex, f1]}
        color="#38BDF8"
        lineWidth={1}
        transparent
        opacity={0.45}
      />
      <Line
        points={[apex, f2]}
        color="#38BDF8"
        lineWidth={1}
        transparent
        opacity={0.45}
      />
      <Line
        points={[apex, f3]}
        color="#38BDF8"
        lineWidth={1}
        transparent
        opacity={0.45}
      />

      {/* FOV Slice Square at Drones' Mean Formation Position Height */}
      <Line
        points={[m0, m1, m2, m3, m0]}
        color="#0284C7"
        lineWidth={1.35}
        dashed
        dashSize={0.09}
        gapSize={0.06}
        transparent
        opacity={0.68}
      />
    </group>
  );
};

interface LineOverlayRenderState {
  wavePts: [number, number, number][];
  baselinePts: [[number, number, number], [number, number, number]] | null;
  targetSpanPts: [[number, number, number], [number, number, number]] | null;
  slotTicks: Array<[[number, number, number], [number, number, number]]>;
  stems: Array<[[number, number, number], [number, number, number]]>;
}

/**
 * Plots ONLY genuine received ROS target poses when the selected mode is available & valid.
 * Never connects circular poses as a broken line wave.
 */
const RosTargetFormationCurve3D: React.FC<{
  mode: SwarmTaskMode;
  lineAxis: 'X' | 'Y';
  modeAvailable: boolean;
}> = ({ mode, lineAxis, modeAvailable }) => {
  const [lineState, setLineState] = useState<LineOverlayRenderState>({
    wavePts: [],
    baselinePts: null,
    targetSpanPts: null,
    slotTicks: [],
    stems: [],
  });
  const [circlePts, setCirclePts] = useState<[number, number, number][]>([]);
  const [flatRingPts, setFlatRingPts] = useState<[number, number, number][]>([]);
  const [spokeSegs, setSpokeSegs] = useState<
    Array<[[number, number, number], [number, number, number]]>
  >([]);
  const lastUpdateRef = useRef(0);

  useFrame(({ clock }) => {
    const elapsed = clock.getElapsedTime();
    if (elapsed - lastUpdateRef.current < 0.055) return;
    lastUpdateRef.current = elapsed;

    if (!modeAvailable) {
      setLineState((prev) =>
        prev.wavePts.length === 0 && prev.baselinePts === null
          ? prev
          : {
              wavePts: [],
              baselinePts: null,
              targetSpanPts: null,
              slotTicks: [],
              stems: [],
            }
      );
      setCirclePts((prev) => (prev.length === 0 ? prev : []));
      return;
    }

    const receivedTargets: Vec3[] = [];
    for (const id of telemetryBuffer.orderedIds) {
      const d = telemetryBuffer.drones.get(id);
      if (
        d &&
        d.selfHealingStatus !== 'EVICTED' &&
        d.hasTarget &&
        Number.isFinite(d.targetPosition.x) &&
        Number.isFinite(d.targetPosition.y) &&
        Number.isFinite(d.targetPosition.z)
      ) {
        receivedTargets.push({ ...d.targetPosition });
      }
    }

    const shForm = telemetryBuffer.swarmState?.formation;
    if (mode === 'circle_wave' && shForm && shForm.current_radius > 0.05) {
      const rRing = shForm.current_radius;
      const cx0 = shForm.center_xy[0];
      const cy0 = shForm.center_xy[1];
      const z0 = shForm.z_base;
      const ring: [number, number, number][] = [];
      for (let k = 0; k <= 64; k += 1) {
        const ang = (k / 64) * Math.PI * 2;
        ring.push(
          enuToThree({
            x: cx0 + rRing * Math.cos(ang),
            y: cy0 + rRing * Math.sin(ang),
            z: z0,
          })
        );
      }
      setFlatRingPts(ring);
      setSpokeSegs(
        receivedTargets.map((p) => [
          enuToThree({ x: cx0, y: cy0, z: z0 }),
          enuToThree({ x: p.x, y: p.y, z: z0 }),
        ])
      );
    } else {
      setFlatRingPts((prev) => (prev.length === 0 ? prev : []));
      setSpokeSegs((prev) => (prev.length === 0 ? prev : []));
    }

    if (receivedTargets.length < 2) {
      setLineState((prev) =>
        prev.wavePts.length === 0 && prev.baselinePts === null
          ? prev
          : {
              wavePts: [],
              baselinePts: null,
              targetSpanPts: null,
              slotTicks: [],
              stems: [],
            }
      );
      setCirclePts((prev) => (prev.length === 0 ? prev : []));
      return;
    }

    if (mode === 'line_wave') {
      const xs = receivedTargets.map((p) => p.x);
      const ys = receivedTargets.map((p) => p.y);
      const spanX = Math.max(...xs) - Math.min(...xs);
      const spanY = Math.max(...ys) - Math.min(...ys);
      const inferredAxis: 'X' | 'Y' =
        spanX > 0.12 || spanY > 0.12 ? (spanX > spanY ? 'X' : 'Y') : lineAxis;

      receivedTargets.sort((a, b) =>
        inferredAxis === 'Y' ? a.y - b.y : a.x - b.x
      );

      const meanZ =
        shForm?.z_base ??
        receivedTargets.reduce((s, p) => s + p.z, 0) / receivedTargets.length;
      const first = receivedTargets[0];
      const last = receivedTargets[receivedTargets.length - 1];

      const wavePts = sampleCollinearWaveThroughTargets(receivedTargets, 64);
      let baselinePts: [[number, number, number], [number, number, number]] = [
        enuToThree({ x: first.x, y: first.y, z: meanZ }),
        enuToThree({ x: last.x, y: last.y, z: meanZ }),
      ];
      let targetSpanPts:
        | [[number, number, number], [number, number, number]]
        | null = null;
      const slotTicks: Array<[[number, number, number], [number, number, number]]> =
        [];

      if (shForm && typeof shForm.current_line_length_m === 'number') {
        const axisRad = ((shForm.line_axis_deg ?? (inferredAxis === 'Y' ? 90 : 0)) * Math.PI) / 180;
        const ux = Math.cos(axisRad);
        const uy = Math.sin(axisRad);
        const nx = -uy;
        const ny = ux;
        const cx0 = shForm.center_xy[0];
        const cy0 = shForm.center_xy[1];
        const halfCur = shForm.current_line_length_m * 0.5;
        const halfTgt =
          (shForm.target_line_length_m ?? shForm.current_line_length_m) * 0.5;
        if (halfCur > 0.02) {
          baselinePts = [
            enuToThree({
              x: cx0 - halfCur * ux,
              y: cy0 - halfCur * uy,
              z: meanZ,
            }),
            enuToThree({
              x: cx0 + halfCur * ux,
              y: cy0 + halfCur * uy,
              z: meanZ,
            }),
          ];
        }
        if (
          halfTgt > 0.02 &&
          Math.abs(halfCur - halfTgt) > 0.008
        ) {
          targetSpanPts = [
            enuToThree({
              x: cx0 - halfTgt * ux,
              y: cy0 - halfTgt * uy,
              z: meanZ,
            }),
            enuToThree({
              x: cx0 + halfTgt * ux,
              y: cy0 + halfTgt * uy,
              z: meanZ,
            }),
          ];
        }
        const nSlots = receivedTargets.length;
        const dSlot = shForm.line_spacing_m ?? 0.7;
        for (let k = 0; k < nSlots; k += 1) {
          const sk = (k - (nSlots - 1) * 0.5) * dSlot;
          const sx = cx0 + sk * ux;
          const sy = cy0 + sk * uy;
          slotTicks.push([
            enuToThree({ x: sx - 0.06 * nx, y: sy - 0.06 * ny, z: meanZ }),
            enuToThree({ x: sx + 0.06 * nx, y: sy + 0.06 * ny, z: meanZ }),
          ]);
        }
      }

      const stems: Array<[[number, number, number], [number, number, number]]> =
        receivedTargets.map((p) => [
          enuToThree({ x: p.x, y: p.y, z: meanZ }),
          enuToThree(p),
        ]);

      setCirclePts((prev) => (prev.length === 0 ? prev : []));
      setLineState({ wavePts, baselinePts, targetSpanPts, slotTicks, stems });
    } else {
      const cx =
        receivedTargets.reduce((acc, p) => acc + p.x, 0) /
        receivedTargets.length;
      const cy =
        receivedTargets.reduce((acc, p) => acc + p.y, 0) /
        receivedTargets.length;
      receivedTargets.sort(
        (a, b) =>
          Math.atan2(a.y - cy, a.x - cx) - Math.atan2(b.y - cy, b.x - cx)
      );
      const closed = receivedTargets.length >= 3;
      const vecs = receivedTargets.map(
        (p) => new THREE.Vector3(p.x, p.z, -p.y)
      );
      const spline = new THREE.CatmullRomCurve3(
        vecs,
        closed,
        'centripetal',
        0.5
      );
      const sampled = spline
        .getPoints(64)
        .map((v): [number, number, number] => [v.x, v.y, v.z]);
      setLineState((prev) =>
        prev.wavePts.length === 0 && prev.baselinePts === null
          ? prev
          : {
              wavePts: [],
              baselinePts: null,
              targetSpanPts: null,
              slotTicks: [],
              stems: [],
            }
      );
      setCirclePts(sampled);
    }
  });

  if (mode === 'line_wave') {
    if (lineState.wavePts.length < 2) return null;
    return (
      <group>
        {lineState.targetSpanPts && (
          <Line
            points={lineState.targetSpanPts}
            color="#059669"
            lineWidth={1.6}
            dashed
            dashSize={0.05}
            gapSize={0.04}
            transparent
            opacity={0.75}
          />
        )}
        {lineState.baselinePts && (
          <Line
            points={lineState.baselinePts}
            color="#94B8D7"
            lineWidth={1.5}
            dashed
            dashSize={0.07}
            gapSize={0.05}
            transparent
            opacity={0.82}
          />
        )}
        {lineState.slotTicks.map((tick, idx) => (
          <Line
            key={`tick_${idx}`}
            points={tick}
            color="#0284C7"
            lineWidth={1.8}
            transparent
            opacity={0.75}
          />
        ))}
        {lineState.stems.map((seg, idx) => (
          <Line
            key={idx}
            points={seg}
            color="#38BDF8"
            lineWidth={1.1}
            dashed
            dashSize={0.04}
            gapSize={0.035}
            transparent
            opacity={0.55}
          />
        ))}
        <Line
          points={lineState.wavePts}
          color="#0284C7"
          lineWidth={2.0}
          dashed
          dashSize={0.08}
          gapSize={0.055}
          transparent
          opacity={0.85}
        />
      </group>
    );
  }

  if (circlePts.length < 2 && flatRingPts.length < 2) return null;
  return (
    <group>
      {flatRingPts.length >= 2 && (
        <Line
          points={flatRingPts}
          color="#94B8D7"
          lineWidth={1.3}
          dashed
          dashSize={0.07}
          gapSize={0.05}
          transparent
          opacity={0.65}
        />
      )}
      {spokeSegs.map((seg, idx) => (
        <Line
          key={idx}
          points={seg}
          color="#38BDF8"
          lineWidth={1.1}
          dashed
          dashSize={0.05}
          gapSize={0.04}
          transparent
          opacity={0.45}
        />
      ))}
      {circlePts.length >= 2 && (
        <Line
          points={circlePts}
          color="#0284C7"
          lineWidth={1.8}
          dashed
          dashSize={0.08}
          gapSize={0.06}
          transparent
          opacity={0.75}
        />
      )}
    </group>
  );
};

const LiveDroneActor3D: React.FC<{
  droneId: string;
  overlays: OverlayVisibility;
  modeAvailable: boolean;
  hideLabels: boolean;
}> = ({ droneId, overlays, modeAvailable, hideLabels }) => {
  const droneGroupRef = useRef<THREE.Group>(null);
  const targetGroupRef = useRef<THREE.Group>(null);
  const obstacleCylinderRef = useRef<THREE.Mesh>(null);
  const bodyMatRef = useRef<THREE.MeshStandardMaterial>(null);
  const arrowMatRef = useRef<THREE.MeshBasicMaterial>(null);

  const [locLostUi, setLocLostUi] = useState(false);
  const [hasOdomUi, setHasOdomUi] = useState(false);
  const [evictedUi, setEvictedUi] = useState(false);
  const [landedUi, setLandedUi] = useState(false);
  const [obstacleUi, setObstacleUi] = useState(false);
  const locLostRef = useRef(false);
  const hasOdomRef = useRef(false);
  const evictedRef = useRef(false);
  const landedRef = useRef(false);
  const obstacleRef = useRef(false);

  const rawSlot = telemetryBuffer.drones.get(droneId);
  const baseColor = rawSlot?.color ?? '#2563EB';
  const labelText = rawSlot?.namespace ?? droneId;

  const trailLineObj = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const positions = new Float32Array(TRAIL_HISTORY_POINTS * 3);
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geom.setDrawRange(0, 0);
    const mat = new THREE.LineBasicMaterial({
      color: baseColor,
      transparent: true,
      opacity: 0.65,
    });
    return new THREE.Line(geom, mat);
  }, [baseColor]);

  const targetTrailLineObj = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const positions = new Float32Array(TRAIL_HISTORY_POINTS * 3);
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geom.setDrawRange(0, 0);
    const mat = new THREE.LineDashedMaterial({
      color: baseColor,
      dashSize: 0.05,
      gapSize: 0.04,
      transparent: true,
      opacity: 0.42,
    });
    return new THREE.Line(geom, mat);
  }, [baseColor]);

  const tetherLineObj = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const positions = new Float32Array(6);
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    const mat = new THREE.LineBasicMaterial({
      color: '#059669',
      transparent: true,
      opacity: 0.92,
    });
    return new THREE.Line(geom, mat);
  }, []);

  useFrame(() => {
    const d = telemetryBuffer.drones.get(droneId);
    if (!d || !modeAvailable) {
      if (droneGroupRef.current) droneGroupRef.current.visible = false;
      if (targetGroupRef.current) targetGroupRef.current.visible = false;
      trailLineObj.visible = false;
      targetTrailLineObj.visible = false;
      tetherLineObj.visible = false;
      if (hasOdomRef.current) {
        hasOdomRef.current = false;
        setHasOdomUi(false);
      }
      return;
    }

    const nowMs = performance.now();
    const isEvicted = d.selfHealingStatus === 'EVICTED';
    const isLanded = d.selfHealingStatus === 'LANDED';
    const isObstacleHold = d.selfHealingStatus === 'OBSTACLE_HOLD';
    const isInactive = isEvicted || isLanded || isObstacleHold;
    const hasOdom = d.hasOdom;
    const hasTarget = !isInactive && d.hasTarget;
    const isLost =
      !isInactive &&
      hasOdom &&
      (d.lastOdomMs === 0 ||
        nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs);

    if (hasOdom !== hasOdomRef.current) {
      hasOdomRef.current = hasOdom;
      setHasOdomUi(hasOdom);
    }
    if (isLost !== locLostRef.current) {
      locLostRef.current = isLost;
      setLocLostUi(isLost);
    }
    if (isEvicted !== evictedRef.current) {
      evictedRef.current = isEvicted;
      setEvictedUi(isEvicted);
    }
    if (isLanded !== landedRef.current) {
      landedRef.current = isLanded;
      setLandedUi(isLanded);
    }
    if (isObstacleHold !== obstacleRef.current) {
      obstacleRef.current = isObstacleHold;
      setObstacleUi(isObstacleHold);
    }

    const [tx, ty, tz] = enuToThree(d.targetPosition);
    if (targetGroupRef.current) {
      targetGroupRef.current.position.set(tx, ty, tz);
      targetGroupRef.current.visible = overlays.expectedPath && hasTarget;
    }

    const [px, py, pz] = enuToThree(d.position);
    if (droneGroupRef.current) {
      droneGroupRef.current.visible = hasOdom;
      if (hasOdom) {
        droneGroupRef.current.position.set(px, py, pz);
        droneGroupRef.current.rotation.set(
          0,
          ((d.yawDeg ?? 0) * Math.PI) / 180,
          0
        );
      }
    }
    if (obstacleCylinderRef.current) {
      obstacleCylinderRef.current.visible = hasOdom && isObstacleHold;
      if (hasOdom && isObstacleHold) {
        obstacleCylinderRef.current.position.set(px, 0.9, pz);
      }
    }

    if (bodyMatRef.current) {
      bodyMatRef.current.color.set(
        isEvicted || isLanded ? '#94A3B8' : isObstacleHold ? '#E11D48' : baseColor
      );
      bodyMatRef.current.opacity =
        isEvicted || isLanded ? 0.42 : isLost ? 0.28 : 1.0;
    }
    if (arrowMatRef.current) {
      arrowMatRef.current.color.set(
        isEvicted || isLanded ? '#94A3B8' : isObstacleHold ? '#E11D48' : baseColor
      );
      arrowMatRef.current.opacity =
        isEvicted || isLanded ? 0.35 : isLost ? 0.28 : 1.0;
    }

    const showTether =
      !isInactive && overlays.driftTethers && hasOdom && hasTarget;
    tetherLineObj.visible = showTether;
    if (showTether) {
      const attr = tetherLineObj.geometry.getAttribute(
        'position'
      ) as THREE.BufferAttribute;
      attr.setXYZ(0, px, py, pz);
      attr.setXYZ(1, tx, ty, tz);
      attr.needsUpdate = true;

      const errM = Math.hypot(
        d.position.x - d.targetPosition.x,
        d.position.y - d.targetPosition.y,
        d.position.z - d.targetPosition.z
      );
      (tetherLineObj.material as THREE.LineBasicMaterial).color.set(
        getDriftColorHex(errM)
      );
    }

    const showTrail =
      !isInactive && overlays.actualTrails && hasOdom && d.trailCount >= 2;
    trailLineObj.visible = showTrail;
    if (showTrail) {
      const attr = trailLineObj.geometry.getAttribute(
        'position'
      ) as THREE.BufferAttribute;
      const start = d.trailCount < TRAIL_HISTORY_POINTS ? 0 : d.trailHead;
      for (let i = 0; i < d.trailCount; i += 1) {
        const rIdx = ((start + i) % TRAIL_HISTORY_POINTS) * 3;
        attr.setXYZ(
          i,
          d.trailRing[rIdx],
          d.trailRing[rIdx + 2],
          -d.trailRing[rIdx + 1]
        );
      }
      attr.needsUpdate = true;
      trailLineObj.geometry.setDrawRange(0, d.trailCount);
    } else {
      trailLineObj.geometry.setDrawRange(0, 0);
    }

    const showTargetTrail =
      overlays.expectedPath && hasTarget && d.targetTrailCount >= 2;
    targetTrailLineObj.visible = showTargetTrail;
    if (showTargetTrail) {
      const attr = targetTrailLineObj.geometry.getAttribute(
        'position'
      ) as THREE.BufferAttribute;
      const start =
        d.targetTrailCount < TRAIL_HISTORY_POINTS ? 0 : d.targetTrailHead;
      for (let i = 0; i < d.targetTrailCount; i += 1) {
        const rIdx = ((start + i) % TRAIL_HISTORY_POINTS) * 3;
        attr.setXYZ(
          i,
          d.targetTrailRing[rIdx],
          d.targetTrailRing[rIdx + 2],
          -d.targetTrailRing[rIdx + 1]
        );
      }
      attr.needsUpdate = true;
      targetTrailLineObj.geometry.setDrawRange(0, d.targetTrailCount);
      targetTrailLineObj.computeLineDistances();
    } else {
      targetTrailLineObj.geometry.setDrawRange(0, 0);
    }
  });

  return (
    <group>
      {/* Clean Camera-Facing Dashed Circle + Center '+' Crosshair Target Marker */}
      <group ref={targetGroupRef} visible={false}>
        <Billboard follow>
          <Line
            points={TARGET_RETICLE_CIRCLE}
            color={baseColor}
            lineWidth={1.8}
            dashed
            dashSize={0.022}
            gapSize={0.018}
            transparent
            opacity={0.9}
          />
          <Line
            points={[
              [-0.032, 0, 0],
              [0.032, 0, 0],
            ]}
            color={baseColor}
            lineWidth={2.2}
          />
          <Line
            points={[
              [0, -0.032, 0],
              [0, 0.032, 0],
            ]}
            color={baseColor}
            lineWidth={2.2}
          />
        </Billboard>
      </group>

      <primitive object={targetTrailLineObj} />
      <primitive object={trailLineObj} />
      <primitive object={tetherLineObj} />

      {/* 2D XY Hazard Pillar for OBSTACLE_HOLD */}
      <mesh ref={obstacleCylinderRef} visible={false}>
        <cylinderGeometry args={[0.38, 0.38, 1.8, 24, 1, true]} />
        <meshBasicMaterial
          color="#E11D48"
          transparent
          opacity={0.18}
          side={THREE.DoubleSide}
        />
      </mesh>

      <group ref={droneGroupRef} visible={false}>
        <mesh>
          <cylinderGeometry args={[0.055, 0.065, 0.032, 16]} />
          <meshStandardMaterial
            ref={bodyMatRef}
            color={baseColor}
            transparent
            opacity={1}
            roughness={0.35}
          />
        </mesh>

        <mesh rotation={[0, Math.PI / 4, 0]}>
          <boxGeometry args={[0.24, 0.012, 0.018]} />
          <meshStandardMaterial
            color="#334155"
            transparent
            opacity={locLostUi ? 0.25 : 0.85}
          />
        </mesh>
        <mesh rotation={[0, -Math.PI / 4, 0]}>
          <boxGeometry args={[0.24, 0.012, 0.018]} />
          <meshStandardMaterial
            color="#334155"
            transparent
            opacity={locLostUi ? 0.25 : 0.85}
          />
        </mesh>

        <mesh position={[0.14, 0.015, 0]} rotation={[0, 0, -Math.PI / 2]}>
          <coneGeometry args={[0.032, 0.09, 12]} />
          <meshBasicMaterial
            ref={arrowMatRef}
            color={baseColor}
            transparent
            opacity={1}
          />
        </mesh>

        {hasOdomUi && modeAvailable && !hideLabels && (
          <Html position={[0, 0.14, 0]} center zIndexRange={[10, 0]}>
            <div className="pointer-events-none flex flex-col items-center gap-0.5">
              <span
                className="whitespace-nowrap rounded border px-1.5 py-0.2 font-mono text-[9px] font-bold shadow-xs"
                style={{
                  backgroundColor:
                    evictedUi || landedUi
                      ? '#F1F5F9EE'
                      : obstacleUi
                        ? '#FFF1F2EE'
                        : '#FFFFFFEE',
                  borderColor:
                    evictedUi || landedUi
                      ? '#94A3B8'
                      : obstacleUi
                        ? '#E11D48'
                        : baseColor,
                  color:
                    evictedUi || landedUi
                      ? '#64748B'
                      : obstacleUi
                        ? '#BE123C'
                        : '#0F172A',
                }}
              >
                {evictedUi
                  ? `✕ ${labelText} [EVICTED]`
                  : landedUi
                    ? `✓ ${labelText} [LANDED]`
                    : obstacleUi
                      ? `⚠ ${labelText} [OBSTACLE HOLD]`
                      : labelText}
              </span>
              {locLostUi && !evictedUi && !landedUi && !obstacleUi && (
                <span className="animate-pulse whitespace-nowrap rounded bg-[#E11D48] px-1.5 py-0.5 font-mono text-[9px] font-extrabold text-white shadow">
                  LOC LOST
                </span>
              )}
            </div>
          </Html>
        )}
      </group>
    </group>
  );
};

const SeparationWarningBeams3D: React.FC<{
  modeAvailable: boolean;
  hideLabels: boolean;
}> = ({ modeAvailable, hideLabels }) => {
  const proximityPairs = useSwarmStore((s) => s.kpis.proximityPairs);
  if (!modeAvailable) return null;
  const breached = proximityPairs.filter((p) => p.breached);
  if (breached.length === 0) return null;

  return (
    <group>
      {breached.map((pair) => {
        const a = enuToThree(pair.posA);
        const b = enuToThree(pair.posB);
        const mid: [number, number, number] = [
          (a[0] + b[0]) * 0.5,
          (a[1] + b[1]) * 0.5 + 0.08,
          (a[2] + b[2]) * 0.5,
        ];
        return (
          <group key={`${pair.droneA}_${pair.droneB}`}>
            <Line points={[a, b]} color="#E11D48" lineWidth={3.5} />
            {!hideLabels && (
              <Html position={mid} center zIndexRange={[10, 0]}>
                <div className="pointer-events-none animate-pulse whitespace-nowrap rounded-full border border-rose-300 bg-[#E11D48] px-2 py-0.5 font-mono tabular-nums text-[10px] font-extrabold text-white shadow">
                  ⚠ {pair.distanceM.toFixed(2)} m
                </div>
              </Html>
            )}
          </group>
        );
      })}
    </group>
  );
};

export const Arena3D: React.FC = () => {
  const activeMode = useSwarmStore((s) => s.activeMode);
  const params = useSwarmStore((s) => s.formationParams);
  const overlays = useSwarmStore((s) => s.overlays);
  const droneSlots = useSwarmStore((s) => s.topicConfig.drones);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const modeAvailable = useSwarmStore((s) => s.kpis.modeAvailable);
  const modeUnavailableTitle = useSwarmStore(
    (s) => s.kpis.modeUnavailableTitle
  );
  const modeUnavailableDetail = useSwarmStore(
    (s) => s.kpis.modeUnavailableDetail
  );

  const showModeRender = sourceMode === 'mock' || modeAvailable;

  const overlayModalOpen = useSwarmStore(
    (s) =>
      s.preFlightOpen ||
      s.configDrawerOpen ||
      s.topicsDrawerOpen ||
      s.postFlightModalOpen ||
      s.safetyGuard.open ||
      s.transitionState.active
  );

  const controlsRef = useRef<OrbitControlsImpl | null>(null);
  const [activePreset, setActivePreset] = useState<'iso' | 'side' | 'top'>('iso');

  const applyCameraPreset = (key: 'iso' | 'side' | 'top') => {
    setActivePreset(key);
    const preset = CAMERA_PRESETS[key];
    const ctrl = controlsRef.current;
    if (ctrl) {
      ctrl.object.position.set(...preset.pos);
      ctrl.target.set(...preset.target);
      ctrl.update();
    }
  };

  return (
    <div className="relative isolate z-0 h-[420px] w-full overflow-hidden rounded-b-xl bg-[#F6FBFF]">
      <Canvas
        camera={{ position: CAMERA_PRESETS.iso.pos, fov: 44, near: 0.05, far: 40 }}
        dpr={[1, 2]}
      >
        <color attach="background" args={['#F6FBFF']} />
        <ambientLight intensity={0.95} />
        <directionalLight position={[4, 7, 5]} intensity={0.75} />

        <StudioFloorAndAxes params={params} hideLabels={overlayModalOpen} />
        {overlays.geofenceBox && <GeofenceWireframe params={params} />}
        {overlays.cameraFovCone && (
          <OverheadCameraFovFrustum
            params={params}
            modeAvailable={showModeRender}
            hideLabels={overlayModalOpen}
          />
        )}
        {overlays.expectedPath && (
          <RosTargetFormationCurve3D
            mode={activeMode}
            lineAxis={params.lineAxis}
            modeAvailable={showModeRender}
          />
        )}

        {droneSlots.map((slot) => (
          <LiveDroneActor3D
            key={slot.id}
            droneId={slot.id}
            overlays={overlays}
            modeAvailable={showModeRender}
            hideLabels={overlayModalOpen}
          />
        ))}

        <SeparationWarningBeams3D
          modeAvailable={showModeRender}
          hideLabels={overlayModalOpen}
        />

        <OrbitControls
          ref={controlsRef}
          target={CAMERA_PRESETS.iso.target}
          enableDamping
          dampingFactor={0.09}
          maxPolarAngle={Math.PI * 0.495}
          minDistance={1.2}
          maxDistance={12}
        />
      </Canvas>

      {/* Honest Mode-Unavailable Banner when toggled to an inactive/unavailable ROS formation */}
      {sourceMode === 'live' && !modeAvailable && (
        <div className="pointer-events-none absolute inset-x-0 top-6 flex justify-center px-4">
          <div className="max-w-md rounded-xl border border-rose-200 bg-white/95 px-4 py-3 shadow-lg backdrop-blur-xs">
            <div className="flex items-center gap-2">
              <span className="flex h-6 w-6 items-center justify-center rounded-md bg-rose-50 text-[#E11D48] border border-rose-200">
                <ShieldAlert className="h-3.5 w-3.5" />
              </span>
              <span className="text-xs font-extrabold text-[#0F172A]">
                {modeUnavailableTitle ??
                  `${activeMode === 'line_wave' ? 'Task 1: Line Wave' : 'Task 2: Circular Wave'} — Not Available`}
              </span>
              <span className="ml-auto rounded border border-rose-200 bg-rose-50 px-1.5 py-0.5 font-mono text-[10px] font-bold text-[#E11D48]">
                NA
              </span>
            </div>
            <p className="mt-1.5 text-[11px] leading-relaxed text-[#475569]">
              {modeUnavailableDetail ??
                'Selected formation is not active on the live ROS 2 stream. Zero synthetic or mismatched markers plotted.'}
            </p>
          </div>
        </div>
      )}

      {/* Camera View Presets Overlay */}
      <div className="absolute bottom-3 left-3 flex items-center gap-1 rounded-lg border border-[#D6E6F7] bg-white/95 p-1 shadow-sm backdrop-blur">
        {(['iso', 'side', 'top'] as const).map((key) => (
          <button
            key={key}
            type="button"
            onClick={() => applyCameraPreset(key)}
            className={`rounded px-2.5 py-1 text-[11px] font-semibold transition ${
              activePreset === key
                ? 'bg-[#0284C7] text-white'
                : 'text-[#475569] hover:bg-[#F1F6FC] hover:text-[#0F172A]'
            }`}
          >
            {CAMERA_PRESETS[key].name}
          </button>
        ))}
      </div>

      {/* Legend Pill */}
      <div className="pointer-events-none absolute bottom-3 right-3 hidden sm:flex items-center gap-3 rounded-lg border border-[#D6E6F7] bg-white/95 px-2.5 py-1 text-[10px] font-medium text-[#475569] shadow-sm">
        <span className="flex items-center gap-1 font-mono font-bold text-[#0284C7]">
          ⊕ Target
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-emerald-500" />
          Drift &lt;5cm
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-amber-500" />
          5–15cm
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-[#E11D48]" />
          &gt;15cm / Breach
        </span>
      </div>
    </div>
  );
};
