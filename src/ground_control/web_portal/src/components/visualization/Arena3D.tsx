import React, { useMemo, useRef, useState } from 'react';
import { Canvas, useFrame } from '@react-three/fiber';
import { Html, Line, OrbitControls } from '@react-three/drei';
import * as THREE from 'three';
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib';
import { SAFETY_THRESHOLDS, TRAIL_HISTORY_POINTS } from '../../config/constants';
import {
  buildExpectedFormationCurve,
  computeVisibleFootprintAtHeight,
} from '../../store/analytics';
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

const StudioFloorAndAxes: React.FC<{
  params: FormationParams;
  hideLabels: boolean;
}> = ({ params, hideLabels }) => {
  const gridSpan = Math.max(4.4, params.geofenceHalfX * 2.2, params.geofenceHalfY * 2.2);
  const divisions = Math.round(gridSpan * 2); // 0.5m cells

  return (
    <group>
      {/* Subtle studio floor plane */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.004, 0]}>
        <planeGeometry args={[gridSpan, gridSpan]} />
        <meshBasicMaterial color="#EFF6FF" />
      </mesh>

      <gridHelper
        args={[gridSpan, divisions, '#94B8D7', '#D5E5F5']}
        position={[0, 0, 0]}
      />

      {/* Origin ArUco Tag ID 100 fiducial plate */}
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

const OverheadCameraFovFrustum: React.FC<{
  params: FormationParams;
  hideLabels: boolean;
}> = ({ params, hideLabels }) => {
  const apexY = params.ceilingHeight;
  const floorFp = computeVisibleFootprintAtHeight(
    params.ceilingHeight,
    0,
    params.cameraHfovDeg
  );
  const crestZ = params.zBase + params.amplitude;
  const crestFp = computeVisibleFootprintAtHeight(
    params.ceilingHeight,
    crestZ,
    params.cameraHfovDeg
  );

  const apex: [number, number, number] = [0, apexY, 0];
  const f0: [number, number, number] = [-floorFp.halfWidthX, 0.01, -floorFp.halfWidthY];
  const f1: [number, number, number] = [floorFp.halfWidthX, 0.01, -floorFp.halfWidthY];
  const f2: [number, number, number] = [floorFp.halfWidthX, 0.01, floorFp.halfWidthY];
  const f3: [number, number, number] = [-floorFp.halfWidthX, 0.01, floorFp.halfWidthY];

  const c0: [number, number, number] = [-crestFp.halfWidthX, crestZ, -crestFp.halfWidthY];
  const c1: [number, number, number] = [crestFp.halfWidthX, crestZ, -crestFp.halfWidthY];
  const c2: [number, number, number] = [crestFp.halfWidthX, crestZ, crestFp.halfWidthY];
  const c3: [number, number, number] = [-crestFp.halfWidthX, crestZ, crestFp.halfWidthY];

  return (
    <group>
      {/* Overhead Camera Mount Icon */}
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

      {/* Frustum rays */}
      <Line points={[apex, f0]} color="#38BDF8" lineWidth={1} transparent opacity={0.45} />
      <Line points={[apex, f1]} color="#38BDF8" lineWidth={1} transparent opacity={0.45} />
      <Line points={[apex, f2]} color="#38BDF8" lineWidth={1} transparent opacity={0.45} />
      <Line points={[apex, f3]} color="#38BDF8" lineWidth={1} transparent opacity={0.45} />

      {/* Crest FOV footprint slice */}
      <Line
        points={[c0, c1, c2, c3, c0]}
        color="#0284C7"
        lineWidth={1.3}
        dashed
        dashSize={0.09}
        gapSize={0.06}
        transparent
        opacity={0.65}
      />
    </group>
  );
};

const ExpectedFormationPath3D: React.FC<{
  mode: SwarmTaskMode;
  params: FormationParams;
}> = ({ mode, params }) => {
  const getWavePhaseRad = useSwarmStore((s) => s.getWavePhaseRad);
  const [points, setPoints] = useState<[number, number, number][]>(() =>
    buildExpectedFormationCurve(mode, params, 0).map(enuToThree)
  );
  const lastUpdateRef = useRef(0);

  useFrame(({ clock }) => {
    const elapsed = clock.getElapsedTime();
    if (elapsed - lastUpdateRef.current < 0.06) return;
    lastUpdateRef.current = elapsed;
    const phase = getWavePhaseRad();
    const nextPts = buildExpectedFormationCurve(mode, params, phase).map(enuToThree);
    setPoints(nextPts);
  });

  if (points.length < 2) return null;

  return (
    <Line
      points={points}
      color="#0284C7"
      lineWidth={2}
      dashed
      dashSize={0.1}
      gapSize={0.06}
    />
  );
};

const LiveDroneActor3D: React.FC<{
  droneId: string;
  overlays: OverlayVisibility;
  hideLabels: boolean;
}> = ({ droneId, overlays, hideLabels }) => {
  const droneGroupRef = useRef<THREE.Group>(null);
  const targetMeshRef = useRef<THREE.Mesh>(null);
  const bodyMatRef = useRef<THREE.MeshStandardMaterial>(null);
  const arrowMatRef = useRef<THREE.MeshBasicMaterial>(null);

  const [locLostUi, setLocLostUi] = useState(false);
  const locLostRef = useRef(false);

  const rawSlot = telemetryBuffer.drones.get(droneId);
  const baseColor = rawSlot?.color ?? '#2563EB';
  const labelText = rawSlot?.namespace ?? droneId;

  // Mutable BufferGeometry objects for 60 FPS trail & drift tether without React re-renders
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

  const tetherLineObj = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const positions = new Float32Array(6);
    geom.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    const mat = new THREE.LineBasicMaterial({
      color: '#059669',
      transparent: true,
      opacity: 0.9,
    });
    return new THREE.Line(geom, mat);
  }, []);

  useFrame(() => {
    const d = telemetryBuffer.drones.get(droneId);
    if (!d) return;

    const nowMs = performance.now();
    const isLost =
      d.lastOdomMs === 0 ||
      nowMs - d.lastOdomMs > SAFETY_THRESHOLDS.locStaleTimeoutMs;

    if (isLost !== locLostRef.current) {
      locLostRef.current = isLost;
      setLocLostUi(isLost);
    }

    const [tx, ty, tz] = enuToThree(d.targetPosition);
    if (targetMeshRef.current) {
      targetMeshRef.current.position.set(tx, ty, tz);
      targetMeshRef.current.visible = overlays.expectedPath;
    }

    const [px, py, pz] = enuToThree(d.position);
    if (droneGroupRef.current) {
      droneGroupRef.current.position.set(px, py, pz);
      // ROS ENU yaw (CCW around +Z from +X) maps cleanly to +Y rotation in Three.js
      droneGroupRef.current.rotation.set(0, (d.yawDeg * Math.PI) / 180, 0);
    }

    if (bodyMatRef.current) {
      bodyMatRef.current.opacity = isLost ? 0.28 : 1.0;
    }
    if (arrowMatRef.current) {
      arrowMatRef.current.opacity = isLost ? 0.28 : 1.0;
    }

    // Update drift tether
    tetherLineObj.visible = overlays.driftTethers;
    if (overlays.driftTethers) {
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

    // Update breadcrumb trail
    trailLineObj.visible = overlays.actualTrails && d.trailCount >= 2;
    if (overlays.actualTrails && d.trailCount >= 2) {
      const attr = trailLineObj.geometry.getAttribute(
        'position'
      ) as THREE.BufferAttribute;
      const start =
        d.trailCount < TRAIL_HISTORY_POINTS ? 0 : d.trailHead;
      for (let i = 0; i < d.trailCount; i += 1) {
        const rIdx = ((start + i) % TRAIL_HISTORY_POINTS) * 3;
        const rx = d.trailRing[rIdx];
        const ry = d.trailRing[rIdx + 1];
        const rz = d.trailRing[rIdx + 2];
        attr.setXYZ(i, rx, rz, -ry);
      }
      attr.needsUpdate = true;
      trailLineObj.geometry.setDrawRange(0, d.trailCount);
    }
  });

  return (
    <group>
      {/* Translucent Wireframe Target Sphere */}
      <mesh ref={targetMeshRef}>
        <sphereGeometry args={[0.075, 14, 14]} />
        <meshBasicMaterial
          color={baseColor}
          wireframe
          transparent
          opacity={0.45}
        />
      </mesh>

      {/* Fading Trail & Drift Error Tether */}
      <primitive object={trailLineObj} />
      <primitive object={tetherLineObj} />

      {/* Solid Quadrotor Marker + Yaw Heading Arrow */}
      <group ref={droneGroupRef}>
        {/* Central Chassis */}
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

        {/* Quadrotor Cross Arms */}
        <mesh rotation={[0, Math.PI / 4, 0]}>
          <boxGeometry args={[0.24, 0.012, 0.018]} />
          <meshStandardMaterial color="#334155" transparent opacity={locLostUi ? 0.25 : 0.85} />
        </mesh>
        <mesh rotation={[0, -Math.PI / 4, 0]}>
          <boxGeometry args={[0.24, 0.012, 0.018]} />
          <meshStandardMaterial color="#334155" transparent opacity={locLostUi ? 0.25 : 0.85} />
        </mesh>

        {/* Directional Yaw Heading Arrow along +X */}
        <mesh position={[0.14, 0.015, 0]} rotation={[0, 0, -Math.PI / 2]}>
          <coneGeometry args={[0.032, 0.09, 12]} />
          <meshBasicMaterial
            ref={arrowMatRef}
            color={baseColor}
            transparent
            opacity={1}
          />
        </mesh>

        {/* Floating Namespace + LOC LOST Badge */}
        {!hideLabels && (
          <Html position={[0, 0.14, 0]} center zIndexRange={[10, 0]}>
            <div className="pointer-events-none flex flex-col items-center gap-0.5">
              <span
                className="whitespace-nowrap rounded border px-1.5 py-0.2 font-mono text-[9px] font-bold shadow-xs"
                style={{
                  backgroundColor: '#FFFFFFEE',
                  borderColor: baseColor,
                  color: '#0F172A',
                }}
              >
                {labelText}
              </span>
              {locLostUi && (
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

const SeparationWarningBeams3D: React.FC<{ hideLabels: boolean }> = ({
  hideLabels,
}) => {
  const proximityPairs = useSwarmStore((s) => s.kpis.proximityPairs);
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

  const overlayModalOpen = useSwarmStore(
    (s) =>
      s.preFlightOpen ||
      s.configDrawerOpen ||
      s.topicsDrawerOpen ||
      s.postFlightModalOpen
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
            hideLabels={overlayModalOpen}
          />
        )}
        {overlays.expectedPath && (
          <ExpectedFormationPath3D mode={activeMode} params={params} />
        )}

        {droneSlots.map((slot) => (
          <LiveDroneActor3D
            key={slot.id}
            droneId={slot.id}
            overlays={overlays}
            hideLabels={overlayModalOpen}
          />
        ))}

        <SeparationWarningBeams3D hideLabels={overlayModalOpen} />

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
