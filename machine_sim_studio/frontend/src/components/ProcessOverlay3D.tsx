import React, { useEffect, useLayoutEffect, useMemo, useRef } from "react";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import type {
  ArcWeldingOverlayDTO,
  LaserTubeOverlayDTO,
  ProcessOverlayDTO,
  SprayPaintingOverlayDTO,
  Vec3,
} from "../types/sim.ts";
import {
  buildSprayHeatmapGeometryBuffers,
  classifyCableTwistLevel,
} from "../utils/m6ProcessHelpers.ts";

const UP_Y = new THREE.Vector3(0, 1, 0);

function isValidVec3(v: unknown): v is Vec3 {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    typeof v[0] === "number" &&
    typeof v[1] === "number" &&
    typeof v[2] === "number" &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

function clamp(value: number, min: number, max: number): number {
  if (!Number.isFinite(value)) return min;
  return Math.min(max, Math.max(min, value));
}

interface CylinderSegmentPose {
  midpoint: Vec3;
  quaternion: THREE.Quaternion;
  length: number;
}

function computeCylinderSegmentPose(
  start: Vec3,
  end: Vec3,
): CylinderSegmentPose | null {
  const dx = end[0] - start[0];
  const dy = end[1] - start[1];
  const dz = end[2] - start[2];
  const length = Math.hypot(dx, dy, dz);
  if (!Number.isFinite(length) || length < 1e-4) {
    return null;
  }
  const dir = new THREE.Vector3(dx / length, dy / length, dz / length);
  const quaternion = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
  return {
    midpoint: [
      (start[0] + end[0]) * 0.5,
      (start[1] + end[1]) * 0.5,
      (start[2] + end[2]) * 0.5,
    ],
    quaternion,
    length,
  };
}

// ---------------------------------------------------------------------------
// Workpiece Local Frame Transform Wrapper (mirrors WORKPIECE_STOCK FK matrix)
// ---------------------------------------------------------------------------

interface WorkpieceLocalGroupProps {
  matrixArray: number[] | undefined;
  scaleVec: Vec3 | undefined;
  name: string;
  children: React.ReactNode;
}

const WorkpieceLocalGroup: React.FC<WorkpieceLocalGroupProps> = ({
  matrixArray,
  scaleVec,
  name,
  children,
}) => {
  const rigidGroupRef = useRef<THREE.Group>(null);
  const scaleGroupRef = useRef<THREE.Group>(null);

  useLayoutEffect(() => {
    const group = rigidGroupRef.current;
    if (!group) return;
    if (matrixArray && matrixArray.length === 16) {
      group.matrixAutoUpdate = false;
      group.matrix.fromArray(matrixArray);
      group.updateMatrixWorld(true);
    } else {
      group.matrixAutoUpdate = true;
      group.position.set(0, 0, 0);
      group.quaternion.identity();
      group.scale.set(1, 1, 1);
      group.updateMatrixWorld(true);
    }
  }, [matrixArray]);

  useLayoutEffect(() => {
    const scaleGroup = scaleGroupRef.current;
    if (!scaleGroup) return;
    if (isValidVec3(scaleVec)) {
      scaleGroup.scale.set(scaleVec[0], scaleVec[1], scaleVec[2]);
    } else {
      scaleGroup.scale.set(1, 1, 1);
    }
  }, [scaleVec]);

  return (
    <group ref={rigidGroupRef} name={`overlay-rigid-${name}`}>
      <group ref={scaleGroupRef} name={`overlay-scale-${name}`}>
        {children}
      </group>
    </group>
  );
};

// ---------------------------------------------------------------------------
// 1. Fiber Laser Tube 3D Overlay (`laser_tube`)
// ---------------------------------------------------------------------------

interface KerfTrailRuntime {
  geometry: THREE.BufferGeometry;
  lineMaterial: THREE.LineBasicMaterial;
  pointsMaterial: THREE.PointsMaterial;
  lineObj: THREE.Line;
  pointsObj: THREE.Points;
}

interface LaserTubeOverlay3DProps {
  overlay: LaserTubeOverlayDTO;
  workpieceMatrix16: number[] | undefined;
  workpieceScaleVec: Vec3 | undefined;
}

const LaserTubeOverlay3D: React.FC<LaserTubeOverlay3DProps> = React.memo(
  ({ overlay, workpieceMatrix16, workpieceScaleVec }) => {
    const kerfContainerRef = useRef<THREE.Group>(null);
    const kerfRuntimeRef = useRef<KerfTrailRuntime | null>(null);

    // Paired mount/unmount disposal (StrictMode safe, zero GPU leaks)
    useEffect(() => {
      return () => {
        const rt = kerfRuntimeRef.current;
        if (rt) {
          rt.lineObj.parent?.remove(rt.lineObj);
          rt.pointsObj.parent?.remove(rt.pointsObj);
          rt.geometry.dispose();
          rt.lineMaterial.dispose();
          rt.pointsMaterial.dispose();
          kerfRuntimeRef.current = null;
        }
      };
    }, []);

    // Update kerf polyline & pierce-point buffers in-place when capacity suffices
    useLayoutEffect(() => {
      const container = kerfContainerRef.current;
      if (!container) return;

      if (!kerfRuntimeRef.current) {
        const geometry = new THREE.BufferGeometry();
        const lineMaterial = new THREE.LineBasicMaterial({
          color: "#f59e0b",
          transparent: true,
          opacity: 0.95,
        });
        const pointsMaterial = new THREE.PointsMaterial({
          color: "#fbbf24",
          size: 5.5,
          sizeAttenuation: true,
          transparent: true,
          opacity: 0.9,
        });
        const lineObj = new THREE.Line(geometry, lineMaterial);
        const pointsObj = new THREE.Points(geometry, pointsMaterial);
        lineObj.frustumCulled = false;
        pointsObj.frustumCulled = false;
        lineObj.renderOrder = 3;
        pointsObj.renderOrder = 3;
        container.add(lineObj);
        container.add(pointsObj);
        kerfRuntimeRef.current = {
          geometry,
          lineMaterial,
          pointsMaterial,
          lineObj,
          pointsObj,
        };
      }

      const rawPoints = Array.isArray(overlay.kerf_points_local)
        ? overlay.kerf_points_local
        : [];
      const validPoints: Vec3[] = [];
      for (const pt of rawPoints) {
        if (isValidVec3(pt)) {
          validPoints.push(pt);
        }
      }

      const count = validPoints.length;
      const { geometry, lineObj, pointsObj } = kerfRuntimeRef.current;
      if (count === 0) {
        geometry.setDrawRange(0, 0);
        lineObj.visible = false;
        pointsObj.visible = false;
        return;
      }

      const existingAttr = geometry.getAttribute("position") as
        | THREE.BufferAttribute
        | undefined;
      let targetArray: Float32Array;
      if (existingAttr && existingAttr.count >= count) {
        targetArray = existingAttr.array as Float32Array;
      } else {
        const capacity = Math.max(count, 64);
        targetArray = new Float32Array(capacity * 3);
        geometry.setAttribute(
          "position",
          new THREE.BufferAttribute(targetArray, 3),
        );
      }

      for (let i = 0; i < count; i += 1) {
        const p = validPoints[i];
        targetArray[i * 3] = p[0];
        targetArray[i * 3 + 1] = p[1];
        targetArray[i * 3 + 2] = p[2];
      }

      const posAttr = geometry.getAttribute("position") as THREE.BufferAttribute;
      posAttr.needsUpdate = true;
      geometry.setDrawRange(0, count);
      lineObj.visible = count >= 2;
      pointsObj.visible = count >= 1;
    }, [overlay.kerf_points_local]);

    const mainBeamPose = useMemo(() => {
      if (
        !overlay.beam_active ||
        !isValidVec3(overlay.beam_origin_world) ||
        !isValidVec3(overlay.beam_hit_world)
      ) {
        return null;
      }
      return computeCylinderSegmentPose(
        overlay.beam_origin_world,
        overlay.beam_hit_world,
      );
    }, [overlay.beam_active, overlay.beam_origin_world, overlay.beam_hit_world]);

    const perforationStart = isValidVec3(overlay.beam_hit_world)
      ? overlay.beam_hit_world
      : isValidVec3(overlay.beam_origin_world)
        ? overlay.beam_origin_world
        : null;

    const showPerforation =
      overlay.opposite_wall_perforation === true &&
      isValidVec3(overlay.opposite_wall_hit_world);

    const perforationBeamPose = useMemo(() => {
      if (
        !showPerforation ||
        !perforationStart ||
        !overlay.opposite_wall_hit_world
      ) {
        return null;
      }
      return computeCylinderSegmentPose(
        perforationStart,
        overlay.opposite_wall_hit_world,
      );
    }, [showPerforation, perforationStart, overlay.opposite_wall_hit_world]);

    const powerFactor = clamp(overlay.power_pct / 100, 0.25, 1.0);
    const coreRadius = Math.max(1.2, (overlay.kerf_width_mm || 0.2) * 5.0);
    const haloRadius = coreRadius * 2.4;

    return (
      <group name="process-overlay-laser-tube">
        {/* Active Cutting Laser Beam */}
        {mainBeamPose && (
          <group name="laser-active-beam">
            <mesh
              position={mainBeamPose.midpoint}
              quaternion={mainBeamPose.quaternion}
              scale={[coreRadius, mainBeamPose.length, coreRadius]}
              renderOrder={4}
            >
              <cylinderGeometry args={[1, 1, 1, 16]} />
              <meshBasicMaterial color="#ff3b30" />
            </mesh>
            <mesh
              position={mainBeamPose.midpoint}
              quaternion={mainBeamPose.quaternion}
              scale={[haloRadius, mainBeamPose.length, haloRadius]}
              renderOrder={4}
            >
              <cylinderGeometry args={[1, 1, 1, 16]} />
              <meshBasicMaterial
                color="#fb923c"
                transparent
                opacity={0.25 + powerFactor * 0.2}
                depthWrite={false}
              />
            </mesh>
            {isValidVec3(overlay.beam_hit_world) && (
              <mesh
                position={overlay.beam_hit_world}
                scale={[3.8, 3.8, 3.8]}
                renderOrder={4}
              >
                <sphereGeometry args={[1, 16, 16]} />
                <meshBasicMaterial
                  color="#fb923c"
                  transparent
                  opacity={0.92}
                />
              </mesh>
            )}
          </group>
        )}

        {/* Opposite-Wall Perforation Warning Beam & Far-Wall Impact Marker */}
        {showPerforation && overlay.opposite_wall_hit_world && (
          <group name="laser-opposite-wall-perforation">
            {perforationStart && (
              <Line
                points={[perforationStart, overlay.opposite_wall_hit_world]}
                color="#f43f5e"
                lineWidth={3}
                dashed
                dashSize={8}
                gapSize={5}
              />
            )}
            {perforationBeamPose && (
              <mesh
                position={perforationBeamPose.midpoint}
                quaternion={perforationBeamPose.quaternion}
                scale={[2.2, perforationBeamPose.length, 2.2]}
                renderOrder={4}
              >
                <cylinderGeometry args={[1, 1, 1, 14]} />
                <meshBasicMaterial
                  color="#f43f5e"
                  transparent
                  opacity={0.32}
                  depthWrite={false}
                />
              </mesh>
            )}
            <mesh
              position={overlay.opposite_wall_hit_world}
              scale={[6.5, 6.5, 6.5]}
              renderOrder={5}
            >
              <sphereGeometry args={[1, 16, 16]} />
              <meshBasicMaterial color="#f43f5e" transparent opacity={0.92} />
            </mesh>
            <mesh
              position={overlay.opposite_wall_hit_world}
              scale={[11.5, 11.5, 11.5]}
              renderOrder={5}
            >
              <sphereGeometry args={[1, 16, 16]} />
              <meshBasicMaterial
                color="#f43f5e"
                transparent
                opacity={0.28}
                depthWrite={false}
              />
            </mesh>
          </group>
        )}

        {/* Workpiece-Local Glowing Amber Kerf Trace */}
        <WorkpieceLocalGroup
          matrixArray={workpieceMatrix16}
          scaleVec={workpieceScaleVec}
          name="laser-kerf"
        >
          <group ref={kerfContainerRef} name="laser-kerf-trail" />
        </WorkpieceLocalGroup>
      </group>
    );
  },
);
LaserTubeOverlay3D.displayName = "LaserTubeOverlay3D";

// ---------------------------------------------------------------------------
// 2. 5-DOF 3P2R Arc Welding 3D Overlay (`welder_3p2r`)
// ---------------------------------------------------------------------------

interface WeldBeadRuntime {
  geometry: THREE.CylinderGeometry;
  material: THREE.MeshStandardMaterial;
  mesh: THREE.InstancedMesh;
  capacity: number;
}

interface ArcWeldingOverlay3DProps {
  overlay: ArcWeldingOverlayDTO;
  workpieceMatrix16: number[] | undefined;
  workpieceScaleVec: Vec3 | undefined;
}

const ArcWeldingOverlay3D: React.FC<ArcWeldingOverlay3DProps> = React.memo(
  ({ overlay, workpieceMatrix16, workpieceScaleVec }) => {
    const beadContainerRef = useRef<THREE.Group>(null);
    const beadRuntimeRef = useRef<WeldBeadRuntime | null>(null);

    // Paired mount/unmount disposal (StrictMode safe, zero GPU leaks)
    useEffect(() => {
      return () => {
        const rt = beadRuntimeRef.current;
        if (rt) {
          rt.mesh.parent?.remove(rt.mesh);
          rt.mesh.dispose();
          rt.geometry.dispose();
          rt.material.dispose();
          beadRuntimeRef.current = null;
        }
      };
    }, []);

    const latestBeadTip = useMemo((): Vec3 | null => {
      const segs = Array.isArray(overlay.bead_segments_local)
        ? overlay.bead_segments_local
        : [];
      for (let i = segs.length - 1; i >= 0; i -= 1) {
        const s = segs[i];
        if (s && isValidVec3(s.p1)) return s.p1;
        if (s && isValidVec3(s.p0)) return s.p0;
      }
      return null;
    }, [overlay.bead_segments_local]);

    // Update InstancedMesh of 3D swept weld bead segments in Workpiece Local Frame
    useLayoutEffect(() => {
      const container = beadContainerRef.current;
      if (!container) return;

      const rawSegs = Array.isArray(overlay.bead_segments_local)
        ? overlay.bead_segments_local
        : [];
      const validSegs = rawSegs.filter(
        (s) => s && isValidVec3(s.p0) && isValidVec3(s.p1),
      );
      const count = validSegs.length;

      if (count === 0) {
        if (beadRuntimeRef.current) {
          beadRuntimeRef.current.mesh.count = 0;
          beadRuntimeRef.current.mesh.visible = false;
        }
        return;
      }

      if (!beadRuntimeRef.current || beadRuntimeRef.current.capacity < count) {
        const prev = beadRuntimeRef.current;
        const geometry = prev
          ? prev.geometry
          : new THREE.CylinderGeometry(0.5, 0.5, 1, 14);
        const material = prev
          ? prev.material
          : new THREE.MeshStandardMaterial({
              color: "#ffffff",
              metalness: 0.62,
              roughness: 0.34,
            });
        if (prev) {
          prev.mesh.parent?.remove(prev.mesh);
          prev.mesh.dispose();
        }
        const nextCapacity = Math.max(256, 1 << Math.ceil(Math.log2(count)));
        const mesh = new THREE.InstancedMesh(geometry, material, nextCapacity);
        mesh.frustumCulled = false;
        mesh.renderOrder = 2;
        container.add(mesh);
        beadRuntimeRef.current = {
          geometry,
          material,
          mesh,
          capacity: nextCapacity,
        };
      }

      const instancedMesh = beadRuntimeRef.current.mesh;
      instancedMesh.visible = true;
      instancedMesh.count = count;

      const mat = new THREE.Matrix4();
      const colX = new THREE.Vector3();
      const colY = new THREE.Vector3();
      const colZ = new THREE.Vector3();
      const refZ = new THREE.Vector3(0, 0, 1);
      const refX = new THREE.Vector3(1, 0, 0);
      const mid = new THREE.Vector3();
      const color = new THREE.Color();
      const cooledColor = new THREE.Color("#d4b886");
      const warmColor = new THREE.Color("#fb923c");
      const hotColor = new THREE.Color("#f97316");

      const hotTailCount = Math.min(4, Math.max(1, Math.ceil(count * 0.12)));

      for (let i = 0; i < count; i += 1) {
        const seg = validSegs[i];
        const widthMm = clamp(
          seg.width_mm || overlay.bead_width_mm || 6.0,
          1.0,
          60.0,
        );
        const heightMm = clamp(
          seg.height_mm || overlay.bead_height_mm || 2.2,
          0.6,
          30.0,
        );

        const dx = seg.p1[0] - seg.p0[0];
        const dy = seg.p1[1] - seg.p0[1];
        const dz = seg.p1[2] - seg.p0[2];
        const segLen = Math.hypot(dx, dy, dz);

        mid.set(
          (seg.p0[0] + seg.p1[0]) * 0.5,
          (seg.p0[1] + seg.p1[1]) * 0.5,
          (seg.p0[2] + seg.p1[2]) * 0.5,
        );

        if (segLen < 1e-3) {
          colX.set(widthMm, 0, 0);
          colY.set(0, widthMm, 0);
          colZ.set(0, 0, heightMm);
        } else {
          colY.set(dx / segLen, dy / segLen, dz / segLen);
          const ref = Math.abs(colY.z) < 0.9 ? refZ : refX;
          colX.crossVectors(colY, ref).normalize();
          colZ.crossVectors(colX, colY).normalize();

          colX.multiplyScalar(widthMm);
          colY.multiplyScalar(segLen + widthMm * 0.28);
          colZ.multiplyScalar(heightMm * 1.4);
        }

        mat.makeBasis(colX, colY, colZ);
        mat.setPosition(mid);
        instancedMesh.setMatrixAt(i, mat);

        const distFromTip = count - 1 - i;
        if (overlay.arc_active && distFromTip === 0) {
          color.copy(hotColor);
        } else if (overlay.arc_active && distFromTip < hotTailCount) {
          const coolT = distFromTip / hotTailCount;
          color.copy(warmColor).lerp(cooledColor, coolT);
        } else {
          color.copy(cooledColor);
        }
        instancedMesh.setColorAt(i, color);
      }

      instancedMesh.instanceMatrix.needsUpdate = true;
      if (instancedMesh.instanceColor) {
        instancedMesh.instanceColor.needsUpdate = true;
      }
    }, [
      overlay.bead_segments_local,
      overlay.bead_width_mm,
      overlay.bead_height_mm,
      overlay.arc_active,
    ]);

    // Torch Tilt Cone pose: apex at torch_tip_world, expanding along -torch_axis_world
    const coneTransform = useMemo(() => {
      if (
        !isValidVec3(overlay.torch_tip_world) ||
        !isValidVec3(overlay.torch_axis_world)
      ) {
        return null;
      }
      const ax = overlay.torch_axis_world;
      const len = Math.hypot(ax[0], ax[1], ax[2]);
      if (!Number.isFinite(len) || len < 1e-6) return null;
      const ux = ax[0] / len;
      const uy = ax[1] / len;
      const uz = ax[2] / len;
      const unitAxis = new THREE.Vector3(ux, uy, uz);

      const stickout =
        Number.isFinite(overlay.torch_stickout_mm) &&
        overlay.torch_stickout_mm > 0
          ? overlay.torch_stickout_mm
          : 15;
      const coneHeight = clamp(stickout * 3.5, 42, 130);
      const halfAngleRad =
        (clamp(overlay.torch_cone_half_angle_deg || 22, 2, 75) * Math.PI) / 180;
      const coneRadius = Math.max(4, coneHeight * Math.tan(halfAngleRad));

      const tip = overlay.torch_tip_world;
      const center: Vec3 = [
        tip[0] - ux * coneHeight * 0.5,
        tip[1] - uy * coneHeight * 0.5,
        tip[2] - uz * coneHeight * 0.5,
      ];
      const baseCenter: Vec3 = [
        tip[0] - ux * coneHeight,
        tip[1] - uy * coneHeight,
        tip[2] - uz * coneHeight,
      ];
      const wristRingPos: Vec3 = [
        tip[0] - ux * (coneHeight + 25),
        tip[1] - uy * (coneHeight + 25),
        tip[2] - uz * (coneHeight + 25),
      ];

      const coneQuat = new THREE.Quaternion().setFromUnitVectors(UP_Y, unitAxis);
      const rimQuat = new THREE.Quaternion().setFromUnitVectors(
        new THREE.Vector3(0, 0, 1),
        unitAxis,
      );

      return {
        center,
        baseCenter,
        wristRingPos,
        coneQuat,
        rimQuat,
        coneHeight,
        coneRadius,
      };
    }, [
      overlay.torch_tip_world,
      overlay.torch_axis_world,
      overlay.torch_stickout_mm,
      overlay.torch_cone_half_angle_deg,
    ]);

    const tiltWarning =
      Number.isFinite(overlay.torch_tilt_deg) && overlay.torch_tilt_deg > 45;
    const coneColor = tiltWarning ? "#f59e0b" : "#38bdf8";

    const effectiveTwistLevel =
      overlay.cable_twist_level ?? classifyCableTwistLevel(overlay.wrist_r_deg);
    const showTwistRing =
      effectiveTwistLevel !== "NORMAL" && isValidVec3(overlay.torch_tip_world);
    const twistColor =
      effectiveTwistLevel === "CRITICAL" ? "#ef4444" : "#f59e0b";

    const twistRingCenter: Vec3 = coneTransform
      ? coneTransform.wristRingPos
      : isValidVec3(overlay.torch_tip_world)
        ? [
            overlay.torch_tip_world[0],
            overlay.torch_tip_world[1],
            overlay.torch_tip_world[2] + 80,
          ]
        : [0, 0, 0];

    return (
      <group name="process-overlay-welder-3p2r">
        {/* Translucent Torch Tilt Cone */}
        {coneTransform && (
          <group name="weld-torch-tilt-cone">
            <mesh
              position={coneTransform.center}
              quaternion={coneTransform.coneQuat}
              scale={[
                coneTransform.coneRadius,
                coneTransform.coneHeight,
                coneTransform.coneRadius,
              ]}
              renderOrder={3}
            >
              <coneGeometry args={[1, 1, 28, 1, true]} />
              <meshBasicMaterial
                color={coneColor}
                transparent
                opacity={0.22}
                side={THREE.DoubleSide}
                depthWrite={false}
              />
            </mesh>
            <mesh
              position={coneTransform.baseCenter}
              quaternion={coneTransform.rimQuat}
              scale={[
                coneTransform.coneRadius,
                coneTransform.coneRadius,
                coneTransform.coneRadius,
              ]}
              renderOrder={3}
            >
              <torusGeometry args={[1, 0.03, 8, 32]} />
              <meshBasicMaterial
                color={coneColor}
                transparent
                opacity={0.6}
                depthWrite={false}
              />
            </mesh>
          </group>
        )}

        {/* Active Welding Arc Glow Sphere */}
        {overlay.arc_active && isValidVec3(overlay.torch_tip_world) && (
          <group name="weld-arc-glow" position={overlay.torch_tip_world}>
            <mesh scale={[5.5, 5.5, 5.5]} renderOrder={5}>
              <sphereGeometry args={[1, 18, 18]} />
              <meshBasicMaterial color="#ffffff" />
            </mesh>
            <mesh scale={[9.5, 9.5, 9.5]} renderOrder={5}>
              <sphereGeometry args={[1, 18, 18]} />
              <meshBasicMaterial
                color="#fb923c"
                transparent
                opacity={0.58}
                depthWrite={false}
              />
            </mesh>
            <mesh scale={[16.0, 16.0, 16.0]} renderOrder={5}>
              <sphereGeometry args={[1, 18, 18]} />
              <meshBasicMaterial
                color="#38bdf8"
                transparent
                opacity={0.28}
                depthWrite={false}
              />
            </mesh>
          </group>
        )}

        {/* Visual Wrist R (±270°) Cable-Twist Warning Ring */}
        {showTwistRing && (
          <group name="weld-cable-twist-ring" position={twistRingCenter}>
            <mesh renderOrder={4}>
              <torusGeometry args={[42, 3.2, 12, 36]} />
              <meshBasicMaterial
                color={twistColor}
                transparent
                opacity={effectiveTwistLevel === "CRITICAL" ? 0.92 : 0.78}
              />
            </mesh>
            {effectiveTwistLevel === "CRITICAL" && (
              <mesh renderOrder={4}>
                <torusGeometry args={[52, 1.6, 10, 36]} />
                <meshBasicMaterial
                  color="#ef4444"
                  transparent
                  opacity={0.45}
                  depthWrite={false}
                />
              </mesh>
            )}
          </group>
        )}

        {/* Workpiece-Local 3D Swept Weld Bead */}
        <WorkpieceLocalGroup
          matrixArray={workpieceMatrix16}
          scaleVec={workpieceScaleVec}
          name="weld-bead"
        >
          <group ref={beadContainerRef} name="weld-bead-instances" />
          {overlay.arc_active && latestBeadTip && (
            <mesh
              position={latestBeadTip}
              scale={[
                Math.max(3.5, (overlay.bead_width_mm || 6) * 0.55),
                Math.max(3.5, (overlay.bead_width_mm || 6) * 0.55),
                Math.max(2.0, (overlay.bead_height_mm || 2) * 0.8),
              ]}
              renderOrder={4}
            >
              <sphereGeometry args={[1, 16, 16]} />
              <meshBasicMaterial color="#f97316" transparent opacity={0.9} />
            </mesh>
          )}
        </WorkpieceLocalGroup>
      </group>
    );
  },
);
ArcWeldingOverlay3D.displayName = "ArcWeldingOverlay3D";

// ---------------------------------------------------------------------------
// 3. 5-DOF 3P2R Spray Painting 3D Overlay (`painter_3p2r`)
// ---------------------------------------------------------------------------

interface FanOutlineRuntime {
  geometry: THREE.BufferGeometry;
  material: THREE.LineBasicMaterial;
  lineLoop: THREE.Line;
}

interface HeatmapRuntime {
  geometry: THREE.BufferGeometry;
  material: THREE.MeshBasicMaterial;
  mesh: THREE.Mesh;
}

interface SprayPaintingOverlay3DProps {
  overlay: SprayPaintingOverlayDTO;
  workpieceMatrix16: number[] | undefined;
  workpieceScaleVec: Vec3 | undefined;
}

const SprayPaintingOverlay3D: React.FC<SprayPaintingOverlay3DProps> = React.memo(
  ({ overlay, workpieceMatrix16, workpieceScaleVec }) => {
    const fanGroupRef = useRef<THREE.Group>(null);
    const fanOutlineContainerRef = useRef<THREE.Group>(null);
    const fanOutlineRuntimeRef = useRef<FanOutlineRuntime | null>(null);
    const heatmapContainerRef = useRef<THREE.Group>(null);
    const heatmapRuntimeRef = useRef<HeatmapRuntime | null>(null);

    // Paired mount/unmount disposal (StrictMode safe, zero GPU leaks)
    useEffect(() => {
      return () => {
        const fanRt = fanOutlineRuntimeRef.current;
        if (fanRt) {
          fanRt.lineLoop.parent?.remove(fanRt.lineLoop);
          fanRt.geometry.dispose();
          fanRt.material.dispose();
          fanOutlineRuntimeRef.current = null;
        }
        const hmRt = heatmapRuntimeRef.current;
        if (hmRt) {
          hmRt.mesh.parent?.remove(hmRt.mesh);
          hmRt.geometry.dispose();
          hmRt.material.dispose();
          heatmapRuntimeRef.current = null;
        }
      };
    }, []);

    const fanColor = !overlay.booth_fan_ok
      ? "#ef4444"
      : !overlay.atomizing_air
        ? "#f59e0b"
        : "#38bdf8";

    // Create/sync elliptical footprint ring in fan local space
    useLayoutEffect(() => {
      const container = fanOutlineContainerRef.current;
      if (!container) return;

      if (!fanOutlineRuntimeRef.current) {
        const segments = 48;
        const pts = new Float32Array((segments + 1) * 3);
        for (let i = 0; i <= segments; i += 1) {
          const theta = (i / segments) * Math.PI * 2;
          pts[i * 3] = Math.cos(theta);
          pts[i * 3 + 1] = -0.5;
          pts[i * 3 + 2] = Math.sin(theta);
        }
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute("position", new THREE.BufferAttribute(pts, 3));
        const material = new THREE.LineBasicMaterial({
          color: fanColor,
          transparent: true,
          opacity: 0.72,
        });
        const lineLoop = new THREE.Line(geometry, material);
        lineLoop.renderOrder = 3;
        container.add(lineLoop);
        fanOutlineRuntimeRef.current = { geometry, material, lineLoop };
      } else {
        fanOutlineRuntimeRef.current.material.color.set(fanColor);
      }
    }, [fanColor]);

    // Apply asymmetric elliptical fan cone matrix anchored at gun_tip_world along gun_axis_world
    useLayoutEffect(() => {
      const group = fanGroupRef.current;
      if (!group) return;

      if (
        !overlay.spray_active ||
        !isValidVec3(overlay.gun_tip_world) ||
        !isValidVec3(overlay.gun_axis_world)
      ) {
        group.visible = false;
        return;
      }

      const axis = new THREE.Vector3(...overlay.gun_axis_world);
      if (axis.lengthSq() < 1e-12) {
        group.visible = false;
        return;
      }
      axis.normalize();

      // Gram-Schmidt orthonormal basis for (fan_major_axis_world, -gun_axis_world, fan_minor_axis_world)
      const major = isValidVec3(overlay.fan_major_axis_world)
        ? new THREE.Vector3(...overlay.fan_major_axis_world)
        : new THREE.Vector3(0, 1, 0);
      major.addScaledVector(axis, -major.dot(axis));
      if (major.lengthSq() < 1e-10) {
        const fallback =
          Math.abs(axis.x) < 0.9
            ? new THREE.Vector3(1, 0, 0)
            : new THREE.Vector3(0, 1, 0);
        major.crossVectors(axis, fallback);
      }
      major.normalize();

      const minor = isValidVec3(overlay.fan_minor_axis_world)
        ? new THREE.Vector3(...overlay.fan_minor_axis_world)
        : new THREE.Vector3().crossVectors(axis, major);
      minor.addScaledVector(axis, -minor.dot(axis));
      minor.addScaledVector(major, -minor.dot(major));
      if (minor.lengthSq() < 1e-10) {
        minor.crossVectors(axis, major);
      }
      minor.normalize();

      const negAxis = axis.clone().negate();
      // Keep right-handed determinant for [major, -axis, minor]
      const checkCross = new THREE.Vector3().crossVectors(major, negAxis);
      if (checkCross.dot(minor) < 0) {
        minor.negate();
      }

      const length = clamp(
        overlay.standoff_mm > 0 ? overlay.standoff_mm : 200,
        40,
        650,
      );
      const alphaMajorRad =
        (clamp(overlay.fan_half_angle_major_deg || 25, 1, 75) * Math.PI) / 180;
      const alphaMinorRad =
        (clamp(overlay.fan_half_angle_minor_deg || 6, 1, 75) * Math.PI) / 180;

      const rMajor = Math.max(2, length * Math.tan(alphaMajorRad));
      const rMinor = Math.max(2, length * Math.tan(alphaMinorRad));

      const colX = major.multiplyScalar(rMajor);
      const colY = negAxis.multiplyScalar(length);
      const colZ = minor.multiplyScalar(rMinor);

      const tip = overlay.gun_tip_world;
      const center = new THREE.Vector3(
        tip[0] + axis.x * length * 0.5,
        tip[1] + axis.y * length * 0.5,
        tip[2] + axis.z * length * 0.5,
      );

      group.visible = true;
      group.matrixAutoUpdate = false;
      group.matrix.makeBasis(colX, colY, colZ);
      group.matrix.setPosition(center);
      group.updateMatrixWorld(true);
    }, [
      overlay.spray_active,
      overlay.gun_tip_world,
      overlay.gun_axis_world,
      overlay.fan_major_axis_world,
      overlay.fan_minor_axis_world,
      overlay.fan_half_angle_major_deg,
      overlay.fan_half_angle_minor_deg,
      overlay.standoff_mm,
    ]);

    // Dynamically update per-vertex thickness heatmap buffer attributes in-place
    useLayoutEffect(() => {
      const container = heatmapContainerRef.current;
      if (!container) return;

      if (!heatmapRuntimeRef.current) {
        const geometry = new THREE.BufferGeometry();
        const material = new THREE.MeshBasicMaterial({
          vertexColors: true,
          side: THREE.DoubleSide,
          polygonOffset: true,
          polygonOffsetFactor: -1,
          polygonOffsetUnits: -1,
        });
        const mesh = new THREE.Mesh(geometry, material);
        mesh.name = "spray-thickness-heatmap";
        mesh.frustumCulled = false;
        mesh.renderOrder = 1;
        mesh.visible = false;
        container.add(mesh);
        heatmapRuntimeRef.current = { geometry, material, mesh };
      }

      const { geometry, mesh } = heatmapRuntimeRef.current;
      const buffers = buildSprayHeatmapGeometryBuffers(
        overlay.heatmap_grid,
        overlay.min_target_um,
        overlay.nominal_target_um,
        overlay.run_sag_um,
      );

      if (buffers.positions.length === 0 || buffers.indices.length === 0) {
        mesh.visible = false;
        geometry.setDrawRange(0, 0);
        return;
      }

      const existingPos = geometry.getAttribute("position") as
        | THREE.BufferAttribute
        | undefined;
      const existingNorm = geometry.getAttribute("normal") as
        | THREE.BufferAttribute
        | undefined;
      const existingCol = geometry.getAttribute("color") as
        | THREE.BufferAttribute
        | undefined;
      const existingIdx = geometry.getIndex();

      const sameLayout =
        existingPos !== undefined &&
        existingNorm !== undefined &&
        existingCol !== undefined &&
        existingIdx !== null &&
        existingPos.array.length === buffers.positions.length &&
        existingCol.array.length === buffers.colors.length &&
        existingIdx.array.length === buffers.indices.length;

      if (sameLayout) {
        (existingPos.array as Float32Array).set(buffers.positions);
        (existingNorm.array as Float32Array).set(buffers.normals);
        (existingCol.array as Float32Array).set(buffers.colors);
        existingPos.needsUpdate = true;
        existingNorm.needsUpdate = true;
        existingCol.needsUpdate = true;
      } else {
        geometry.setAttribute(
          "position",
          new THREE.BufferAttribute(buffers.positions, 3),
        );
        geometry.setAttribute(
          "normal",
          new THREE.BufferAttribute(buffers.normals, 3),
        );
        geometry.setAttribute(
          "color",
          new THREE.BufferAttribute(buffers.colors, 3),
        );
        geometry.setIndex(new THREE.BufferAttribute(buffers.indices, 1));
        geometry.computeBoundingSphere();
      }

      geometry.setDrawRange(0, buffers.indices.length);
      mesh.visible = true;
    }, [
      overlay.heatmap_grid,
      overlay.min_target_um,
      overlay.nominal_target_um,
      overlay.run_sag_um,
    ]);

    return (
      <group name="process-overlay-painter-3p2r">
        {/* Translucent Elliptical Spray Fan Cone */}
        <group ref={fanGroupRef} name="spray-elliptical-fan-cone" visible={false}>
          <mesh renderOrder={3}>
            <coneGeometry args={[1, 1, 32, 1, true]} />
            <meshBasicMaterial
              color={fanColor}
              transparent
              opacity={0.24}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>
          <mesh scale={[0.55, 1.0, 0.55]} renderOrder={3}>
            <coneGeometry args={[1, 1, 32, 1, true]} />
            <meshBasicMaterial
              color={fanColor}
              transparent
              opacity={0.16}
              side={THREE.DoubleSide}
              depthWrite={false}
            />
          </mesh>
          <group ref={fanOutlineContainerRef} name="spray-fan-outline" />
        </group>

        {/* Live Per-Vertex Thickness Heatmap Mesh (Δh_v um) in Workpiece Local Frame */}
        <WorkpieceLocalGroup
          matrixArray={workpieceMatrix16}
          scaleVec={workpieceScaleVec}
          name="spray-heatmap"
        >
          <group ref={heatmapContainerRef} name="spray-heatmap-container" />
        </WorkpieceLocalGroup>
      </group>
    );
  },
);
SprayPaintingOverlay3D.displayName = "SprayPaintingOverlay3D";

// ---------------------------------------------------------------------------
// Top-Level ProcessOverlay3D Router
// ---------------------------------------------------------------------------

export interface ProcessOverlay3DProps {
  processOverlay: ProcessOverlayDTO | null | undefined;
  workpieceMatrix16: number[] | undefined;
  workpieceScaleVec?: Vec3 | undefined;
}

export const ProcessOverlay3D: React.FC<ProcessOverlay3DProps> = React.memo(
  ({ processOverlay, workpieceMatrix16, workpieceScaleVec }) => {
    if (!processOverlay) {
      return null;
    }

    if (processOverlay.kind === "laser_tube" && processOverlay.laser_tube) {
      return (
        <LaserTubeOverlay3D
          overlay={processOverlay.laser_tube}
          workpieceMatrix16={workpieceMatrix16}
          workpieceScaleVec={workpieceScaleVec}
        />
      );
    }

    const welderData =
      processOverlay.welder_3p2r ?? processOverlay.arc_welding ?? null;
    if (processOverlay.kind === "welder_3p2r" && welderData) {
      return (
        <ArcWeldingOverlay3D
          overlay={welderData}
          workpieceMatrix16={workpieceMatrix16}
          workpieceScaleVec={workpieceScaleVec}
        />
      );
    }

    const painterData =
      processOverlay.painter_3p2r ?? processOverlay.spray_painting ?? null;
    if (processOverlay.kind === "painter_3p2r" && painterData) {
      return (
        <SprayPaintingOverlay3D
          overlay={painterData}
          workpieceMatrix16={workpieceMatrix16}
          workpieceScaleVec={workpieceScaleVec}
        />
      );
    }

    return null;
  },
);
ProcessOverlay3D.displayName = "ProcessOverlay3D";
