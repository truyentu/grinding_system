import React, { useEffect, useMemo, useState } from "react";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import type {
  JointInfoDTO,
  MachineCategory,
  MountSpecDTO,
  Vec3,
} from "../types/sim.ts";
import {
  localOriginToWorldTransform,
  rotationMatrixToQuaternion,
} from "../utils/builderTransforms.ts";
import {
  computeJointAxisVisualWorld,
  IDENTITY_COL_MAJOR_16,
} from "../utils/cadBuilderHelpers.ts";

const UP_Y = new THREE.Vector3(0, 1, 0);

interface BuilderGpuAssets {
  shaftGeom: THREE.CylinderGeometry;
  coneGeom: THREE.ConeGeometry;
  pivotSphereGeom: THREE.SphereGeometry;
  ringGeom: THREE.TorusGeometry;
  mountCoreGeom: THREE.SphereGeometry;
  mountHaloGeom: THREE.SphereGeometry;
  triadAxisGeom: THREE.CylinderGeometry;
  measureSphereGeom: THREE.SphereGeometry;
  prismaticMat: THREE.MeshBasicMaterial;
  revoluteMat: THREE.MeshBasicMaterial;
  revoluteRingMat: THREE.MeshBasicMaterial;
  toolCoreMat: THREE.MeshBasicMaterial;
  toolHaloMat: THREE.MeshBasicMaterial;
  workpieceCoreMat: THREE.MeshBasicMaterial;
  workpieceHaloMat: THREE.MeshBasicMaterial;
  axisXMat: THREE.MeshBasicMaterial;
  axisYMat: THREE.MeshBasicMaterial;
  axisZMat: THREE.MeshBasicMaterial;
  measureMat: THREE.MeshBasicMaterial;
}

function createBuilderGpuAssets(): BuilderGpuAssets {
  const shaftGeom = new THREE.CylinderGeometry(1, 1, 1, 16);
  const coneGeom = new THREE.ConeGeometry(1, 1, 20);
  const pivotSphereGeom = new THREE.SphereGeometry(1, 16, 16);
  const ringGeom = new THREE.TorusGeometry(1, 0.08, 14, 48);
  const mountCoreGeom = new THREE.SphereGeometry(1, 16, 16);
  const mountHaloGeom = new THREE.SphereGeometry(1, 20, 20);
  const triadAxisGeom = new THREE.CylinderGeometry(1, 1, 1, 10);
  const measureSphereGeom = new THREE.SphereGeometry(1, 18, 18);

  const prismaticMat = new THREE.MeshBasicMaterial({
    color: "#38bdf8",
    transparent: true,
    opacity: 0.94,
    depthTest: false,
  });
  const revoluteMat = new THREE.MeshBasicMaterial({
    color: "#c084fc",
    transparent: true,
    opacity: 0.94,
    depthTest: false,
  });
  const revoluteRingMat = new THREE.MeshBasicMaterial({
    color: "#c084fc",
    transparent: true,
    opacity: 0.72,
    depthTest: false,
  });
  const toolCoreMat = new THREE.MeshBasicMaterial({
    color: "#fb923c",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });
  const toolHaloMat = new THREE.MeshBasicMaterial({
    color: "#fb923c",
    transparent: true,
    opacity: 0.28,
    depthWrite: false,
    depthTest: false,
  });
  const workpieceCoreMat = new THREE.MeshBasicMaterial({
    color: "#22c55e",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });
  const workpieceHaloMat = new THREE.MeshBasicMaterial({
    color: "#22c55e",
    transparent: true,
    opacity: 0.28,
    depthWrite: false,
    depthTest: false,
  });
  const axisXMat = new THREE.MeshBasicMaterial({
    color: "#ef4444",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });
  const axisYMat = new THREE.MeshBasicMaterial({
    color: "#22c55e",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });
  const axisZMat = new THREE.MeshBasicMaterial({
    color: "#3b82f6",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });
  const measureMat = new THREE.MeshBasicMaterial({
    color: "#facc15",
    transparent: true,
    opacity: 0.95,
    depthTest: false,
  });

  return {
    shaftGeom,
    coneGeom,
    pivotSphereGeom,
    ringGeom,
    mountCoreGeom,
    mountHaloGeom,
    triadAxisGeom,
    measureSphereGeom,
    prismaticMat,
    revoluteMat,
    revoluteRingMat,
    toolCoreMat,
    toolHaloMat,
    workpieceCoreMat,
    workpieceHaloMat,
    axisXMat,
    axisYMat,
    axisZMat,
    measureMat,
  };
}

function disposeBuilderGpuAssets(assets: BuilderGpuAssets): void {
  assets.shaftGeom.dispose();
  assets.coneGeom.dispose();
  assets.pivotSphereGeom.dispose();
  assets.ringGeom.dispose();
  assets.mountCoreGeom.dispose();
  assets.mountHaloGeom.dispose();
  assets.triadAxisGeom.dispose();
  assets.measureSphereGeom.dispose();
  assets.prismaticMat.dispose();
  assets.revoluteMat.dispose();
  assets.revoluteRingMat.dispose();
  assets.toolCoreMat.dispose();
  assets.toolHaloMat.dispose();
  assets.workpieceCoreMat.dispose();
  assets.workpieceHaloMat.dispose();
  assets.axisXMat.dispose();
  assets.axisYMat.dispose();
  assets.axisZMat.dispose();
  assets.measureMat.dispose();
}

function getBuilderAidScale(category?: MachineCategory): number {
  if (category === "pressbrake") return 2.8;
  if (
    category === "laser_tube" ||
    category === "welder_3p2r" ||
    category === "painter_3p2r"
  ) {
    return 2.0;
  }
  return 1.0;
}

function resolveMountPose(
  mount: MountSpecDTO | undefined,
  linkMatrices: Record<string, number[]> | undefined,
): { position: Vec3; quaternion: [number, number, number, number] } | null {
  if (!mount || !mount.parent_link) return null;
  const rawMat = linkMatrices?.[mount.parent_link];
  const parentMat =
    Array.isArray(rawMat) && rawMat.length === 16
      ? rawMat
      : IDENTITY_COL_MAJOR_16;
  const pose = localOriginToWorldTransform(
    parentMat,
    mount.origin_xyz ?? [0, 0, 0],
    mount.origin_rpy ?? [0, 0, 0],
  );
  const quat = rotationMatrixToQuaternion(pose.rotation3x3);
  return {
    position: pose.position,
    quaternion: quat,
  };
}

export interface BuilderViewportAids3DProps {
  selectedJoint: JointInfoDTO | null;
  selectedParentMatrix16: number[] | null;
  mounts?: Record<string, MountSpecDTO>;
  linkMatrices?: Record<string, number[]>;
  machineCategory?: MachineCategory;
  measureP1: Vec3 | null;
  measureP2: Vec3 | null;
}

export const BuilderViewportAids3D: React.FC<BuilderViewportAids3DProps> =
  React.memo(
    ({
      selectedJoint,
      selectedParentMatrix16,
      mounts,
      linkMatrices,
      machineCategory,
      measureP1,
      measureP2,
    }) => {
      const [assets, setAssets] = useState<BuilderGpuAssets | null>(null);

      useEffect(() => {
        const created = createBuilderGpuAssets();
        setAssets(created);
        return () => {
          disposeBuilderGpuAssets(created);
        };
      }, []);

      const scale = getBuilderAidScale(machineCategory);

      const jointAxisAid = useMemo(() => {
        if (!selectedJoint) return null;
        const vis = computeJointAxisVisualWorld(
          selectedParentMatrix16 ?? undefined,
          selectedJoint,
        );
        if (!vis.isPrismatic && !vis.isRevolute) return null;
        const dir = new THREE.Vector3(
          vis.axisDirWorld[0],
          vis.axisDirWorld[1],
          vis.axisDirWorld[2],
        ).normalize();
        const quat = new THREE.Quaternion().setFromUnitVectors(UP_Y, dir);
        return {
          ...vis,
          quaternion: [quat.x, quat.y, quat.z, quat.w] as [
            number,
            number,
            number,
            number,
          ],
        };
      }, [selectedJoint, selectedParentMatrix16]);

      const toolMountPose = useMemo(
        () => resolveMountPose(mounts?.tool ?? mounts?.active_tool, linkMatrices),
        [mounts?.tool, mounts?.active_tool, linkMatrices],
      );

      const workpieceMountPose = useMemo(
        () => resolveMountPose(mounts?.workpiece, linkMatrices),
        [mounts?.workpiece, linkMatrices],
      );

      if (!assets) {
        return null;
      }

      const shaftLen = 68 * scale;
      const shaftRadius = 2.0 * scale;
      const coneLen = 16 * scale;
      const coneRadius = 5.8 * scale;
      const ringRadius = 28 * scale;

      const mountCoreR = 4.2 * scale;
      const mountHaloR = 9.5 * scale;
      const triadLen = 30 * scale;
      const triadR = 1.2 * scale;
      const measureR = 4.5 * scale;

      const renderMountTriad = (
        keyName: string,
        pose: { position: Vec3; quaternion: [number, number, number, number] },
        coreMat: THREE.MeshBasicMaterial,
        haloMat: THREE.MeshBasicMaterial,
      ) => (
        <group
          key={keyName}
          name={`builder-mount-${keyName}`}
          position={pose.position}
          quaternion={pose.quaternion}
        >
          <mesh
            geometry={assets.mountCoreGeom}
            material={coreMat}
            scale={[mountCoreR, mountCoreR, mountCoreR]}
            renderOrder={11}
          />
          <mesh
            geometry={assets.mountHaloGeom}
            material={haloMat}
            scale={[mountHaloR, mountHaloR, mountHaloR]}
            renderOrder={10}
          />
          {/* +X red */}
          <mesh
            geometry={assets.triadAxisGeom}
            material={assets.axisXMat}
            position={[triadLen * 0.5, 0, 0]}
            rotation={[0, 0, -Math.PI / 2]}
            scale={[triadR, triadLen, triadR]}
            renderOrder={11}
          />
          {/* +Y green */}
          <mesh
            geometry={assets.triadAxisGeom}
            material={assets.axisYMat}
            position={[0, triadLen * 0.5, 0]}
            scale={[triadR, triadLen, triadR]}
            renderOrder={11}
          />
          {/* +Z blue */}
          <mesh
            geometry={assets.triadAxisGeom}
            material={assets.axisZMat}
            position={[0, 0, triadLen * 0.5]}
            rotation={[Math.PI / 2, 0, 0]}
            scale={[triadR, triadLen, triadR]}
            renderOrder={11}
          />
        </group>
      );

      return (
        <group name="builder-viewport-aids-3d">
          {/* 3D Joint Axis Arrow & Revolute Rotation Plane Ring */}
          {jointAxisAid && (
            <group
              name="builder-joint-axis-aid"
              position={jointAxisAid.pivotWorld}
              quaternion={jointAxisAid.quaternion}
            >
              <mesh
                geometry={assets.pivotSphereGeom}
                material={
                  jointAxisAid.isRevolute
                    ? assets.revoluteMat
                    : assets.prismaticMat
                }
                scale={[shaftRadius * 2.2, shaftRadius * 2.2, shaftRadius * 2.2]}
                renderOrder={12}
              />
              <mesh
                geometry={assets.shaftGeom}
                material={
                  jointAxisAid.isRevolute
                    ? assets.revoluteMat
                    : assets.prismaticMat
                }
                position={[0, shaftLen * 0.5, 0]}
                scale={[shaftRadius, shaftLen, shaftRadius]}
                renderOrder={12}
              />
              <mesh
                geometry={assets.coneGeom}
                material={
                  jointAxisAid.isRevolute
                    ? assets.revoluteMat
                    : assets.prismaticMat
                }
                position={[0, shaftLen + coneLen * 0.5, 0]}
                scale={[coneRadius, coneLen, coneRadius]}
                renderOrder={12}
              />
              {jointAxisAid.isRevolute && (
                <mesh
                  geometry={assets.ringGeom}
                  material={assets.revoluteRingMat}
                  rotation={[Math.PI / 2, 0, 0]}
                  scale={[ringRadius, ringRadius, ringRadius]}
                  renderOrder={12}
                />
              )}
            </group>
          )}

          {/* Semantic Mount Triads (Tool TCP orange halo, Workpiece Datum green halo) */}
          {toolMountPose &&
            renderMountTriad(
              "tool",
              toolMountPose,
              assets.toolCoreMat,
              assets.toolHaloMat,
            )}
          {workpieceMountPose &&
            renderMountTriad(
              "workpiece",
              workpieceMountPose,
              assets.workpieceCoreMat,
              assets.workpieceHaloMat,
            )}

          {/* 2-Point 3D Distance Ruler */}
          {measureP1 && (
            <mesh
              name="builder-measure-p1"
              geometry={assets.measureSphereGeom}
              material={assets.measureMat}
              position={measureP1}
              scale={[measureR, measureR, measureR]}
              renderOrder={13}
            />
          )}
          {measureP2 && (
            <mesh
              name="builder-measure-p2"
              geometry={assets.measureSphereGeom}
              material={assets.measureMat}
              position={measureP2}
              scale={[measureR, measureR, measureR]}
              renderOrder={13}
            />
          )}
          {measureP1 && measureP2 && (
            <Line
              points={[measureP1, measureP2]}
              color="#facc15"
              lineWidth={2.5}
              dashed
              dashSize={10 * scale}
              gapSize={5 * scale}
              depthTest={false}
              renderOrder={13}
            />
          )}
        </group>
      );
    },
  );
BuilderViewportAids3D.displayName = "BuilderViewportAids3D";
