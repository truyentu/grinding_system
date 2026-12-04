import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type {
  AssemblyOpRequestDTO,
  BuilderPickMode,
  CadAssetImportResponseDTO,
  CadSourceUnit,
  CreateMachineRequestDTO,
  GizmoMode,
  JointInfoDTO,
  JointType,
  LinkSpecDTO,
  MachineCategory,
  MachineManifestDTO,
  MachineSummary,
  ManifestMutationResponseDTO,
  MountSpecDTO,
  SensorType,
  ShellVisibilityMode,
  SimStateFrame,
  SurfacePickHitDTO,
  Vec3,
  VirtualSensorSpecDTO,
  VisibilityGroup,
  WorldUp,
} from "../types/sim.ts";
import {
  CAD_SOURCE_UNITS,
  MACHINE_CATEGORIES,
  SENSOR_TYPES,
  SHELL_VISIBILITY_MODES,
  VISIBILITY_GROUPS,
} from "../types/sim.ts";
import {
  buildCadUploadUrl,
  computeDistanceMeasurement3D,
  computeSnapTargetWorldPoint,
  getDescendantLinkIds,
  getRootLinkId,
  inferLinkCadBounds,
  resolveMountOriginFromWorldPick,
  sanitizeIdentifier,
  worldPointToParentLocalOrigin,
} from "../utils/cadBuilderHelpers.ts";
import type { SnapTargetMode } from "../utils/cadBuilderHelpers.ts";
import { roundVec3 } from "../utils/builderTransforms.ts";

export interface MachineBuilderPanelProps {
  manifest: MachineManifestDTO;
  machines: MachineSummary[];
  simState: SimStateFrame | null;
  wsConnected: boolean;
  selectedJointId: string | null;
  gizmoMode: GizmoMode;
  keepWorldPose: boolean;
  builderPickMode: BuilderPickMode;
  measureP1: Vec3 | null;
  measureP2: Vec3 | null;
  pendingSurfacePick: {
    seq: number;
    mode: BuilderPickMode;
    hit: SurfacePickHitDTO;
  } | null;
  pendingPivotCommit: {
    seq: number;
    jointId: string;
    originXyz: Vec3;
    originRpy: Vec3;
  } | null;
  onSelectJoint: (jointId: string) => void;
  onChangeGizmoMode: (mode: GizmoMode) => void;
  onChangeKeepWorldPose: (keep: boolean) => void;
  onChangeBuilderPickMode: (mode: BuilderPickMode) => void;
  onClearMeasurement: () => void;
  onJointOriginChange: (
    jointId: string,
    originXyz: Vec3,
    originRpy: Vec3,
  ) => void;
  onManifestSaved: (
    response: ManifestMutationResponseDTO,
    focusJointId?: string | null,
  ) => void;
  onUrdfImported: (response: ManifestMutationResponseDTO) => void;
}

interface TreeRow {
  kind: "link" | "joint";
  depth: number;
  link?: LinkSpecDTO;
  joint?: JointInfoDTO;
  childLink?: LinkSpecDTO;
}

const JOINT_TYPE_COLORS: Record<JointType, { bg: string; text: string }> = {
  fixed: { bg: "rgba(100, 116, 139, 0.28)", text: "#cbd5e1" },
  prismatic: { bg: "rgba(14, 165, 233, 0.24)", text: "#38bdf8" },
  revolute: { bg: "rgba(168, 85, 247, 0.24)", text: "#c084fc" },
  dual_gantry_coupled: { bg: "rgba(245, 158, 11, 0.24)", text: "#fbbf24" },
  linear_stretch: { bg: "rgba(16, 185, 129, 0.24)", text: "#34d399" },
};

const AXIS_PRESETS: ReadonlyArray<{ label: string; axis: Vec3; sign: 1 | -1 }> = [
  { label: "+X", axis: [1, 0, 0], sign: 1 },
  { label: "-X", axis: [1, 0, 0], sign: -1 },
  { label: "+Y", axis: [0, 1, 0], sign: 1 },
  { label: "-Y", axis: [0, 1, 0], sign: -1 },
  { label: "+Z", axis: [0, 0, 1], sign: 1 },
  { label: "-Z", axis: [0, 0, 1], sign: -1 },
];

const CARD_STYLE: React.CSSProperties = {
  padding: 10,
  background: "#1e293b",
  border: "1px solid #334155",
  borderRadius: 8,
  display: "flex",
  flexDirection: "column",
  gap: 8,
};

const INPUT_STYLE: React.CSSProperties = {
  width: "100%",
  boxSizing: "border-box",
  padding: "5px 6px",
  borderRadius: 5,
  border: "1px solid #334155",
  background: "#0f172a",
  color: "#f1f5f9",
  fontSize: 11,
  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
};

const LABEL_HEADER_STYLE: React.CSSProperties = {
  fontSize: 10.5,
  fontWeight: 600,
  textTransform: "uppercase",
  letterSpacing: "0.04em",
  color: "#94a3b8",
};

function stripRuntimeManifestMeta(
  manifest: MachineManifestDTO,
): Record<string, unknown> {
  const {
    has_workpiece: _hasWorkpiece,
    default_cycle_summary: _defaultCycleSummary,
    ...clean
  } = manifest;
  return clean;
}

function buildAssemblyTree(
  links: readonly LinkSpecDTO[],
  joints: readonly JointInfoDTO[],
): TreeRow[] {
  const linkMap = new Map<string, LinkSpecDTO>();
  for (const link of links) {
    linkMap.set(link.id, link);
  }

  const childLinkIds = new Set<string>();
  const outgoing = new Map<string, JointInfoDTO[]>();
  for (const joint of joints) {
    if (joint.child) {
      childLinkIds.add(joint.child);
    }
    if (joint.parent) {
      const list = outgoing.get(joint.parent) ?? [];
      list.push(joint);
      outgoing.set(joint.parent, list);
    }
  }

  const roots = links.filter((l) => !childLinkIds.has(l.id));
  const rows: TreeRow[] = [];
  const visitedLinks = new Set<string>();
  const visitedJoints = new Set<string>();

  const visitJointRecursive = (joint: JointInfoDTO, depth: number) => {
    if (visitedJoints.has(joint.id)) return;
    visitedJoints.add(joint.id);
    const childLink = joint.child ? linkMap.get(joint.child) : undefined;
    rows.push({
      kind: "joint",
      depth,
      joint,
      childLink,
    });
    if (childLink && !visitedLinks.has(childLink.id)) {
      visitedLinks.add(childLink.id);
      const nextJoints = outgoing.get(childLink.id) ?? [];
      for (const next of nextJoints) {
        visitJointRecursive(next, depth + 1);
      }
    }
  };

  for (const root of roots) {
    if (visitedLinks.has(root.id)) continue;
    visitedLinks.add(root.id);
    rows.push({ kind: "link", depth: 0, link: root });
    const childJoints = outgoing.get(root.id) ?? [];
    for (const joint of childJoints) {
      visitJointRecursive(joint, 1);
    }
  }

  for (const joint of joints) {
    if (!visitedJoints.has(joint.id)) {
      visitJointRecursive(joint, 0);
    }
  }
  for (const link of links) {
    if (!visitedLinks.has(link.id)) {
      rows.push({ kind: "link", depth: 0, link });
    }
  }

  return rows;
}

function triggerBlobDownload(
  content: BlobPart,
  mimeType: string,
  filename: string,
): void {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  window.setTimeout(() => URL.revokeObjectURL(url), 1000);
}

async function extractHttpErrorDetail(res: Response): Promise<string> {
  try {
    const text = await res.text();
    if (!text) return `HTTP ${res.status}`;
    try {
      const parsed = JSON.parse(text) as { detail?: unknown };
      if (typeof parsed.detail === "string") return parsed.detail;
      if (parsed.detail !== undefined) return JSON.stringify(parsed.detail);
    } catch {
      // plain text body
    }
    return text.slice(0, 260);
  } catch {
    return `HTTP ${res.status}`;
  }
}

function formatNum(value: number, digits: number): string {
  if (!Number.isFinite(value)) return "0";
  const rounded = Number(value.toFixed(digits));
  return Object.is(rounded, -0) ? "0" : String(rounded);
}

function parseFiniteOr(raw: string, fallback: number): number {
  const n = Number.parseFloat(raw);
  return Number.isFinite(n) ? n : fallback;
}

export const MachineBuilderPanel: React.FC<MachineBuilderPanelProps> = ({
  manifest,
  machines,
  simState,
  wsConnected,
  selectedJointId,
  gizmoMode,
  keepWorldPose,
  builderPickMode,
  measureP1,
  measureP2,
  pendingSurfacePick,
  pendingPivotCommit,
  onSelectJoint,
  onChangeGizmoMode,
  onChangeKeepWorldPose,
  onChangeBuilderPickMode,
  onClearMeasurement,
  onJointOriginChange,
  onManifestSaved,
  onUrdfImported,
}) => {
  const [persistToDisk, setPersistToDisk] = useState(false);
  const [importMachineId, setImportMachineId] = useState("");
  const [busyAction, setBusyAction] = useState<string | null>(null);
  const [statusNotice, setStatusNotice] = useState<{
    kind: "ok" | "error";
    text: string;
  } | null>(null);

  // Selected link tracking (follows selected joint's child, or root/clicked link)
  const rootLinkId = useMemo(
    () => getRootLinkId(manifest.links, manifest.joints),
    [manifest.links, manifest.joints],
  );
  const [selectedLinkId, setSelectedLinkId] = useState<string | null>(rootLinkId);

  // Active numeric field draft for origin XYZ/RPY inputs
  const [editingField, setEditingField] = useState<string | null>(null);
  const [draftValue, setDraftValue] = useState<string>("");
  const [pivotDraftXyz, setPivotDraftXyz] = useState<Vec3>([0, 0, 0]);
  const [pivotDraftRpy, setPivotDraftRpy] = useState<Vec3>([0, 0, 0]);

  // New / Clone Machine drawer state
  const [showCreateDrawer, setShowCreateDrawer] = useState(false);
  const [newMachineDisplayName, setNewMachineDisplayName] = useState("My Custom Grinder");
  const [newMachineId, setNewMachineId] = useState("my_custom_grinder");
  const [newMachineCategory, setNewMachineCategory] = useState<MachineCategory>("grinder");
  const [newMachineWorldUp, setNewMachineWorldUp] = useState<WorldUp>("+Z");
  const [cloneFromId, setCloneFromId] = useState<string>("");
  const [createPersist, setCreatePersist] = useState(false);

  // Multi-file CAD uploader state
  const [cadDragActive, setCadDragActive] = useState(false);
  const [cadSourceUnit, setCadSourceUnit] = useState<CadSourceUnit>("auto");
  const [cadParentLinkId, setCadParentLinkId] = useState<string>(rootLinkId ?? "");
  const [cadJointType, setCadJointType] = useState<"fixed" | "prismatic" | "revolute">("fixed");
  const [cadAxisName, setCadAxisName] = useState("");
  const [cadColorHex, setCadColorHex] = useState("#94a3b8");
  const [cadVisibilityGroup, setCadVisibilityGroup] = useState<VisibilityGroup>("ACTUATOR");
  const [lastImportedCad, setLastImportedCad] = useState<CadAssetImportResponseDTO | null>(null);

  // Add primitive drawer state
  const [showPrimitiveDrawer, setShowPrimitiveDrawer] = useState(false);
  const [primKind, setPrimKind] = useState<"box" | "cylinder">("box");
  const [primLinkId, setPrimLinkId] = useState("custom_block");
  const [primParentId, setPrimParentId] = useState<string>(rootLinkId ?? "");
  const [primJointType, setPrimJointType] = useState<"fixed" | "prismatic" | "revolute">("fixed");
  const [primSize, setPrimSize] = useState<Vec3>([120, 80, 40]);
  const [primRadius, setPrimRadius] = useState(30);
  const [primLength, setPrimLength] = useState(80);
  const [primColorHex, setPrimColorHex] = useState("#64748b");

  // Link style & reparent draft state
  const [linkColorHex, setLinkColorHex] = useState("#94a3b8");
  const [linkVisGroup, setLinkVisGroup] = useState<VisibilityGroup>("ACTUATOR");
  const [linkDefaultVis, setLinkDefaultVis] = useState<ShellVisibilityMode>("SOLID");
  const [reparentTargetId, setReparentTargetId] = useState<string>(rootLinkId ?? "");

  // Joint kinematics draft state
  const [jointTypeDraft, setJointTypeDraft] = useState<JointType>("fixed");
  const [jointAxisDraft, setJointAxisDraft] = useState<Vec3>([0, 0, 1]);
  const [jointSignDraft, setJointSignDraft] = useState<-1 | 1>(1);
  const [jointMinLimit, setJointMinLimit] = useState<string>("-100");
  const [jointMaxLimit, setJointMaxLimit] = useState<string>("100");
  const [jointHomeDraft, setJointHomeDraft] = useState<string>("0");
  const [jointContinuousDraft, setJointContinuousDraft] = useState<boolean>(false);
  const [jointAxisNameDraft, setJointAxisNameDraft] = useState<string>("");
  const [jointMimicTarget, setJointMimicTarget] = useState<string>("");
  const [jointMimicMult, setJointMimicMult] = useState<string>("1");
  const [jointMimicOffset, setJointMimicOffset] = useState<string>("0");
  const [jointPneumaticDraft, setJointPneumaticDraft] = useState<boolean>(false);

  // Mount editor draft state
  const toolMountKey = manifest.mounts?.tool
    ? "tool"
    : manifest.mounts?.active_tool
      ? "active_tool"
      : "tool";
  const [toolParentDraft, setToolParentDraft] = useState<string>(rootLinkId ?? "");
  const [toolXyzDraft, setToolXyzDraft] = useState<Vec3>([0, 0, 0]);
  const [wpParentDraft, setWpParentDraft] = useState<string>(rootLinkId ?? "");
  const [wpXyzDraft, setWpXyzDraft] = useState<Vec3>([0, 0, 0]);

  // Sensor drawer state
  const [showSensorDrawer, setShowSensorDrawer] = useState(false);
  const [sensorIdDraft, setSensorIdDraft] = useState("S_PROBE_1");
  const [sensorTypeDraft, setSensorTypeDraft] = useState<SensorType>("contact_probe");
  const [sensorLinkDraft, setSensorLinkDraft] = useState<string>(rootLinkId ?? "");
  const [sensorTargetGroupDraft, setSensorTargetGroupDraft] = useState("WORKPIECE");
  const [sensorPlcInputDraft, setSensorPlcInputDraft] = useState("IN20");

  const urdfFileInputRef = useRef<HTMLInputElement | null>(null);
  const msimFileInputRef = useRef<HTMLInputElement | null>(null);
  const cadFileInputRef = useRef<HTMLInputElement | null>(null);
  const lastProcessedPickSeqRef = useRef<number>(0);
  const lastProcessedCommitSeqRef = useRef<number>(0);

  const treeRows = useMemo(
    () => buildAssemblyTree(manifest.links, manifest.joints),
    [manifest.links, manifest.joints],
  );

  const selectedJoint = useMemo(
    () => manifest.joints.find((j) => j.id === selectedJointId) ?? null,
    [manifest.joints, selectedJointId],
  );

  const selectedLink = useMemo(() => {
    const byExplicit = selectedLinkId
      ? manifest.links.find((l) => l.id === selectedLinkId)
      : undefined;
    if (byExplicit) return byExplicit;
    if (selectedJoint?.child) {
      const byJoint = manifest.links.find((l) => l.id === selectedJoint.child);
      if (byJoint) return byJoint;
    }
    return manifest.links[0] ?? null;
  }, [manifest.links, selectedLinkId, selectedJoint?.child]);

  const currentJointAxisName = useMemo(() => {
    if (!selectedJoint) return "";
    for (const [ax, jid] of Object.entries(manifest.axis_mapping)) {
      if (jid === selectedJoint.id) return ax;
    }
    return "";
  }, [manifest.axis_mapping, selectedJoint]);

  // Sync link/parent defaults when manifest or rootLinkId changes
  useEffect(() => {
    if (!rootLinkId) return;
    setCadParentLinkId((prev) =>
      manifest.links.some((l) => l.id === prev) ? prev : rootLinkId,
    );
    setPrimParentId((prev) =>
      manifest.links.some((l) => l.id === prev) ? prev : rootLinkId,
    );
    setSensorLinkDraft((prev) =>
      manifest.links.some((l) => l.id === prev) ? prev : rootLinkId,
    );
    setSelectedLinkId((prev) =>
      prev && manifest.links.some((l) => l.id === prev) ? prev : rootLinkId,
    );
  }, [manifest.machine_id, manifest.links, rootLinkId]);

  // Sync selectedLink style & valid reparent targets
  const reparentCandidates = useMemo(() => {
    if (!selectedLink || selectedLink.id === rootLinkId) return [];
    const forbidden = getDescendantLinkIds(selectedLink.id, manifest.joints);
    return manifest.links.filter((l) => !forbidden.has(l.id));
  }, [selectedLink, rootLinkId, manifest.joints, manifest.links]);

  useEffect(() => {
    if (!selectedLink) return;
    setLinkColorHex(selectedLink.geometry?.color_hex ?? "#94a3b8");
    setLinkVisGroup(selectedLink.visibility_group ?? "ACTUATOR");
    setLinkDefaultVis(selectedLink.default_visibility ?? "SOLID");
    const parentJoint = manifest.joints.find((j) => j.child === selectedLink.id);
    if (parentJoint?.parent) {
      setReparentTargetId(parentJoint.parent);
    } else if (reparentCandidates[0]) {
      setReparentTargetId(reparentCandidates[0].id);
    }
  }, [selectedLink, manifest.joints, reparentCandidates]);

  // Sync selectedJoint kinematics & origin drafts
  useEffect(() => {
    if (!selectedJoint) return;
    setPivotDraftXyz(selectedJoint.origin_xyz ?? [0, 0, 0]);
    setPivotDraftRpy(selectedJoint.origin_rpy ?? [0, 0, 0]);
    setJointTypeDraft(selectedJoint.type);
    setJointAxisDraft(selectedJoint.axis ?? [0, 0, 1]);
    setJointSignDraft(selectedJoint.sign === -1 ? -1 : 1);
    setJointMinLimit(
      selectedJoint.limits ? String(selectedJoint.limits[0]) : "-100",
    );
    setJointMaxLimit(
      selectedJoint.limits ? String(selectedJoint.limits[1]) : "100",
    );
    setJointHomeDraft(String(selectedJoint.home ?? 0));
    setJointContinuousDraft(Boolean(selectedJoint.continuous));
    setJointAxisNameDraft(currentJointAxisName);
    setJointMimicTarget(selectedJoint.mimic?.joint ?? "");
    setJointMimicMult(String(selectedJoint.mimic?.multiplier ?? 1));
    setJointMimicOffset(String(selectedJoint.mimic?.offset ?? 0));
    setJointPneumaticDraft(Boolean(selectedJoint.pneumatic_2pos));
  }, [selectedJoint, currentJointAxisName]);

  // Sync Mount drafts from manifest
  useEffect(() => {
    const toolM = manifest.mounts?.[toolMountKey];
    setToolParentDraft(toolM?.parent_link ?? rootLinkId ?? "");
    setToolXyzDraft(toolM?.origin_xyz ?? [0, 0, 0]);

    const wpM = manifest.mounts?.workpiece;
    setWpParentDraft(wpM?.parent_link ?? rootLinkId ?? "");
    setWpXyzDraft(wpM?.origin_xyz ?? [0, 0, 0]);
  }, [manifest.mounts, toolMountKey, rootLinkId]);

  const executeAssemblyOp = useCallback(
    async (
      body: AssemblyOpRequestDTO,
      okMessage: string,
      focusJointId?: string | null,
    ): Promise<boolean> => {
      setBusyAction(body.op);
      setStatusNotice(null);
      try {
        const opWithAxes =
          (body.op === "update_joint" ||
            body.op === "reparent_link" ||
            body.op === "remove_link") &&
          simState?.axes
            ? { reference_axes: simState.axes, ...body }
            : body;
        const res = await fetch(
          `/api/machines/${encodeURIComponent(manifest.machine_id)}/assembly/op`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ persist: persistToDisk, ...opWithAxes }),
          },
        );
        if (!res.ok) {
          const detail = await extractHttpErrorDetail(res);
          setStatusNotice({ kind: "error", text: `${body.op} failed: ${detail}` });
          return false;
        }
        const data = (await res.json()) as ManifestMutationResponseDTO;
        onManifestSaved(data, focusJointId);
        setStatusNotice({ kind: "ok", text: okMessage });
        return true;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setStatusNotice({ kind: "error", text: `${body.op} error: ${msg}` });
        return false;
      } finally {
        setBusyAction(null);
      }
    },
    [manifest.machine_id, persistToDisk, onManifestSaved, simState?.axes],
  );

  // Consume 3D surface picks for joint pivot or mount TCP
  useEffect(() => {
    if (!pendingSurfacePick) return;
    if (pendingSurfacePick.seq <= lastProcessedPickSeqRef.current) return;
    lastProcessedPickSeqRef.current = pendingSurfacePick.seq;

    const { mode, hit } = pendingSurfacePick;
    if (mode === "pick_joint_pivot") {
      if (!selectedJoint) {
        setStatusNotice({
          kind: "error",
          text: "Select a joint before picking a 3D pivot point.",
        });
        return;
      }
      const parentMat = selectedJoint.parent
        ? simState?.link_matrices?.[selectedJoint.parent]
        : undefined;
      const local = worldPointToParentLocalOrigin(
        Array.isArray(parentMat) && parentMat.length === 16 ? parentMat : undefined,
        hit.pointWorld,
        selectedJoint.origin_rpy ?? [0, 0, 0],
      );
      const nextXyz = roundVec3(local.originXyz, 3);
      const nextRpy = roundVec3(local.originRpy, 2);
      setPivotDraftXyz(nextXyz);
      setPivotDraftRpy(nextRpy);
      void executeAssemblyOp(
        {
          op: "update_joint",
          joint_id: selectedJoint.id,
          patch: { origin_xyz: nextXyz, origin_rpy: nextRpy },
          keep_world_pose: keepWorldPose,
        },
        `${keepWorldPose ? "Pivot-Only snapped" : "Moved"} '${selectedJoint.id}' to surface pick on '${hit.bodyId}' [${nextXyz.join(", ")}] mm.`,
        selectedJoint.id,
      );
    } else if (mode === "pick_tool_mount" || mode === "pick_workpiece_mount") {
      const mountName = mode === "pick_tool_mount" ? toolMountKey : "workpiece";
      const fallbackParent =
        (mode === "pick_tool_mount" ? toolParentDraft : wpParentDraft) ||
        rootLinkId ||
        manifest.links[0]?.id ||
        "";
      const existingMount: MountSpecDTO | undefined = manifest.mounts?.[mountName];
      const resolved = resolveMountOriginFromWorldPick(
        manifest.links,
        simState?.link_matrices,
        hit.bodyId,
        fallbackParent,
        hit.pointWorld,
        existingMount?.origin_rpy ?? [0, 0, 0],
      );
      const roundedXyz = roundVec3(resolved.originXyz, 3);
      const roundedRpy = roundVec3(resolved.originRpy, 2);
      void executeAssemblyOp(
        {
          op: "set_mount",
          mount_name: mountName,
          parent_link: resolved.parentLink,
          origin_xyz: roundedXyz,
          origin_rpy: roundedRpy,
        },
        `Set mount '${mountName}' on '${resolved.parentLink}' @ [${roundedXyz.join(", ")}] mm.`,
      );
    }
  }, [
    pendingSurfacePick,
    selectedJoint,
    simState?.link_matrices,
    keepWorldPose,
    executeAssemblyOp,
    toolMountKey,
    toolParentDraft,
    wpParentDraft,
    rootLinkId,
    manifest.links,
    manifest.mounts,
  ]);

  // Consume Pivot-Only Gizmo drag commit (onMouseUp)
  useEffect(() => {
    if (!pendingPivotCommit) return;
    if (pendingPivotCommit.seq <= lastProcessedCommitSeqRef.current) return;
    lastProcessedCommitSeqRef.current = pendingPivotCommit.seq;

    const { jointId, originXyz, originRpy } = pendingPivotCommit;
    setPivotDraftXyz(originXyz);
    setPivotDraftRpy(originRpy);
    void executeAssemblyOp(
      {
        op: "update_joint",
        joint_id: jointId,
        patch: { origin_xyz: originXyz, origin_rpy: originRpy },
        keep_world_pose: true,
      },
      `Pivot-Only updated '${jointId}' (CAD world pose preserved).`,
      jointId,
    );
  }, [pendingPivotCommit, executeAssemblyOp]);

  const originXyz: Vec3 = keepWorldPose
    ? pivotDraftXyz
    : (selectedJoint?.origin_xyz ?? [0, 0, 0]);
  const originRpy: Vec3 = keepWorldPose
    ? pivotDraftRpy
    : (selectedJoint?.origin_rpy ?? [0, 0, 0]);

  const handleOriginInputChange = (
    group: "xyz" | "rpy",
    index: 0 | 1 | 2,
    raw: string,
  ) => {
    setDraftValue(raw);
    if (!selectedJoint) return;
    const parsed = parseFloat(raw);
    if (!Number.isFinite(parsed)) return;

    const nextXyz: Vec3 = [originXyz[0], originXyz[1], originXyz[2]];
    const nextRpy: Vec3 = [originRpy[0], originRpy[1], originRpy[2]];
    if (group === "xyz") {
      nextXyz[index] = parsed;
    } else {
      nextRpy[index] = parsed;
    }

    if (keepWorldPose) {
      setPivotDraftXyz(nextXyz);
      setPivotDraftRpy(nextRpy);
    } else {
      onJointOriginChange(selectedJoint.id, nextXyz, nextRpy);
    }
  };

  // --- Handlers: Create/Clone & .msim Package I/O ---

  const handleCreateMachine = async () => {
    const safeId = sanitizeIdentifier(newMachineId || newMachineDisplayName, "custom_machine");
    const displayName = newMachineDisplayName.trim() || safeId;
    const reqBody: CreateMachineRequestDTO = {
      machine_id: safeId,
      display_name: displayName,
      machine_category: newMachineCategory,
      world_up: newMachineWorldUp,
      clone_from_id: cloneFromId || null,
      persist: createPersist,
    };

    setBusyAction("create_machine");
    setStatusNotice(null);
    try {
      const res = await fetch("/api/machines/create", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(reqBody),
      });
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({ kind: "error", text: `Create failed: ${detail}` });
        return;
      }
      const data = (await res.json()) as ManifestMutationResponseDTO;
      if (createPersist) {
        setPersistToDisk(true);
      }
      onUrdfImported(data);
      setShowCreateDrawer(false);
      setStatusNotice({
        kind: "ok",
        text: `Created machine '${data.machine_id}' (${data.manifest.links.length} links).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `Create error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  const handleExportMsim = async () => {
    setBusyAction("export_msim");
    setStatusNotice(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(manifest.machine_id)}/export-package`,
      );
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({ kind: "error", text: `Export .msim failed: ${detail}` });
        return;
      }
      const blob = await res.blob();
      triggerBlobDownload(
        blob,
        "application/octet-stream",
        `${manifest.machine_id}.msim`,
      );
      setStatusNotice({
        kind: "ok",
        text: `Exported ${manifest.machine_id}.msim (${(blob.size / 1024).toFixed(1)} KB).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `Export .msim error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  const handleMsimFileSelected = async (
    event: React.ChangeEvent<HTMLInputElement>,
  ) => {
    const file = event.target.files?.[0];
    event.target.value = "";
    if (!file) return;

    setBusyAction("import_msim");
    setStatusNotice(null);
    try {
      const qs = new URLSearchParams();
      qs.set("persist", String(persistToDisk));
      const trimmedId = importMachineId.trim();
      if (trimmedId.length > 0) {
        qs.set("machine_id_override", sanitizeIdentifier(trimmedId, trimmedId));
      }
      const res = await fetch(`/api/machines/import-package?${qs.toString()}`, {
        method: "POST",
        headers: { "Content-Type": "application/octet-stream" },
        body: file,
      });
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({ kind: "error", text: `Import .msim failed: ${detail}` });
        return;
      }
      const data = (await res.json()) as ManifestMutationResponseDTO;
      onUrdfImported(data);
      setImportMachineId("");
      setStatusNotice({
        kind: "ok",
        text: `Imported .msim '${data.machine_id}' (${data.manifest.links.length} links, ${data.manifest.joints.length} joints).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `Import .msim error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  // --- Handlers: Multi-file CAD Upload ---

  const uploadCadFiles = async (files: FileList | File[]) => {
    const fileArray = Array.from(files);
    if (fileArray.length === 0) return;

    setBusyAction("upload_cad");
    setStatusNotice(null);
    let latestResponse: CadAssetImportResponseDTO | null = null;
    let uploadedCount = 0;

    try {
      for (const file of fileArray) {
        const url = buildCadUploadUrl(manifest.machine_id, {
          filename: file.name,
          parentLinkId: cadParentLinkId || rootLinkId || undefined,
          jointType: cadJointType,
          axisName: cadAxisName.trim() || undefined,
          sourceUnit: cadSourceUnit,
          colorHex: cadColorHex,
          visibilityGroup: cadVisibilityGroup,
          persist: persistToDisk,
        });
        const res = await fetch(url, {
          method: "POST",
          headers: { "Content-Type": "application/octet-stream" },
          body: file,
        });
        if (!res.ok) {
          const detail = await extractHttpErrorDetail(res);
          setStatusNotice({
            kind: "error",
            text: `CAD upload '${file.name}' failed: ${detail}`,
          });
          return;
        }
        const data = (await res.json()) as CadAssetImportResponseDTO;
        latestResponse = data;
        uploadedCount += 1;
        setLastImportedCad(data);
        setSelectedLinkId(data.link_id);
        onManifestSaved(
          {
            machine_id: data.machine_id,
            persisted: data.persisted,
            manifest: data.manifest,
          },
          data.joint_id,
        );
      }

      if (latestResponse) {
        const ext = latestResponse.bounds.bbox_extents_mm;
        const warnSuffix = latestResponse.watertight_warning
          ? ` [Warning: ${latestResponse.watertight_warning}]`
          : "";
        setStatusNotice({
          kind: "ok",
          text:
            (uploadedCount === 1
              ? `Imported '${latestResponse.link_id}' (${ext[0].toFixed(1)}×${ext[1].toFixed(1)}×${ext[2].toFixed(1)} mm, ${latestResponse.detected_unit}).`
              : `Imported ${uploadedCount} CAD parts (last: '${latestResponse.link_id}').`) +
            warnSuffix,
        });
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `CAD upload error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  // --- Handlers: Snap Pivot to Child Link Bounds ---

  const selectedChildLink = useMemo(() => {
    if (!selectedJoint?.child) return null;
    return manifest.links.find((l) => l.id === selectedJoint.child) ?? null;
  }, [manifest.links, selectedJoint]);

  const selectedChildBounds = useMemo(
    () => inferLinkCadBounds(selectedChildLink ?? undefined),
    [selectedChildLink],
  );

  const handleSnapPivot = async (mode: SnapTargetMode) => {
    if (!selectedJoint || !selectedChildLink || !selectedChildBounds) return;
    const childMat = simState?.link_matrices?.[selectedChildLink.id];
    const parentMat = selectedJoint.parent
      ? simState?.link_matrices?.[selectedJoint.parent]
      : undefined;
    if (!Array.isArray(childMat) || childMat.length !== 16) {
      setStatusNotice({
        kind: "error",
        text: "Awaiting live FK matrices before snapping pivot.",
      });
      return;
    }

    const targetWorld = computeSnapTargetWorldPoint(
      childMat,
      selectedChildBounds,
      mode,
    );
    const local = worldPointToParentLocalOrigin(
      Array.isArray(parentMat) && parentMat.length === 16 ? parentMat : undefined,
      targetWorld,
      originRpy,
    );
    const nextXyz = roundVec3(local.originXyz, 3);
    const nextRpy = roundVec3(local.originRpy, 2);
    setPivotDraftXyz(nextXyz);
    setPivotDraftRpy(nextRpy);

    await executeAssemblyOp(
      {
        op: "update_joint",
        joint_id: selectedJoint.id,
        patch: { origin_xyz: nextXyz, origin_rpy: nextRpy },
        keep_world_pose: keepWorldPose,
      },
      `Snapped '${selectedJoint.id}' pivot to ${mode} [${nextXyz.join(", ")}] mm (${keepWorldPose ? "Pivot-Only" : "Move Part"}).`,
      selectedJoint.id,
    );
  };

  // --- Handlers: Joint Properties & Pneumatic Preset ---

  const buildJointUpdatePatch = (
    overrides?: Partial<{
      type: JointType;
      limits: [number, number] | null;
      home: number;
      continuous: boolean;
      pneumatic_2pos: boolean;
    }>,
  ) => {
    const jType = overrides?.type ?? jointTypeDraft;
    const isContinuous = overrides?.continuous ?? jointContinuousDraft;
    const minLim = parseFiniteOr(jointMinLimit, -100);
    const maxLim = parseFiniteOr(jointMaxLimit, 100);
    const lo = Math.min(minLim, maxLim);
    const hi = Math.max(minLim, maxLim);
    const homeVal = parseFiniteOr(jointHomeDraft, 0);

    const patch: Record<string, unknown> = {
      type: jType,
      origin_xyz: originXyz,
      origin_rpy: originRpy,
      sign: jointSignDraft,
      continuous: isContinuous,
      home: overrides?.home ?? homeVal,
      pneumatic_2pos: overrides?.pneumatic_2pos ?? jointPneumaticDraft,
      limits:
        overrides?.limits !== undefined
          ? overrides.limits
          : jType === "fixed" || isContinuous
            ? null
            : [lo, hi],
    };

    if (jType === "prismatic" || jType === "revolute") {
      const mag = Math.hypot(
        jointAxisDraft[0],
        jointAxisDraft[1],
        jointAxisDraft[2],
      );
      patch.axis = mag > 1e-9 ? jointAxisDraft : [0, 0, 1];
    }

    if (jointMimicTarget.trim().length > 0) {
      patch.mimic = {
        joint: jointMimicTarget.trim(),
        multiplier: parseFiniteOr(jointMimicMult, 1),
        offset: parseFiniteOr(jointMimicOffset, 0),
      };
    } else {
      patch.mimic = null;
    }

    return patch;
  };

  const handleApplyJointProperties = async () => {
    if (!selectedJoint) return;
    const patch = buildJointUpdatePatch();
    const axisTrim = jointAxisNameDraft.trim();
    await executeAssemblyOp(
      {
        op: "update_joint",
        joint_id: selectedJoint.id,
        patch,
        axis_name: axisTrim.length > 0 ? axisTrim : null,
        keep_world_pose: keepWorldPose,
      },
      `Updated joint '${selectedJoint.id}' (${jointTypeDraft}).`,
      selectedJoint.id,
    );
  };

  const handleApplyPneumaticPreset = async () => {
    if (!selectedJoint) return;
    setJointTypeDraft("prismatic");
    setJointContinuousDraft(false);
    setJointMinLimit("0");
    setJointMaxLimit("50");
    setJointHomeDraft("0");
    setJointPneumaticDraft(true);
    const patch = buildJointUpdatePatch({
      type: "prismatic",
      continuous: false,
      limits: [0, 50],
      home: 0,
      pneumatic_2pos: true,
    });
    const axisTrim = jointAxisNameDraft.trim();
    await executeAssemblyOp(
      {
        op: "update_joint",
        joint_id: selectedJoint.id,
        patch,
        axis_name: axisTrim.length > 0 ? axisTrim : null,
        keep_world_pose: keepWorldPose,
      },
      `Configured '${selectedJoint.id}' as Pneumatic 2-Pos [0, 50] mm.`,
      selectedJoint.id,
    );
  };

  // --- Handlers: Add Primitive, Link Style, Reparent, Remove ---

  const handleAddPrimitiveLink = async () => {
    const safeId = sanitizeIdentifier(primLinkId, "primitive_link");
    const parentId = primParentId || rootLinkId || manifest.links[0]?.id;
    if (!parentId) return;

    const geometry: Record<string, unknown> =
      primKind === "box"
        ? {
            type: "box",
            size: [
              Math.max(1, primSize[0]),
              Math.max(1, primSize[1]),
              Math.max(1, primSize[2]),
            ],
            color_hex: primColorHex,
          }
        : {
            type: "cylinder",
            radius: Math.max(0.5, primRadius),
            length: Math.max(1, primLength),
            color_hex: primColorHex,
          };

    const jointId = `J_${safeId}`;
    const jointSpec: Record<string, unknown> = {
      id: jointId,
      type: primJointType,
      parent: parentId,
      child: safeId,
      origin_xyz: [0, 0, 0],
      origin_rpy: [0, 0, 0],
    };
    if (primJointType === "prismatic") {
      jointSpec.axis = [0, 0, 1];
      jointSpec.limits = [-100, 100];
    } else if (primJointType === "revolute") {
      jointSpec.axis = [0, 0, 1];
      jointSpec.limits = [-180, 180];
    }

    const ok = await executeAssemblyOp(
      {
        op: "add_primitive_link",
        link_id: safeId,
        geometry,
        visibility_group: "ACTUATOR",
        default_visibility: "SOLID",
        parent_link_id: parentId,
        joint: jointSpec,
      },
      `Added primitive link '${safeId}' via '${jointId}'.`,
      jointId,
    );
    if (ok) {
      setShowPrimitiveDrawer(false);
      setSelectedLinkId(safeId);
    }
  };

  // --- Handlers: M4 Manifest & URDF I/O ---

  const handleSaveManifest = async () => {
    setBusyAction("save");
    setStatusNotice(null);
    try {
      const payload = {
        manifest: stripRuntimeManifestMeta(manifest),
        persist: persistToDisk,
      };
      const res = await fetch(
        `/api/machines/${encodeURIComponent(manifest.machine_id)}/manifest`,
        {
          method: "PUT",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        },
      );
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({ kind: "error", text: `Save failed: ${detail}` });
        return;
      }
      const data = (await res.json()) as ManifestMutationResponseDTO;
      onManifestSaved(data);
      setStatusNotice({
        kind: "ok",
        text: data.persisted
          ? `Manifest '${data.machine_id}' saved & persisted to disk.`
          : `Manifest '${data.machine_id}' applied in memory (not persisted).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `Save error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  const handleDownloadJson = () => {
    const clean = stripRuntimeManifestMeta(manifest);
    triggerBlobDownload(
      JSON.stringify(clean, null, 2) + "\n",
      "application/json",
      "machine.json",
    );
    setStatusNotice({
      kind: "ok",
      text: `Downloaded machine.json (${manifest.machine_id}).`,
    });
  };

  const handleExportUrdf = async () => {
    setBusyAction("export_urdf");
    setStatusNotice(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(manifest.machine_id)}/urdf`,
      );
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({
          kind: "error",
          text: `URDF export failed: ${detail}`,
        });
        return;
      }
      const xml = await res.text();
      triggerBlobDownload(
        xml,
        "application/xml",
        `${manifest.machine_id}.urdf`,
      );
      setStatusNotice({
        kind: "ok",
        text: `Exported ${manifest.machine_id}.urdf (${xml.length} bytes).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `URDF export error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  const handleUrdfFileSelected = async (
    event: React.ChangeEvent<HTMLInputElement>,
  ) => {
    const file = event.target.files?.[0];
    event.target.value = "";
    if (!file) return;

    setBusyAction("import_urdf");
    setStatusNotice(null);
    try {
      const urdfXml = await file.text();
      const trimmedId = importMachineId.trim();
      const body: {
        urdf_xml: string;
        machine_id?: string;
        persist: boolean;
      } = {
        urdf_xml: urdfXml,
        persist: persistToDisk,
      };
      if (trimmedId.length > 0) {
        body.machine_id = trimmedId;
      }

      const res = await fetch("/api/machines/import-urdf", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(body),
      });
      if (!res.ok) {
        const detail = await extractHttpErrorDetail(res);
        setStatusNotice({
          kind: "error",
          text: `URDF import failed: ${detail}`,
        });
        return;
      }
      const data = (await res.json()) as ManifestMutationResponseDTO;
      onUrdfImported(data);
      setImportMachineId("");
      setStatusNotice({
        kind: "ok",
        text: `Imported URDF '${data.machine_id}' (${data.manifest.links.length} links, ${data.manifest.joints.length} joints).`,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setStatusNotice({ kind: "error", text: `URDF import error: ${msg}` });
    } finally {
      setBusyAction(null);
    }
  };

  const measurement = useMemo(() => {
    if (!measureP1 || !measureP2) return null;
    return computeDistanceMeasurement3D(measureP1, measureP2);
  }, [measureP1, measureP2]);

  const renderNumberInput = (
    group: "xyz" | "rpy",
    index: 0 | 1 | 2,
    label: string,
    value: number,
    unit: string,
    step: number,
  ) => {
    const fieldKey = `${group}-${index}`;
    const isEditing = editingField === fieldKey;
    const displayVal = isEditing
      ? draftValue
      : formatNum(value, group === "xyz" ? 3 : 2);

    return (
      <label
        key={fieldKey}
        style={{
          display: "flex",
          flexDirection: "column",
          gap: 2,
          fontSize: 10,
          color: "#94a3b8",
        }}
      >
        <span>
          {label} ({unit})
        </span>
        <input
          type="number"
          step={step}
          value={displayVal}
          onFocus={() => {
            setEditingField(fieldKey);
            setDraftValue(formatNum(value, group === "xyz" ? 3 : 2));
          }}
          onBlur={() => {
            setEditingField(null);
          }}
          onChange={(e) => handleOriginInputChange(group, index, e.target.value)}
          style={INPUT_STYLE}
        />
      </label>
    );
  };

  const selectedLinkBounds = useMemo(
    () => inferLinkCadBounds(selectedLink ?? undefined),
    [selectedLink],
  );

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 10 }}>
      {/* Header */}
      <div
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 6,
        }}
      >
        <span style={LABEL_HEADER_STYLE}>CAM CAD Machine Builder</span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            padding: "2px 6px",
            borderRadius: 4,
            background: "rgba(56, 189, 248, 0.14)",
            border: "1px solid #0284c7",
            color: "#7dd3fc",
          }}
        >
          {manifest.links.length}L · {manifest.joints.length}J
        </span>
      </div>

      {/* 1. Top Bar: New / Clone Machine, .msim Export/Import & Persist Toggle */}
      <div style={CARD_STYLE}>
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1.2fr 1fr 1fr",
            gap: 5,
          }}
        >
          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => setShowCreateDrawer((v) => !v)}
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border: showCreateDrawer
                ? "1px solid #38bdf8"
                : "1px solid #0284c7",
              background: showCreateDrawer
                ? "#0284c7"
                : "rgba(2, 132, 199, 0.18)",
              color: "#e0f2fe",
              fontSize: 10.5,
              fontWeight: 700,
              cursor: "pointer",
            }}
          >
            + New / Clone
          </button>
          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => void handleExportMsim()}
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border: "1px solid #38bdf8",
              background: "rgba(14, 165, 233, 0.14)",
              color: "#7dd3fc",
              fontSize: 10.5,
              fontWeight: 600,
              cursor: busyAction !== null ? "wait" : "pointer",
            }}
          >
            Export .msim
          </button>
          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => msimFileInputRef.current?.click()}
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border: "1px solid #10b981",
              background: "rgba(16, 185, 129, 0.14)",
              color: "#6ee7b7",
              fontSize: 10.5,
              fontWeight: 600,
              cursor: busyAction !== null ? "wait" : "pointer",
            }}
          >
            Import .msim
          </button>
          <input
            ref={msimFileInputRef}
            type="file"
            accept=".msim,.zip"
            onChange={(e) => void handleMsimFileSelected(e)}
            style={{ display: "none" }}
          />
        </div>

        {/* Inline New / Clone Machine Drawer */}
        {showCreateDrawer && (
          <div
            style={{
              padding: 8,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              display: "flex",
              flexDirection: "column",
              gap: 6,
            }}
          >
            <div style={{ fontSize: 10.5, fontWeight: 700, color: "#7dd3fc" }}>
              Create Blank or Clone Machine
            </div>
            <input
              type="text"
              value={newMachineDisplayName}
              placeholder="Display Name"
              onChange={(e) => {
                setNewMachineDisplayName(e.target.value);
                setNewMachineId(sanitizeIdentifier(e.target.value, "custom_machine"));
              }}
              style={INPUT_STYLE}
            />
            <input
              type="text"
              value={newMachineId}
              placeholder="machine_id (e.g. my_custom_grinder)"
              onChange={(e) => setNewMachineId(e.target.value)}
              style={INPUT_STYLE}
            />
            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1fr 86px",
                gap: 5,
              }}
            >
              <select
                value={newMachineCategory}
                onChange={(e) =>
                  setNewMachineCategory(e.target.value as MachineCategory)
                }
                style={INPUT_STYLE}
              >
                {MACHINE_CATEGORIES.map((cat) => (
                  <option key={cat} value={cat}>
                    {cat}
                  </option>
                ))}
              </select>
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr",
                  gap: 3,
                }}
              >
                {(["+Z", "+Y"] as const).map((up) => (
                  <button
                    key={up}
                    type="button"
                    onClick={() => setNewMachineWorldUp(up)}
                    style={{
                      padding: "4px 4px",
                      borderRadius: 5,
                      border:
                        newMachineWorldUp === up
                          ? "1px solid #38bdf8"
                          : "1px solid #334155",
                      background:
                        newMachineWorldUp === up ? "#0284c7" : "#1e293b",
                      color: "#f8fafc",
                      fontSize: 10.5,
                      fontWeight: 700,
                      cursor: "pointer",
                    }}
                  >
                    {up}
                  </button>
                ))}
              </div>
            </div>
            <select
              value={cloneFromId}
              onChange={(e) => setCloneFromId(e.target.value)}
              style={INPUT_STYLE}
            >
              <option value="">(Blank starter base_link)</option>
              {machines.map((m) => (
                <option key={m.machine_id} value={m.machine_id}>
                  Clone: {m.machine_id}
                </option>
              ))}
            </select>
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                gap: 6,
              }}
            >
              <label
                style={{
                  display: "inline-flex",
                  alignItems: "center",
                  gap: 5,
                  fontSize: 10.5,
                  color: "#cbd5e1",
                  cursor: "pointer",
                }}
              >
                <input
                  type="checkbox"
                  checked={createPersist}
                  onChange={(e) => setCreatePersist(e.target.checked)}
                />
                Persist to disk
              </label>
              <button
                type="button"
                disabled={busyAction !== null}
                onClick={() => void handleCreateMachine()}
                style={{
                  padding: "5px 10px",
                  borderRadius: 5,
                  border: "none",
                  background: "#0284c7",
                  color: "#ffffff",
                  fontSize: 11,
                  fontWeight: 700,
                  cursor: "pointer",
                }}
              >
                Create Machine
              </button>
            </div>
          </div>
        )}

        {/* Persist to Disk Global Builder Toggle */}
        <label
          style={{
            display: "flex",
            alignItems: "center",
            justifyContent: "space-between",
            gap: 8,
            padding: "5px 8px",
            borderRadius: 6,
            background: persistToDisk
              ? "rgba(245, 158, 11, 0.16)"
              : "#0f172a",
            border: `1px solid ${persistToDisk ? "#f59e0b" : "#334155"}`,
            fontSize: 10.5,
            color: persistToDisk ? "#fde68a" : "#cbd5e1",
            cursor: "pointer",
          }}
        >
          <span style={{ display: "inline-flex", alignItems: "center", gap: 6 }}>
            <input
              type="checkbox"
              checked={persistToDisk}
              onChange={(e) => setPersistToDisk(e.target.checked)}
            />
            Persist Builder Ops to Disk
          </span>
          <span style={{ fontSize: 9.5, color: "#94a3b8" }}>
            {persistToDisk ? "WRITES DISK" : "MEMORY ONLY"}
          </span>
        </label>
      </div>

      {statusNotice && (
        <div
          style={{
            padding: "6px 8px",
            borderRadius: 6,
            fontSize: 10.5,
            background:
              statusNotice.kind === "ok"
                ? "rgba(6, 78, 59, 0.65)"
                : "rgba(127, 29, 29, 0.65)",
            border: `1px solid ${statusNotice.kind === "ok" ? "#10b981" : "#ef4444"}`,
            color: statusNotice.kind === "ok" ? "#d1fae5" : "#fecaca",
            wordBreak: "break-word",
          }}
        >
          {statusNotice.text}
        </div>
      )}

      {/* 2. CAD Part Uploader (STL / STEP / STP / GLB / OBJ / PLY) */}
      <div style={CARD_STYLE}>
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
          }}
        >
          <span style={LABEL_HEADER_STYLE}>
            CAD Part Uploader (STL/STEP/GLB)
          </span>
          {busyAction === "upload_cad" && (
            <span style={{ fontSize: 10, color: "#38bdf8", fontWeight: 700 }}>
              Importing...
            </span>
          )}
        </div>

        <div
          onDragOver={(e) => {
            e.preventDefault();
            setCadDragActive(true);
          }}
          onDragLeave={() => setCadDragActive(false)}
          onDrop={(e) => {
            e.preventDefault();
            setCadDragActive(false);
            if (e.dataTransfer.files?.length) {
              void uploadCadFiles(e.dataTransfer.files);
            }
          }}
          onClick={() => cadFileInputRef.current?.click()}
          style={{
            padding: "10px 8px",
            borderRadius: 6,
            border: `1.5px dashed ${cadDragActive ? "#38bdf8" : "#475569"}`,
            background: cadDragActive
              ? "rgba(2, 132, 199, 0.2)"
              : "#0f172a",
            textAlign: "center",
            cursor: busyAction !== null ? "wait" : "pointer",
            fontSize: 11,
            color: "#cbd5e1",
          }}
        >
          Drop `.stl .step .stp .glb .obj .ply` or click to browse
          <input
            ref={cadFileInputRef}
            type="file"
            multiple
            accept=".stl,.step,.stp,.glb,.gltf,.obj,.ply"
            onChange={(e) => {
              if (e.target.files?.length) {
                void uploadCadFiles(e.target.files);
              }
              e.target.value = "";
            }}
            style={{ display: "none" }}
          />
        </div>

        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 5,
          }}
        >
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Unit
            <select
              value={cadSourceUnit}
              onChange={(e) =>
                setCadSourceUnit(e.target.value as CadSourceUnit)
              }
              style={{ ...INPUT_STYLE, marginTop: 2 }}
            >
              {CAD_SOURCE_UNITS.map((u) => (
                <option key={u} value={u}>
                  {u}
                </option>
              ))}
            </select>
          </label>
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Parent Link
            <select
              value={cadParentLinkId}
              onChange={(e) => setCadParentLinkId(e.target.value)}
              style={{ ...INPUT_STYLE, marginTop: 2 }}
            >
              {manifest.links.map((l) => (
                <option key={l.id} value={l.id}>
                  {l.id}
                </option>
              ))}
            </select>
          </label>
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Joint Type
            <select
              value={cadJointType}
              onChange={(e) =>
                setCadJointType(
                  e.target.value as "fixed" | "prismatic" | "revolute",
                )
              }
              style={{ ...INPUT_STYLE, marginTop: 2 }}
            >
              <option value="fixed">fixed</option>
              <option value="prismatic">prismatic</option>
              <option value="revolute">revolute</option>
            </select>
          </label>
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Axis Name (opt)
            <input
              type="text"
              value={cadAxisName}
              placeholder="e.g. X, Z, C"
              onChange={(e) => setCadAxisName(e.target.value)}
              style={{ ...INPUT_STYLE, marginTop: 2 }}
            />
          </label>
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Visibility Group
            <select
              value={cadVisibilityGroup}
              onChange={(e) =>
                setCadVisibilityGroup(e.target.value as VisibilityGroup)
              }
              style={{ ...INPUT_STYLE, marginTop: 2 }}
            >
              {VISIBILITY_GROUPS.map((vg) => (
                <option key={vg} value={vg}>
                  {vg}
                </option>
              ))}
            </select>
          </label>
          <label style={{ fontSize: 10, color: "#94a3b8" }}>
            Color
            <div style={{ display: "flex", gap: 4, marginTop: 2 }}>
              <input
                type="color"
                value={cadColorHex}
                onChange={(e) => setCadColorHex(e.target.value)}
                style={{
                  width: 34,
                  height: 26,
                  padding: 0,
                  border: "1px solid #334155",
                  borderRadius: 4,
                  background: "#0f172a",
                }}
              />
              <input
                type="text"
                value={cadColorHex}
                onChange={(e) => setCadColorHex(e.target.value)}
                style={INPUT_STYLE}
              />
            </div>
          </label>
        </div>

        {lastImportedCad && (
          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              fontSize: 10.5,
              display: "flex",
              flexDirection: "column",
              gap: 3,
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
              }}
            >
              <strong style={{ color: "#7dd3fc" }}>
                {lastImportedCad.link_id}
              </strong>
              <span
                style={{
                  fontSize: 9.5,
                  fontWeight: 700,
                  padding: "1px 5px",
                  borderRadius: 4,
                  background: lastImportedCad.bounds.is_watertight
                    ? "rgba(16, 185, 129, 0.2)"
                    : "rgba(245, 158, 11, 0.2)",
                  color: lastImportedCad.bounds.is_watertight
                    ? "#4ade80"
                    : "#fbbf24",
                }}
              >
                {lastImportedCad.bounds.is_watertight
                  ? "WATERTIGHT"
                  : "OPEN MESH"}
              </span>
            </div>
            <div
              style={{
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                color: "#e2e8f0",
              }}
            >
              BBox:{" "}
              {lastImportedCad.bounds.bbox_extents_mm[0].toFixed(1)} ×{" "}
              {lastImportedCad.bounds.bbox_extents_mm[1].toFixed(1)} ×{" "}
              {lastImportedCad.bounds.bbox_extents_mm[2].toFixed(1)} mm
            </div>
            <div style={{ color: "#94a3b8", fontSize: 10 }}>
              {lastImportedCad.bounds.face_count.toLocaleString()} tris · unit:{" "}
              {lastImportedCad.detected_unit} (×
              {lastImportedCad.applied_scale_to_mm})
            </div>
          </div>
        )}
      </div>

      {/* 3. Assembly Tree + Add Primitive + Link Actions */}
      <div style={CARD_STYLE}>
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
          }}
        >
          <span style={LABEL_HEADER_STYLE}>Assembly Tree</span>
          <button
            type="button"
            onClick={() => setShowPrimitiveDrawer((v) => !v)}
            style={{
              padding: "3px 7px",
              borderRadius: 4,
              border: "1px solid #475569",
              background: showPrimitiveDrawer ? "#0284c7" : "#0f172a",
              color: "#e2e8f0",
              fontSize: 10,
              fontWeight: 600,
              cursor: "pointer",
            }}
          >
            + Add Box/Cyl
          </button>
        </div>

        {showPrimitiveDrawer && (
          <div
            style={{
              padding: 8,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              display: "flex",
              flexDirection: "column",
              gap: 6,
            }}
          >
            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1fr 1fr",
                gap: 5,
              }}
            >
              <input
                type="text"
                value={primLinkId}
                placeholder="link_id"
                onChange={(e) => setPrimLinkId(e.target.value)}
                style={INPUT_STYLE}
              />
              <select
                value={primKind}
                onChange={(e) =>
                  setPrimKind(e.target.value as "box" | "cylinder")
                }
                style={INPUT_STYLE}
              >
                <option value="box">box (W×D×H)</option>
                <option value="cylinder">cylinder (R, L)</option>
              </select>
              <select
                value={primParentId}
                onChange={(e) => setPrimParentId(e.target.value)}
                style={INPUT_STYLE}
              >
                {manifest.links.map((l) => (
                  <option key={l.id} value={l.id}>
                    parent: {l.id}
                  </option>
                ))}
              </select>
              <select
                value={primJointType}
                onChange={(e) =>
                  setPrimJointType(
                    e.target.value as "fixed" | "prismatic" | "revolute",
                  )
                }
                style={INPUT_STYLE}
              >
                <option value="fixed">fixed</option>
                <option value="prismatic">prismatic</option>
                <option value="revolute">revolute</option>
              </select>
            </div>
            {primKind === "box" ? (
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "repeat(3, 1fr)",
                  gap: 4,
                }}
              >
                {([0, 1, 2] as const).map((idx) => (
                  <input
                    key={idx}
                    type="number"
                    min={1}
                    value={primSize[idx]}
                    onChange={(e) => {
                      const next: Vec3 = [...primSize];
                      next[idx] = parseFiniteOr(e.target.value, primSize[idx]);
                      setPrimSize(next);
                    }}
                    style={INPUT_STYLE}
                  />
                ))}
              </div>
            ) : (
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr",
                  gap: 5,
                }}
              >
                <input
                  type="number"
                  min={0.5}
                  value={primRadius}
                  onChange={(e) =>
                    setPrimRadius(parseFiniteOr(e.target.value, primRadius))
                  }
                  placeholder="Radius (mm)"
                  style={INPUT_STYLE}
                />
                <input
                  type="number"
                  min={1}
                  value={primLength}
                  onChange={(e) =>
                    setPrimLength(parseFiniteOr(e.target.value, primLength))
                  }
                  placeholder="Length (mm)"
                  style={INPUT_STYLE}
                />
              </div>
            )}
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                gap: 6,
              }}
            >
              <input
                type="color"
                value={primColorHex}
                onChange={(e) => setPrimColorHex(e.target.value)}
                style={{
                  width: 34,
                  height: 24,
                  border: "1px solid #334155",
                  borderRadius: 4,
                  background: "#0f172a",
                }}
              />
              <button
                type="button"
                disabled={busyAction !== null}
                onClick={() => void handleAddPrimitiveLink()}
                style={{
                  padding: "5px 10px",
                  borderRadius: 5,
                  border: "none",
                  background: "#0284c7",
                  color: "#ffffff",
                  fontSize: 10.5,
                  fontWeight: 700,
                  cursor: "pointer",
                }}
              >
                Create Primitive
              </button>
            </div>
          </div>
        )}

        <div
          style={{
            maxHeight: 170,
            overflowY: "auto",
            display: "flex",
            flexDirection: "column",
            gap: 3,
            paddingRight: 2,
          }}
        >
          {treeRows.map((row, idx) => {
            if (row.kind === "link" && row.link) {
              const colorHex = row.link.geometry?.color_hex ?? "#64748b";
              const isLinkSel = row.link.id === selectedLink?.id;
              return (
                <button
                  key={`link-${row.link.id}-${idx}`}
                  type="button"
                  onClick={() => setSelectedLinkId(row.link!.id)}
                  style={{
                    display: "flex",
                    alignItems: "center",
                    gap: 6,
                    padding: "4px 7px",
                    marginLeft: row.depth * 10,
                    borderRadius: 5,
                    background: isLinkSel ? "rgba(56, 189, 248, 0.16)" : "#0f172a",
                    border: isLinkSel ? "1px solid #38bdf8" : "1px solid #1e293b",
                    fontSize: 11,
                    color: "#cbd5e1",
                    textAlign: "left",
                    cursor: "pointer",
                  }}
                >
                  <span
                    style={{
                      width: 8,
                      height: 8,
                      borderRadius: 2,
                      background: colorHex,
                      flexShrink: 0,
                      border: "1px solid rgba(255,255,255,0.25)",
                    }}
                  />
                  <span
                    style={{
                      fontSize: 9.5,
                      fontWeight: 700,
                      padding: "1px 4px",
                      borderRadius: 3,
                      background: "#1e293b",
                      color: "#38bdf8",
                    }}
                  >
                    ROOT
                  </span>
                  <strong style={{ color: "#f1f5f9" }}>{row.link.id}</strong>
                  {row.link.geometry?.type && (
                    <span
                      style={{
                        fontSize: 10,
                        color: "#64748b",
                        marginLeft: "auto",
                      }}
                    >
                      {row.link.geometry.type}
                    </span>
                  )}
                </button>
              );
            }

            if (row.kind === "joint" && row.joint) {
              const j = row.joint;
              const isSelected = j.id === selectedJointId;
              const badge =
                JOINT_TYPE_COLORS[j.type] ?? JOINT_TYPE_COLORS.fixed;
              const childColor = row.childLink?.geometry?.color_hex ?? "#94a3b8";

              return (
                <button
                  key={`joint-${j.id}`}
                  type="button"
                  onClick={() => {
                    onSelectJoint(j.id);
                    if (j.child) {
                      setSelectedLinkId(j.child);
                    }
                  }}
                  title={`${j.parent ?? "?"} -> ${j.id} (${j.type}) -> ${j.child ?? "?"}`}
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    alignItems: "stretch",
                    gap: 2,
                    padding: "5px 7px",
                    marginLeft: Math.min(row.depth, 5) * 8,
                    borderRadius: 5,
                    border: isSelected
                      ? "1px solid #38bdf8"
                      : "1px solid #334155",
                    background: isSelected
                      ? "rgba(2, 132, 199, 0.28)"
                      : "#0f172a",
                    color: "#e2e8f0",
                    textAlign: "left",
                    cursor: "pointer",
                  }}
                >
                  <div
                    style={{
                      display: "flex",
                      alignItems: "center",
                      justifyContent: "space-between",
                      gap: 6,
                    }}
                  >
                    <span
                      style={{
                        fontSize: 11,
                        fontWeight: 700,
                        color: isSelected ? "#7dd3fc" : "#f1f5f9",
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      {j.id}
                    </span>
                    <span
                      style={{
                        fontSize: 9.5,
                        fontWeight: 700,
                        padding: "1px 5px",
                        borderRadius: 3,
                        background: badge.bg,
                        color: badge.text,
                      }}
                    >
                      {j.type}
                    </span>
                  </div>
                  <div
                    style={{
                      display: "flex",
                      alignItems: "center",
                      gap: 5,
                      fontSize: 10,
                      color: "#94a3b8",
                    }}
                  >
                    <span>{j.parent ?? "root"}</span>
                    <span style={{ color: "#475569" }}>→</span>
                    <span
                      style={{
                        width: 7,
                        height: 7,
                        borderRadius: 2,
                        background: childColor,
                        display: "inline-block",
                        flexShrink: 0,
                      }}
                    />
                    <span style={{ color: "#cbd5e1" }}>{j.child ?? "?"}</span>
                  </div>
                </button>
              );
            }
            return null;
          })}
        </div>

        {/* Selected Link Inspector (Style, Reparent, Delete) */}
        {selectedLink && (
          <div
            style={{
              padding: 7,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              display: "flex",
              flexDirection: "column",
              gap: 6,
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                fontSize: 10.5,
              }}
            >
              <span>
                Link:{" "}
                <strong style={{ color: "#f8fafc" }}>{selectedLink.id}</strong>
              </span>
              {selectedLinkBounds && (
                <span
                  style={{
                    fontSize: 9.5,
                    color: "#94a3b8",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {selectedLinkBounds.bbox_extents_mm[0].toFixed(0)}×
                  {selectedLinkBounds.bbox_extents_mm[1].toFixed(0)}×
                  {selectedLinkBounds.bbox_extents_mm[2].toFixed(0)} mm
                </span>
              )}
            </div>

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "34px 1fr 1fr",
                gap: 4,
              }}
            >
              <input
                type="color"
                value={linkColorHex}
                onChange={(e) => setLinkColorHex(e.target.value)}
                style={{
                  width: 34,
                  height: 26,
                  padding: 0,
                  border: "1px solid #334155",
                  borderRadius: 4,
                  background: "#0f172a",
                }}
              />
              <select
                value={linkVisGroup}
                onChange={(e) =>
                  setLinkVisGroup(e.target.value as VisibilityGroup)
                }
                style={INPUT_STYLE}
              >
                {VISIBILITY_GROUPS.map((vg) => (
                  <option key={vg} value={vg}>
                    {vg}
                  </option>
                ))}
              </select>
              <select
                value={linkDefaultVis}
                onChange={(e) =>
                  setLinkDefaultVis(e.target.value as ShellVisibilityMode)
                }
                style={INPUT_STYLE}
              >
                {SHELL_VISIBILITY_MODES.map((m) => (
                  <option key={m} value={m}>
                    {m}
                  </option>
                ))}
              </select>
            </div>

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1fr 1fr",
                gap: 5,
              }}
            >
              <button
                type="button"
                disabled={busyAction !== null}
                onClick={() =>
                  void executeAssemblyOp(
                    {
                      op: "update_link",
                      link_id: selectedLink.id,
                      patch: {
                        color_hex: linkColorHex,
                        visibility_group: linkVisGroup,
                        default_visibility: linkDefaultVis,
                      },
                    },
                    `Updated link '${selectedLink.id}' style.`,
                  )
                }
                style={{
                  padding: "5px 6px",
                  borderRadius: 5,
                  border: "1px solid #38bdf8",
                  background: "rgba(14, 165, 233, 0.14)",
                  color: "#7dd3fc",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: "pointer",
                }}
              >
                Apply Link Style
              </button>
              <button
                type="button"
                disabled={
                  busyAction !== null || selectedLink.id === rootLinkId
                }
                title={
                  selectedLink.id === rootLinkId
                    ? "Root link cannot be deleted"
                    : `Remove link '${selectedLink.id}'`
                }
                onClick={() =>
                  void executeAssemblyOp(
                    {
                      op: "remove_link",
                      link_id: selectedLink.id,
                      reparent_children_to_parent: true,
                    },
                    `Removed link '${selectedLink.id}'.`,
                  )
                }
                style={{
                  padding: "5px 6px",
                  borderRadius: 5,
                  border: "1px solid #ef4444",
                  background:
                    selectedLink.id === rootLinkId
                      ? "#1e293b"
                      : "rgba(239, 68, 68, 0.16)",
                  color:
                    selectedLink.id === rootLinkId ? "#64748b" : "#fca5a5",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor:
                    selectedLink.id === rootLinkId ? "not-allowed" : "pointer",
                }}
              >
                Delete Link
              </button>
            </div>

            {selectedLink.id !== rootLinkId && reparentCandidates.length > 0 && (
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr auto",
                  gap: 5,
                }}
              >
                <select
                  value={reparentTargetId}
                  onChange={(e) => setReparentTargetId(e.target.value)}
                  style={INPUT_STYLE}
                >
                  {reparentCandidates.map((c) => (
                    <option key={c.id} value={c.id}>
                      parent: {c.id}
                    </option>
                  ))}
                </select>
                <button
                  type="button"
                  disabled={busyAction !== null || !reparentTargetId}
                  onClick={() =>
                    void executeAssemblyOp(
                      {
                        op: "reparent_link",
                        link_id: selectedLink.id,
                        new_parent_link_id: reparentTargetId,
                        keep_world_pose: true,
                      },
                      `Reparented '${selectedLink.id}' -> '${reparentTargetId}' (pose preserved).`,
                    )
                  }
                  style={{
                    padding: "5px 8px",
                    borderRadius: 5,
                    border: "1px solid #475569",
                    background: "#1e293b",
                    color: "#e2e8f0",
                    fontSize: 10.5,
                    fontWeight: 600,
                    cursor: "pointer",
                  }}
                >
                  Reparent
                </button>
              </div>
            )}
          </div>
        )}
      </div>

      {/* 4. Pivot Alignment, 3D Gizmo & 2-Point 3D Measure Toolbar */}
      <div style={CARD_STYLE}>
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
            gap: 6,
          }}
        >
          <span style={LABEL_HEADER_STYLE}>Pivot Alignment &amp; 3D Measure</span>
          <span
            style={{
              fontSize: 10,
              color: wsConnected ? "#4ade80" : "#f87171",
              fontWeight: 600,
            }}
          >
            {wsConnected ? "LIVE FK SYNC" : "WS OFFLINE"}
          </span>
        </div>

        {/* Prominent Toggle: Move Part vs Pivot-Only (Keep CAD Pose) */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1.25fr",
            gap: 5,
          }}
        >
          <button
            type="button"
            onClick={() => onChangeKeepWorldPose(false)}
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border: !keepWorldPose
                ? "1px solid #38bdf8"
                : "1px solid #334155",
              background: !keepWorldPose ? "#0284c7" : "#0f172a",
              color: !keepWorldPose ? "#ffffff" : "#94a3b8",
              fontSize: 10.5,
              fontWeight: 700,
              cursor: "pointer",
            }}
          >
            Move Part
          </button>
          <button
            type="button"
            onClick={() => onChangeKeepWorldPose(true)}
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border: keepWorldPose
                ? "1px solid #c084fc"
                : "1px solid #334155",
              background: keepWorldPose ? "#7e22ce" : "#0f172a",
              color: keepWorldPose ? "#ffffff" : "#94a3b8",
              fontSize: 10.5,
              fontWeight: 700,
              cursor: "pointer",
            }}
          >
            Pivot-Only (Keep CAD Pose)
          </button>
        </div>

        {/* Translate / Rotate Mode Toggle */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
          {(["translate", "rotate"] as const).map((mode) => {
            const active = gizmoMode === mode;
            return (
              <button
                key={mode}
                type="button"
                onClick={() => onChangeGizmoMode(mode)}
                style={{
                  padding: "5px 8px",
                  borderRadius: 6,
                  border: active ? "1px solid #38bdf8" : "1px solid #334155",
                  background: active ? "#0284c7" : "#0f172a",
                  color: active ? "#ffffff" : "#cbd5e1",
                  fontSize: 11,
                  fontWeight: 600,
                  cursor: "pointer",
                }}
              >
                {mode === "translate" ? "Translate (XYZ)" : "Rotate (RPY)"}
              </button>
            );
          })}
        </div>

        {/* Pick Pivot on 3D & 2-Point 3D Measure */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
          <button
            type="button"
            disabled={!selectedJoint}
            onClick={() =>
              onChangeBuilderPickMode(
                builderPickMode === "pick_joint_pivot"
                  ? "none"
                  : "pick_joint_pivot",
              )
            }
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border:
                builderPickMode === "pick_joint_pivot"
                  ? "1px solid #38bdf8"
                  : "1px solid #0284c7",
              background:
                builderPickMode === "pick_joint_pivot"
                  ? "#0284c7"
                  : "rgba(2, 132, 199, 0.14)",
              color: "#e0f2fe",
              fontSize: 10.5,
              fontWeight: 700,
              cursor: selectedJoint ? "pointer" : "not-allowed",
            }}
          >
            {builderPickMode === "pick_joint_pivot"
              ? "Click 3D Surface..."
              : "Pick Pivot on 3D"}
          </button>

          <button
            type="button"
            onClick={() =>
              onChangeBuilderPickMode(
                builderPickMode === "measure_p1" ||
                  builderPickMode === "measure_p2"
                  ? "none"
                  : "measure_p1",
              )
            }
            style={{
              padding: "6px 6px",
              borderRadius: 6,
              border:
                builderPickMode === "measure_p1" ||
                builderPickMode === "measure_p2"
                  ? "1px solid #facc15"
                  : "1px solid #ca8a04",
              background:
                builderPickMode === "measure_p1" ||
                builderPickMode === "measure_p2"
                  ? "#a16207"
                  : "rgba(250, 204, 21, 0.12)",
              color: "#fef08a",
              fontSize: 10.5,
              fontWeight: 700,
              cursor: "pointer",
            }}
          >
            {builderPickMode === "measure_p1"
              ? "Pick P1 on 3D..."
              : builderPickMode === "measure_p2"
                ? "Pick P2 on 3D..."
                : "Measure 3D"}
          </button>
        </div>

        {/* Quick BBox Snap Buttons */}
        {selectedJoint && selectedChildBounds && (
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 4,
            }}
          >
            {(
              [
                { mode: "centroid", label: "Snap Center" },
                { mode: "bottom_center", label: "Snap Bottom" },
                { mode: "top_center", label: "Snap Top" },
              ] as const
            ).map((btn) => (
              <button
                key={btn.mode}
                type="button"
                disabled={busyAction !== null}
                onClick={() => void handleSnapPivot(btn.mode)}
                style={{
                  padding: "5px 4px",
                  borderRadius: 5,
                  border: "1px solid #475569",
                  background: "#0f172a",
                  color: "#cbd5e1",
                  fontSize: 10,
                  fontWeight: 600,
                  cursor: "pointer",
                }}
              >
                {btn.label}
              </button>
            ))}
          </div>
        )}

        {/* 2-Point 3D Distance Readout */}
        {(measureP1 || measureP2) && (
          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: "rgba(113, 63, 18, 0.35)",
              border: "1px solid #eab308",
              fontSize: 10.5,
              display: "flex",
              flexDirection: "column",
              gap: 3,
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
              }}
            >
              <strong style={{ color: "#fde047" }}>
                3D Ruler{" "}
                {measurement
                  ? `ΔL = ${measurement.distanceMm.toFixed(3)} mm`
                  : "(Pick P2)"}
              </strong>
              <button
                type="button"
                onClick={onClearMeasurement}
                style={{
                  padding: "2px 6px",
                  borderRadius: 4,
                  border: "1px solid #a16207",
                  background: "#0f172a",
                  color: "#fef08a",
                  fontSize: 9.5,
                  cursor: "pointer",
                }}
              >
                Clear
              </button>
            </div>
            {measurement && (
              <div
                style={{
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  color: "#fef9c3",
                  fontSize: 10,
                }}
              >
                ΔXYZ = ({measurement.deltaXyzMm[0].toFixed(2)},{" "}
                {measurement.deltaXyzMm[1].toFixed(2)},{" "}
                {measurement.deltaXyzMm[2].toFixed(2)}) mm
              </div>
            )}
          </div>
        )}

        {selectedJoint ? (
          <>
            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                border: "1px solid #334155",
                fontSize: 11,
                display: "flex",
                flexDirection: "column",
                gap: 2,
              }}
            >
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "center",
                }}
              >
                <strong
                  style={{
                    color: "#38bdf8",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {selectedJoint.id}
                </strong>
                <span style={{ fontSize: 10, color: "#94a3b8" }}>
                  {selectedJoint.type}
                </span>
              </div>
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                {selectedJoint.parent ?? "?"} → {selectedJoint.child ?? "?"}
              </div>
            </div>

            <div>
              <div
                style={{
                  fontSize: 10,
                  fontWeight: 600,
                  color: "#cbd5e1",
                  marginBottom: 4,
                }}
              >
                origin_xyz (parent-local, mm)
              </div>
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "repeat(3, 1fr)",
                  gap: 6,
                }}
              >
                {renderNumberInput("xyz", 0, "X", originXyz[0], "mm", 0.5)}
                {renderNumberInput("xyz", 1, "Y", originXyz[1], "mm", 0.5)}
                {renderNumberInput("xyz", 2, "Z", originXyz[2], "mm", 0.5)}
              </div>
            </div>

            <div>
              <div
                style={{
                  fontSize: 10,
                  fontWeight: 600,
                  color: "#cbd5e1",
                  marginBottom: 4,
                }}
              >
                origin_rpy (fixed Rz·Ry·Rx, deg)
              </div>
              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "repeat(3, 1fr)",
                  gap: 6,
                }}
              >
                {renderNumberInput("rpy", 0, "Roll", originRpy[0], "°", 1)}
                {renderNumberInput("rpy", 1, "Pitch", originRpy[1], "°", 1)}
                {renderNumberInput("rpy", 2, "Yaw", originRpy[2], "°", 1)}
              </div>
            </div>

            {keepWorldPose && (
              <button
                type="button"
                disabled={busyAction !== null}
                onClick={() =>
                  void executeAssemblyOp(
                    {
                      op: "update_joint",
                      joint_id: selectedJoint.id,
                      patch: { origin_xyz: originXyz, origin_rpy: originRpy },
                      keep_world_pose: true,
                    },
                    `Pivot-Only committed for '${selectedJoint.id}' (CAD world pose kept).`,
                    selectedJoint.id,
                  )
                }
                style={{
                  padding: "6px 8px",
                  borderRadius: 6,
                  border: "1px solid #c084fc",
                  background: "#7e22ce",
                  color: "#ffffff",
                  fontSize: 11,
                  fontWeight: 700,
                  cursor: "pointer",
                }}
              >
                Apply Pivot (Keep CAD Pose)
              </button>
            )}
          </>
        ) : (
          <div style={{ fontSize: 11, color: "#64748b", padding: "4px 2px" }}>
            Select a joint in the Assembly Tree above to edit its origin frame
            and attach the 3D Gizmo.
          </div>
        )}
      </div>

      {/* 5. Joint Kinematics Inspector */}
      {selectedJoint && (
        <div style={CARD_STYLE}>
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              gap: 6,
            }}
          >
            <span style={LABEL_HEADER_STYLE}>Joint Inspector</span>
            <button
              type="button"
              disabled={busyAction !== null}
              onClick={() => void handleApplyPneumaticPreset()}
              style={{
                padding: "3px 7px",
                borderRadius: 4,
                border: "1px solid #38bdf8",
                background: jointPneumaticDraft
                  ? "#0284c7"
                  : "rgba(14, 165, 233, 0.14)",
                color: "#e0f2fe",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Pneumatic 2-Pos
            </button>
          </div>

          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1.2fr 1fr",
              gap: 5,
            }}
          >
            <label style={{ fontSize: 10, color: "#94a3b8" }}>
              Joint Type
              <select
                value={jointTypeDraft}
                onChange={(e) => setJointTypeDraft(e.target.value as JointType)}
                style={{ ...INPUT_STYLE, marginTop: 2 }}
              >
                <option value="fixed">fixed</option>
                <option value="prismatic">prismatic</option>
                <option value="revolute">revolute</option>
                <option value="dual_gantry_coupled">dual_gantry_coupled</option>
                <option value="linear_stretch">linear_stretch</option>
              </select>
            </label>
            <label style={{ fontSize: 10, color: "#94a3b8" }}>
              Control Axis Name
              <input
                type="text"
                value={jointAxisNameDraft}
                placeholder="e.g. X, Y, Z, C"
                onChange={(e) => setJointAxisNameDraft(e.target.value)}
                style={{ ...INPUT_STYLE, marginTop: 2 }}
              />
            </label>
          </div>

          {(jointTypeDraft === "prismatic" || jointTypeDraft === "revolute") && (
            <>
              <div>
                <div
                  style={{
                    display: "flex",
                    justifyContent: "space-between",
                    alignItems: "center",
                    fontSize: 10,
                    color: "#94a3b8",
                    marginBottom: 4,
                  }}
                >
                  <span>Axis Direction</span>
                  <button
                    type="button"
                    onClick={() =>
                      setJointSignDraft((s) => (s === 1 ? -1 : 1))
                    }
                    style={{
                      padding: "1px 6px",
                      borderRadius: 4,
                      border: "1px solid #475569",
                      background: "#0f172a",
                      color: jointSignDraft === -1 ? "#fbbf24" : "#7dd3fc",
                      fontSize: 10,
                      fontWeight: 700,
                      cursor: "pointer",
                    }}
                  >
                    sign: {jointSignDraft === 1 ? "+1" : "-1"}
                  </button>
                </div>
                <div
                  style={{
                    display: "grid",
                    gridTemplateColumns: "repeat(6, 1fr)",
                    gap: 3,
                    marginBottom: 5,
                  }}
                >
                  {AXIS_PRESETS.map((preset) => {
                    const active =
                      jointSignDraft === preset.sign &&
                      Math.abs(jointAxisDraft[0] - preset.axis[0]) < 1e-4 &&
                      Math.abs(jointAxisDraft[1] - preset.axis[1]) < 1e-4 &&
                      Math.abs(jointAxisDraft[2] - preset.axis[2]) < 1e-4;
                    return (
                      <button
                        key={preset.label}
                        type="button"
                        onClick={() => {
                          setJointAxisDraft([...preset.axis]);
                          setJointSignDraft(preset.sign);
                        }}
                        style={{
                          padding: "4px 2px",
                          borderRadius: 4,
                          border: active
                            ? "1px solid #38bdf8"
                            : "1px solid #334155",
                          background: active ? "#0284c7" : "#0f172a",
                          color: active ? "#ffffff" : "#cbd5e1",
                          fontSize: 10,
                          fontWeight: 700,
                          cursor: "pointer",
                        }}
                      >
                        {preset.label}
                      </button>
                    );
                  })}
                </div>
                <div
                  style={{
                    display: "grid",
                    gridTemplateColumns: "repeat(3, 1fr)",
                    gap: 4,
                  }}
                >
                  {([0, 1, 2] as const).map((idx) => (
                    <input
                      key={idx}
                      type="number"
                      step={0.1}
                      value={jointAxisDraft[idx]}
                      onChange={(e) => {
                        const next: Vec3 = [...jointAxisDraft];
                        next[idx] = parseFiniteOr(
                          e.target.value,
                          jointAxisDraft[idx],
                        );
                        setJointAxisDraft(next);
                      }}
                      style={INPUT_STYLE}
                    />
                  ))}
                </div>
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr 0.9fr",
                  gap: 5,
                }}
              >
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Min Limit
                  <input
                    type="number"
                    disabled={jointContinuousDraft}
                    value={jointMinLimit}
                    onChange={(e) => setJointMinLimit(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  />
                </label>
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Max Limit
                  <input
                    type="number"
                    disabled={jointContinuousDraft}
                    value={jointMaxLimit}
                    onChange={(e) => setJointMaxLimit(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  />
                </label>
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Home
                  <input
                    type="number"
                    value={jointHomeDraft}
                    onChange={(e) => setJointHomeDraft(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  />
                </label>
              </div>

              <label
                style={{
                  display: "inline-flex",
                  alignItems: "center",
                  gap: 6,
                  fontSize: 10.5,
                  color: "#cbd5e1",
                  cursor: "pointer",
                }}
              >
                <input
                  type="checkbox"
                  checked={jointContinuousDraft}
                  onChange={(e) => setJointContinuousDraft(e.target.checked)}
                />
                Continuous rotation (no limits)
              </label>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1.3fr 0.7fr 0.7fr",
                  gap: 4,
                }}
              >
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Mimic Joint
                  <select
                    value={jointMimicTarget}
                    onChange={(e) => setJointMimicTarget(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  >
                    <option value="">(None)</option>
                    {manifest.joints
                      .filter((j) => j.id !== selectedJoint.id)
                      .map((j) => (
                        <option key={j.id} value={j.id}>
                          {j.id}
                        </option>
                      ))}
                  </select>
                </label>
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Mult
                  <input
                    type="number"
                    step={0.1}
                    disabled={!jointMimicTarget}
                    value={jointMimicMult}
                    onChange={(e) => setJointMimicMult(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  />
                </label>
                <label style={{ fontSize: 10, color: "#94a3b8" }}>
                  Offset
                  <input
                    type="number"
                    step={0.5}
                    disabled={!jointMimicTarget}
                    value={jointMimicOffset}
                    onChange={(e) => setJointMimicOffset(e.target.value)}
                    style={{ ...INPUT_STYLE, marginTop: 2 }}
                  />
                </label>
              </div>
            </>
          )}

          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => void handleApplyJointProperties()}
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              border: "none",
              background: "#0284c7",
              color: "#ffffff",
              fontSize: 11,
              fontWeight: 700,
              cursor: "pointer",
            }}
          >
            Apply Joint Properties
          </button>
        </div>
      )}

      {/* 6. Semantic Mounts (Tool TCP & Workpiece Datum) + Virtual Sensors */}
      <div style={CARD_STYLE}>
        <span style={LABEL_HEADER_STYLE}>
          Mounts (Tool TCP &amp; Workpiece Datum)
        </span>

        {/* Tool TCP Mount */}
        <div
          style={{
            padding: 7,
            borderRadius: 6,
            background: "#0f172a",
            border: "1px solid #334155",
            display: "flex",
            flexDirection: "column",
            gap: 5,
          }}
        >
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
            }}
          >
            <span style={{ fontSize: 10.5, fontWeight: 700, color: "#fb923c" }}>
              Tool TCP ({toolMountKey})
            </span>
            <button
              type="button"
              onClick={() =>
                onChangeBuilderPickMode(
                  builderPickMode === "pick_tool_mount"
                    ? "none"
                    : "pick_tool_mount",
                )
              }
              style={{
                padding: "3px 7px",
                borderRadius: 4,
                border:
                  builderPickMode === "pick_tool_mount"
                    ? "1px solid #fb923c"
                    : "1px solid #9a3412",
                background:
                  builderPickMode === "pick_tool_mount"
                    ? "#ea580c"
                    : "rgba(251, 146, 60, 0.14)",
                color: "#fed7aa",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              {builderPickMode === "pick_tool_mount"
                ? "Click 3D..."
                : "Pick on 3D"}
            </button>
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr auto",
              gap: 4,
            }}
          >
            <select
              value={toolParentDraft}
              onChange={(e) => setToolParentDraft(e.target.value)}
              style={INPUT_STYLE}
            >
              {manifest.links.map((l) => (
                <option key={l.id} value={l.id}>
                  {l.id}
                </option>
              ))}
            </select>
            <button
              type="button"
              disabled={busyAction !== null || !toolParentDraft}
              onClick={() =>
                void executeAssemblyOp(
                  {
                    op: "set_mount",
                    mount_name: toolMountKey,
                    parent_link: toolParentDraft,
                    origin_xyz: toolXyzDraft,
                    origin_rpy:
                      manifest.mounts?.[toolMountKey]?.origin_rpy ?? [0, 0, 0],
                  },
                  `Updated '${toolMountKey}' mount on '${toolParentDraft}'.`,
                )
              }
              style={{
                padding: "4px 9px",
                borderRadius: 4,
                border: "1px solid #fb923c",
                background: "rgba(251, 146, 60, 0.18)",
                color: "#ffedd5",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Set
            </button>
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 4,
            }}
          >
            {([0, 1, 2] as const).map((idx) => (
              <input
                key={idx}
                type="number"
                step={0.5}
                value={toolXyzDraft[idx]}
                onChange={(e) => {
                  const next: Vec3 = [...toolXyzDraft];
                  next[idx] = parseFiniteOr(e.target.value, toolXyzDraft[idx]);
                  setToolXyzDraft(next);
                }}
                style={INPUT_STYLE}
              />
            ))}
          </div>
        </div>

        {/* Workpiece Datum Mount */}
        <div
          style={{
            padding: 7,
            borderRadius: 6,
            background: "#0f172a",
            border: "1px solid #334155",
            display: "flex",
            flexDirection: "column",
            gap: 5,
          }}
        >
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
            }}
          >
            <span style={{ fontSize: 10.5, fontWeight: 700, color: "#4ade80" }}>
              Workpiece Datum (workpiece)
            </span>
            <button
              type="button"
              onClick={() =>
                onChangeBuilderPickMode(
                  builderPickMode === "pick_workpiece_mount"
                    ? "none"
                    : "pick_workpiece_mount",
                )
              }
              style={{
                padding: "3px 7px",
                borderRadius: 4,
                border:
                  builderPickMode === "pick_workpiece_mount"
                    ? "1px solid #22c55e"
                    : "1px solid #166534",
                background:
                  builderPickMode === "pick_workpiece_mount"
                    ? "#16a34a"
                    : "rgba(34, 197, 94, 0.14)",
                color: "#bbf7d0",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              {builderPickMode === "pick_workpiece_mount"
                ? "Click 3D..."
                : "Pick on 3D"}
            </button>
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr auto",
              gap: 4,
            }}
          >
            <select
              value={wpParentDraft}
              onChange={(e) => setWpParentDraft(e.target.value)}
              style={INPUT_STYLE}
            >
              {manifest.links.map((l) => (
                <option key={l.id} value={l.id}>
                  {l.id}
                </option>
              ))}
            </select>
            <button
              type="button"
              disabled={busyAction !== null || !wpParentDraft}
              onClick={() =>
                void executeAssemblyOp(
                  {
                    op: "set_mount",
                    mount_name: "workpiece",
                    parent_link: wpParentDraft,
                    origin_xyz: wpXyzDraft,
                    origin_rpy:
                      manifest.mounts?.workpiece?.origin_rpy ?? [0, 0, 0],
                  },
                  `Updated 'workpiece' mount on '${wpParentDraft}'.`,
                )
              }
              style={{
                padding: "4px 9px",
                borderRadius: 4,
                border: "1px solid #22c55e",
                background: "rgba(34, 197, 94, 0.18)",
                color: "#dcfce7",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Set
            </button>
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 4,
            }}
          >
            {([0, 1, 2] as const).map((idx) => (
              <input
                key={idx}
                type="number"
                step={0.5}
                value={wpXyzDraft[idx]}
                onChange={(e) => {
                  const next: Vec3 = [...wpXyzDraft];
                  next[idx] = parseFiniteOr(e.target.value, wpXyzDraft[idx]);
                  setWpXyzDraft(next);
                }}
                style={INPUT_STYLE}
              />
            ))}
          </div>
        </div>

        {/* Virtual Sensors Compact List & Upsert */}
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
            marginTop: 2,
          }}
        >
          <span style={{ fontSize: 10, color: "#94a3b8", fontWeight: 600 }}>
            Virtual Sensors ({manifest.virtual_sensors?.length ?? 0})
          </span>
          <button
            type="button"
            onClick={() => setShowSensorDrawer((v) => !v)}
            style={{
              padding: "2px 7px",
              borderRadius: 4,
              border: "1px solid #475569",
              background: "#0f172a",
              color: "#cbd5e1",
              fontSize: 10,
              cursor: "pointer",
            }}
          >
            + Sensor
          </button>
        </div>

        {(manifest.virtual_sensors ?? []).map((s: VirtualSensorSpecDTO) => (
          <div
            key={s.id}
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              padding: "4px 6px",
              borderRadius: 4,
              background: "#0f172a",
              border: "1px solid #334155",
              fontSize: 10,
              color: "#cbd5e1",
            }}
          >
            <span>
              <strong>{s.id}</strong> ({s.type} · {s.plc_input})
            </span>
            <button
              type="button"
              disabled={busyAction !== null}
              onClick={() =>
                void executeAssemblyOp(
                  { op: "remove_sensor", sensor_id: s.id },
                  `Removed sensor '${s.id}'.`,
                )
              }
              style={{
                padding: "1px 6px",
                borderRadius: 3,
                border: "1px solid #ef4444",
                background: "transparent",
                color: "#fca5a5",
                fontSize: 9.5,
                cursor: "pointer",
              }}
            >
              ×
            </button>
          </div>
        ))}

        {showSensorDrawer && (
          <div
            style={{
              padding: 6,
              borderRadius: 5,
              background: "#0f172a",
              border: "1px solid #334155",
              display: "grid",
              gridTemplateColumns: "1fr 1fr",
              gap: 4,
            }}
          >
            <input
              type="text"
              value={sensorIdDraft}
              placeholder="sensor_id"
              onChange={(e) => setSensorIdDraft(e.target.value)}
              style={INPUT_STYLE}
            />
            <select
              value={sensorTypeDraft}
              onChange={(e) => setSensorTypeDraft(e.target.value as SensorType)}
              style={INPUT_STYLE}
            >
              {SENSOR_TYPES.map((st) => (
                <option key={st} value={st}>
                  {st}
                </option>
              ))}
            </select>
            <select
              value={sensorLinkDraft}
              onChange={(e) => setSensorLinkDraft(e.target.value)}
              style={INPUT_STYLE}
            >
              {manifest.links.map((l) => (
                <option key={l.id} value={l.id}>
                  {l.id}
                </option>
              ))}
            </select>
            <input
              type="text"
              value={sensorPlcInputDraft}
              placeholder="plc_input (IN20)"
              onChange={(e) => setSensorPlcInputDraft(e.target.value)}
              style={INPUT_STYLE}
            />
            <input
              type="text"
              value={sensorTargetGroupDraft}
              placeholder="target_group"
              onChange={(e) => setSensorTargetGroupDraft(e.target.value)}
              style={INPUT_STYLE}
            />
            <button
              type="button"
              disabled={busyAction !== null}
              onClick={() => {
                const sid = sanitizeIdentifier(sensorIdDraft, "sensor_1");
                void executeAssemblyOp(
                  {
                    op: "upsert_sensor",
                    sensor: {
                      id: sid,
                      type: sensorTypeDraft,
                      sensor_link: sensorLinkDraft,
                      target_group: sensorTargetGroupDraft || "WORKPIECE",
                      plc_input: sensorPlcInputDraft || "IN20",
                    },
                  },
                  `Saved virtual sensor '${sid}'.`,
                ).then((ok) => {
                  if (ok) setShowSensorDrawer(false);
                });
              }}
              style={{
                padding: "4px 6px",
                borderRadius: 4,
                border: "none",
                background: "#0284c7",
                color: "#ffffff",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Save Sensor
            </button>
          </div>
        )}
      </div>

      {/* 7. Manifest & URDF I/O Actions (M4 preserved) */}
      <div style={CARD_STYLE}>
        <div style={LABEL_HEADER_STYLE}>Manifest &amp; URDF I/O</div>

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 6 }}>
          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => void handleSaveManifest()}
            style={{
              padding: "7px 8px",
              borderRadius: 6,
              border: "none",
              background: busyAction === "save" ? "#0369a1" : "#0284c7",
              color: "#ffffff",
              fontSize: 11,
              fontWeight: 600,
              cursor: busyAction !== null ? "wait" : "pointer",
            }}
          >
            {busyAction === "save" ? "Saving..." : "Apply / Save Manifest"}
          </button>

          <button
            type="button"
            disabled={busyAction !== null}
            onClick={handleDownloadJson}
            style={{
              padding: "7px 8px",
              borderRadius: 6,
              border: "1px solid #475569",
              background: "#0f172a",
              color: "#e2e8f0",
              fontSize: 11,
              fontWeight: 600,
              cursor: busyAction !== null ? "not-allowed" : "pointer",
            }}
          >
            Download machine.json
          </button>
        </div>

        <label
          style={{
            display: "flex",
            flexDirection: "column",
            gap: 3,
            fontSize: 10,
            color: "#94a3b8",
          }}
        >
          <span>Import Machine ID (optional override for URDF / .msim)</span>
          <input
            type="text"
            value={importMachineId}
            placeholder="auto from URDF / .msim"
            onChange={(e) => setImportMachineId(e.target.value)}
            style={INPUT_STYLE}
          />
        </label>

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 6 }}>
          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => void handleExportUrdf()}
            style={{
              padding: "7px 8px",
              borderRadius: 6,
              border: "1px solid #0ea5e9",
              background: "rgba(14, 165, 233, 0.14)",
              color: "#7dd3fc",
              fontSize: 11,
              fontWeight: 600,
              cursor: busyAction !== null ? "wait" : "pointer",
            }}
          >
            {busyAction === "export_urdf"
              ? "Exporting..."
              : "Export URDF (.urdf)"}
          </button>

          <button
            type="button"
            disabled={busyAction !== null}
            onClick={() => urdfFileInputRef.current?.click()}
            style={{
              padding: "7px 8px",
              borderRadius: 6,
              border: "1px solid #10b981",
              background: "rgba(16, 185, 129, 0.14)",
              color: "#6ee7b7",
              fontSize: 11,
              fontWeight: 600,
              cursor: busyAction !== null ? "wait" : "pointer",
            }}
          >
            {busyAction === "import_urdf"
              ? "Importing..."
              : "Import URDF (.urdf)"}
          </button>
        </div>

        <input
          ref={urdfFileInputRef}
          type="file"
          accept=".urdf,.xml"
          onChange={(e) => void handleUrdfFileSelected(e)}
          style={{ display: "none" }}
        />
      </div>
    </section>
  );
};
