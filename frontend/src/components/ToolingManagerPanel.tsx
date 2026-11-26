import React, { useCallback, useEffect, useMemo, useState } from "react";
import type {
  MachineCategory,
  MachineToolingDTO,
  SimStateFrame,
  ToolDefinitionDTO,
  ToolKind,
  UpdateToolingRequestDTO,
  UpdateToolingResponseDTO,
} from "../types/sim.ts";
import { TOOL_KINDS } from "../types/sim.ts";
import { isM6MachineCategory } from "../utils/m6ProcessHelpers.ts";

export interface ToolingManagerPanelProps {
  machineId: string;
  machineCategory?: MachineCategory;
  simState: SimStateFrame | null;
  onToolingUpdated: (response: UpdateToolingResponseDTO) => void;
}

const TOOL_KIND_LABELS: Record<ToolKind, string> = {
  grinding_wheel_1a1: "1A1 Wheel",
  cup_wheel_12v9: "12V9 Cup Wheel",
  flaring_cup_11v9: "11V9 Flaring Cup",
  flat_endmill: "Flat EndMill",
  ball_endmill: "Ball EndMill",
  pointed_chamfer: "Chamfer",
  disk_cutter: "Disk Cutter",
  drill: "Drill",
};

const DEFAULT_POCKETS = ["T1", "T2", "T3", "T4"] as const;

const INPUT_STYLE: React.CSSProperties = {
  width: "100%",
  boxSizing: "border-box",
  padding: "4px 6px",
  borderRadius: 5,
  border: "1px solid #334155",
  background: "#0f172a",
  color: "#f1f5f9",
  fontSize: 11,
  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
};

async function extractApiError(res: Response): Promise<string> {
  try {
    const text = await res.text();
    if (!text) return `HTTP ${res.status}`;
    try {
      const parsed = JSON.parse(text) as { detail?: unknown };
      if (typeof parsed.detail === "string") return parsed.detail;
      if (parsed.detail !== undefined) return JSON.stringify(parsed.detail);
    } catch {
      // plain text fallback
    }
    return text.slice(0, 260);
  } catch {
    return `HTTP ${res.status}`;
  }
}

function parsePositiveNum(raw: string, fallback: number): number {
  const n = parseFloat(raw);
  return Number.isFinite(n) && n > 0 ? n : fallback;
}

function sortPocketIds(pockets: Record<string, string> | undefined): string[] {
  const keys = new Set<string>(DEFAULT_POCKETS);
  if (pockets) {
    for (const k of Object.keys(pockets)) {
      keys.add(k);
    }
  }
  return Array.from(keys).sort((a, b) => {
    const na = /^T(\d+)$/i.exec(a);
    const nb = /^T(\d+)$/i.exec(b);
    if (na && nb) {
      return parseInt(na[1], 10) - parseInt(nb[1], 10);
    }
    return a.localeCompare(b);
  });
}

function cleanPocketsMap(draft: Record<string, string>): Record<string, string> {
  const out: Record<string, string> = {};
  for (const [pocket, toolId] of Object.entries(draft)) {
    const trimmed = toolId.trim();
    if (trimmed.length > 0) {
      out[pocket] = trimmed;
    }
  }
  return out;
}

export const ToolingManagerPanel: React.FC<ToolingManagerPanelProps> = ({
  machineId,
  machineCategory,
  simState,
  onToolingUpdated,
}) => {
  const defaultExpanded =
    machineCategory !== "pressbrake" && !isM6MachineCategory(machineCategory);
  const [expanded, setExpanded] = useState<boolean>(defaultExpanded);

  const [tools, setTools] = useState<ToolDefinitionDTO[]>([]);
  const [tooling, setTooling] = useState<MachineToolingDTO | null>(null);
  const [draftPockets, setDraftPockets] = useState<Record<string, string>>({});
  const [loading, setLoading] = useState<boolean>(false);
  const [busy, setBusy] = useState<boolean>(false);
  const [errorText, setErrorText] = useState<string | null>(null);
  const [statusMessage, setStatusMessage] = useState<string | null>(null);

  // "+ New Custom Tool" mini-form state
  const [showNewToolForm, setShowNewToolForm] = useState<boolean>(false);
  const [newToolId, setNewToolId] = useState<string>("custom_wheel_1");
  const [newToolName, setNewToolName] = useState<string>("Custom 1A1 Wheel");
  const [newToolKind, setNewToolKind] = useState<ToolKind>("grinding_wheel_1a1");
  const [newDiameterMm, setNewDiameterMm] = useState<string>("125");
  const [newLengthMm, setNewLengthMm] = useState<string>("20");
  const [newFluteOrRimMm, setNewFluteOrRimMm] = useState<string>("12");
  const [newShankDiamMm, setNewShankDiamMm] = useState<string>("10");
  const [newBoreDiamMm, setNewBoreDiamMm] = useState<string>("20");
  const [newTipAngleDeg, setNewTipAngleDeg] = useState<string>("180");
  const [newColorHex, setNewColorHex] = useState<string>("#38bdf8");

  const loadToolSetAndMachineTooling = useCallback(
    async (signal?: AbortSignal) => {
      setLoading(true);
      setErrorText(null);
      try {
        const [toolsRes, toolingRes] = await Promise.all([
          fetch("/api/tools", { signal }),
          fetch(`/api/machines/${encodeURIComponent(machineId)}/tooling`, {
            signal,
          }),
        ]);

        if (toolsRes.ok) {
          const toolList = (await toolsRes.json()) as ToolDefinitionDTO[];
          if (Array.isArray(toolList)) {
            setTools(toolList);
          }
        }

        if (toolingRes.ok) {
          const machineTooling = (await toolingRes.json()) as MachineToolingDTO;
          setTooling(machineTooling);
          setDraftPockets(machineTooling.pockets ?? {});
        } else {
          setTooling(null);
          setDraftPockets({});
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === "AbortError") return;
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`Failed to load tooling: ${msg}`);
      } finally {
        setLoading(false);
      }
    },
    [machineId],
  );

  useEffect(() => {
    setExpanded(defaultExpanded);
    setStatusMessage(null);
    const controller = new AbortController();
    void loadToolSetAndMachineTooling(controller.signal);
    return () => controller.abort();
  }, [loadToolSetAndMachineTooling, defaultExpanded]);

  const effectiveActivePocket =
    simState?.active_pocket ?? tooling?.active_pocket ?? null;
  const effectiveActiveToolId =
    simState?.active_tool_id ??
    (effectiveActivePocket
      ? (tooling?.pockets?.[effectiveActivePocket] ?? null)
      : null);

  const activeToolDef = useMemo(
    () => tools.find((t) => t.tool_id === effectiveActiveToolId) ?? null,
    [tools, effectiveActiveToolId],
  );

  const pocketIds = useMemo(
    () => sortPocketIds(draftPockets),
    [draftPockets],
  );

  const hasUnsavedPocketChanges = useMemo(() => {
    const saved = tooling?.pockets ?? {};
    const cleanDraft = cleanPocketsMap(draftPockets);
    const allKeys = new Set([
      ...Object.keys(saved),
      ...Object.keys(cleanDraft),
    ]);
    for (const k of allKeys) {
      if ((saved[k] ?? "") !== (cleanDraft[k] ?? "")) {
        return true;
      }
    }
    return false;
  }, [draftPockets, tooling?.pockets]);

  const submitToolingUpdate = useCallback(
    async (nextActivePocket: string | null | undefined, pocketsOverride?: Record<string, string>) => {
      setBusy(true);
      setErrorText(null);
      setStatusMessage(null);
      try {
        const cleaned = cleanPocketsMap(pocketsOverride ?? draftPockets);
        const body: UpdateToolingRequestDTO = {
          pockets: cleaned,
          active_pocket: nextActivePocket ?? null,
          target_tool_link_id: tooling?.target_tool_link_id ?? null,
        };
        const res = await fetch(
          `/api/machines/${encodeURIComponent(machineId)}/tooling`,
          {
            method: "PUT",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(body),
          },
        );
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Tooling swap failed (${res.status}): ${detail}`);
          return;
        }
        const data = (await res.json()) as UpdateToolingResponseDTO;
        setTooling(data.tooling);
        setDraftPockets(data.tooling.pockets ?? {});
        onToolingUpdated(data);
        const mountedId = data.tooling.active_pocket
          ? data.tooling.pockets?.[data.tooling.active_pocket]
          : null;
        setStatusMessage(
          data.tooling.active_pocket && mountedId
            ? `Mounted ${data.tooling.active_pocket} → ${mountedId}`
            : "Saved machine pocket assignments.",
        );
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`Tooling update error: ${msg}`);
      } finally {
        setBusy(false);
      }
    },
    [draftPockets, machineId, onToolingUpdated, tooling?.target_tool_link_id],
  );

  const handleCreateCustomTool = async (e: React.FormEvent) => {
    e.preventDefault();
    const cleanedId = newToolId.trim();
    const cleanedName = newToolName.trim();
    if (!cleanedId || !cleanedName) {
      setErrorText("Tool ID and Name are required.");
      return;
    }

    setBusy(true);
    setErrorText(null);
    setStatusMessage(null);
    try {
      const diameterMm = parsePositiveNum(newDiameterMm, 50);
      const lengthMm = parsePositiveNum(newLengthMm, 20);
      const fluteOrRimMm = parsePositiveNum(
        newFluteOrRimMm,
        Math.min(12, lengthMm),
      );
      const shankMm = parsePositiveNum(
        newShankDiamMm,
        Math.min(10, diameterMm),
      );
      const boreMm = parsePositiveNum(
        newBoreDiamMm,
        Math.min(20, diameterMm * 0.5),
      );
      const tipAngleDeg = parsePositiveNum(newTipAngleDeg, 180);

      const payload: ToolDefinitionDTO = {
        tool_id: cleanedId,
        name: cleanedName,
        kind: newToolKind,
        diameter_mm: diameterMm,
        length_mm: lengthMm,
        flute_or_rim_length_mm: fluteOrRimMm,
        shank_diameter_mm: shankMm,
        bore_or_hub_diameter_mm: boreMm,
        tip_angle_deg: tipAngleDeg,
        color_hex: newColorHex || "#38bdf8",
      };

      const res = await fetch("/api/tools", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Create tool failed (${res.status}): ${detail}`);
        return;
      }

      const listRes = await fetch("/api/tools");
      if (listRes.ok) {
        const refreshed = (await listRes.json()) as ToolDefinitionDTO[];
        if (Array.isArray(refreshed)) {
          setTools(refreshed);
        }
      } else {
        setTools((prev) => {
          const exists = prev.some((t) => t.tool_id === payload.tool_id);
          return exists
            ? prev.map((t) => (t.tool_id === payload.tool_id ? payload : t))
            : [...prev, payload];
        });
      }

      setShowNewToolForm(false);
      setStatusMessage(`Saved tool '${cleanedId}' to ToolSet.`);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Create tool error: ${msg}`);
    } finally {
      setBusy(false);
    }
  };

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Collapsible Header + Active Pocket / Tool Badge */}
      <button
        type="button"
        onClick={() => setExpanded((prev) => !prev)}
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 6,
          width: "100%",
          padding: 0,
          background: "transparent",
          border: "none",
          cursor: "pointer",
          textAlign: "left",
        }}
      >
        <span
          style={{
            fontSize: 11,
            fontWeight: 600,
            textTransform: "uppercase",
            letterSpacing: "0.05em",
            color: "#94a3b8",
          }}
        >
          {expanded ? "▼" : "▶"} ToolSet &amp; Tooling
        </span>
        <span
          title={
            activeToolDef
              ? `${activeToolDef.name} (${TOOL_KIND_LABELS[activeToolDef.kind] ?? activeToolDef.kind})`
              : effectiveActiveToolId ?? "No active tool"
          }
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            padding: "2px 6px",
            borderRadius: 4,
            background: effectiveActivePocket
              ? "rgba(14, 165, 233, 0.18)"
              : "#1e293b",
            border: `1px solid ${effectiveActivePocket ? "#0ea5e9" : "#334155"}`,
            color: effectiveActivePocket ? "#7dd3fc" : "#94a3b8",
            maxWidth: 165,
            overflow: "hidden",
            textOverflow: "ellipsis",
            whiteSpace: "nowrap",
          }}
        >
          {effectiveActivePocket
            ? `${effectiveActivePocket}: ${effectiveActiveToolId ?? "Empty"}`
            : "NO TOOL"}
        </span>
      </button>

      {expanded && (
        <div
          style={{
            padding: 10,
            background: "#1e293b",
            border: "1px solid #334155",
            borderRadius: 8,
            display: "flex",
            flexDirection: "column",
            gap: 8,
          }}
        >
          {/* Active Tool Summary Bar */}
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              gap: 6,
              padding: "6px 8px",
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              fontSize: 10.5,
            }}
          >
            <div style={{ display: "flex", flexDirection: "column", gap: 1 }}>
              <span style={{ color: "#94a3b8", fontSize: 9.5 }}>
                Active Spindle Tool
                {tooling?.target_tool_link_id
                  ? ` (${tooling.target_tool_link_id})`
                  : ""}
              </span>
              <strong
                style={{
                  color: "#f1f5f9",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {effectiveActivePocket
                  ? `${effectiveActivePocket} · ${activeToolDef?.name ?? effectiveActiveToolId ?? "—"}`
                  : "Unmounted"}
              </strong>
            </div>
            {activeToolDef && (
              <span
                style={{
                  fontSize: 10,
                  padding: "2px 6px",
                  borderRadius: 4,
                  background: "#1e293b",
                  border: "1px solid #475569",
                  color: "#38bdf8",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                Ø{activeToolDef.diameter_mm}mm
              </span>
            )}
          </div>

          {/* Machine Pocket Table (T1..T4+) */}
          <div style={{ display: "flex", flexDirection: "column", gap: 5 }}>
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                fontSize: 10,
                color: "#94a3b8",
              }}
            >
              <span>Machine Pockets</span>
              {loading && <span>Syncing...</span>}
            </div>

            {pocketIds.map((pocketId) => {
              const assignedToolId = draftPockets[pocketId] ?? "";
              const isMounted = effectiveActivePocket === pocketId;
              return (
                <div
                  key={pocketId}
                  style={{
                    display: "grid",
                    gridTemplateColumns: "34px 1fr auto",
                    alignItems: "center",
                    gap: 5,
                    padding: "4px 6px",
                    borderRadius: 5,
                    background: isMounted
                      ? "rgba(2, 132, 199, 0.14)"
                      : "#0f172a",
                    border: `1px solid ${isMounted ? "#0284c7" : "#334155"}`,
                  }}
                >
                  <span
                    style={{
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                      fontSize: 11,
                      fontWeight: 700,
                      color: isMounted ? "#38bdf8" : "#cbd5e1",
                    }}
                  >
                    {pocketId}
                  </span>

                  <select
                    aria-label={`Tool for pocket ${pocketId}`}
                    value={assignedToolId}
                    disabled={busy}
                    onChange={(e) => {
                      const val = e.target.value;
                      setDraftPockets((prev) => ({
                        ...prev,
                        [pocketId]: val,
                      }));
                    }}
                    style={{
                      width: "100%",
                      minWidth: 0,
                      padding: "4px 5px",
                      borderRadius: 4,
                      border: "1px solid #334155",
                      background: "#1e293b",
                      color: "#f1f5f9",
                      fontSize: 10.5,
                    }}
                  >
                    <option value="">(Unassigned)</option>
                    {tools.map((tool) => (
                      <option key={tool.tool_id} value={tool.tool_id}>
                        {tool.name} ({TOOL_KIND_LABELS[tool.kind] ?? tool.kind}{" "}
                        · Ø{tool.diameter_mm}mm)
                      </option>
                    ))}
                  </select>

                  <button
                    type="button"
                    disabled={busy || !assignedToolId}
                    onClick={() =>
                      void submitToolingUpdate(pocketId, draftPockets)
                    }
                    title={
                      assignedToolId
                        ? `Mount ${pocketId} (${assignedToolId}) as active tool`
                        : `Assign a tool to ${pocketId} first`
                    }
                    style={{
                      padding: "4px 7px",
                      borderRadius: 4,
                      border: isMounted
                        ? "1px solid #10b981"
                        : "1px solid #38bdf8",
                      background: !assignedToolId
                        ? "#1e293b"
                        : isMounted
                          ? "#059669"
                          : "#0284c7",
                      color: !assignedToolId ? "#64748b" : "#ffffff",
                      fontSize: 10,
                      fontWeight: 700,
                      cursor:
                        busy || !assignedToolId ? "not-allowed" : "pointer",
                      whiteSpace: "nowrap",
                    }}
                  >
                    Mount Active
                  </button>
                </div>
              );
            })}
          </div>

          {/* Save Pocket Map / + New Custom Tool Action Row */}
          <div style={{ display: "flex", gap: 6 }}>
            {hasUnsavedPocketChanges && (
              <button
                type="button"
                disabled={busy}
                onClick={() =>
                  void submitToolingUpdate(
                    tooling?.active_pocket ?? effectiveActivePocket,
                    draftPockets,
                  )
                }
                style={{
                  flex: 1,
                  padding: "5px 8px",
                  borderRadius: 5,
                  border: "1px solid #10b981",
                  background: "rgba(6, 78, 59, 0.55)",
                  color: "#6ee7b7",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: busy ? "wait" : "pointer",
                }}
              >
                Save Pocket Map
              </button>
            )}
            <button
              type="button"
              disabled={busy}
              onClick={() => setShowNewToolForm((prev) => !prev)}
              style={{
                flex: 1,
                padding: "5px 8px",
                borderRadius: 5,
                border: "1px solid #475569",
                background: showNewToolForm ? "#334155" : "#0f172a",
                color: "#e2e8f0",
                fontSize: 10.5,
                fontWeight: 600,
                cursor: busy ? "wait" : "pointer",
              }}
            >
              {showNewToolForm ? "Close Custom Tool" : "+ New Custom Tool"}
            </button>
          </div>

          {/* + New Custom Tool Mini-Form */}
          {showNewToolForm && (
            <form
              onSubmit={(e) => void handleCreateCustomTool(e)}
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
                  gap: 6,
                }}
              >
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 10,
                    color: "#94a3b8",
                  }}
                >
                  <span>Tool ID</span>
                  <input
                    type="text"
                    required
                    value={newToolId}
                    onChange={(e) => setNewToolId(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>

                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 10,
                    color: "#94a3b8",
                  }}
                >
                  <span>Kind</span>
                  <select
                    value={newToolKind}
                    onChange={(e) => setNewToolKind(e.target.value as ToolKind)}
                    style={INPUT_STYLE}
                  >
                    {TOOL_KINDS.map((k) => (
                      <option key={k} value={k}>
                        {TOOL_KIND_LABELS[k]}
                      </option>
                    ))}
                  </select>
                </label>
              </div>

              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>Name</span>
                <input
                  type="text"
                  required
                  value={newToolName}
                  onChange={(e) => setNewToolName(e.target.value)}
                  style={INPUT_STYLE}
                />
              </label>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "repeat(3, 1fr)",
                  gap: 6,
                }}
              >
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 10,
                    color: "#94a3b8",
                  }}
                >
                  <span>Dia (mm)</span>
                  <input
                    type="number"
                    step="any"
                    min={0.1}
                    value={newDiameterMm}
                    onChange={(e) => setNewDiameterMm(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 10,
                    color: "#94a3b8",
                  }}
                >
                  <span>Len (mm)</span>
                  <input
                    type="number"
                    step="any"
                    min={0.1}
                    value={newLengthMm}
                    onChange={(e) => setNewLengthMm(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 10,
                    color: "#94a3b8",
                  }}
                >
                  <span>Rim/Flute</span>
                  <input
                    type="number"
                    step="any"
                    min={0.1}
                    value={newFluteOrRimMm}
                    onChange={(e) => setNewFluteOrRimMm(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr 1fr 0.8fr",
                  gap: 5,
                }}
              >
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 9.5,
                    color: "#94a3b8",
                  }}
                >
                  <span>Shank Ø</span>
                  <input
                    type="number"
                    step="any"
                    min={0.1}
                    value={newShankDiamMm}
                    onChange={(e) => setNewShankDiamMm(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 9.5,
                    color: "#94a3b8",
                  }}
                >
                  <span>Bore Ø</span>
                  <input
                    type="number"
                    step="any"
                    min={0.1}
                    value={newBoreDiamMm}
                    onChange={(e) => setNewBoreDiamMm(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 9.5,
                    color: "#94a3b8",
                  }}
                >
                  <span>Tip °</span>
                  <input
                    type="number"
                    step="any"
                    min={1}
                    max={180}
                    value={newTipAngleDeg}
                    onChange={(e) => setNewTipAngleDeg(e.target.value)}
                    style={INPUT_STYLE}
                  />
                </label>
                <label
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                    fontSize: 9.5,
                    color: "#94a3b8",
                  }}
                >
                  <span>Color</span>
                  <input
                    type="color"
                    value={newColorHex}
                    onChange={(e) => setNewColorHex(e.target.value)}
                    style={{
                      width: "100%",
                      height: 25,
                      padding: 1,
                      borderRadius: 4,
                      border: "1px solid #334155",
                      background: "#0f172a",
                      cursor: "pointer",
                    }}
                  />
                </label>
              </div>

              <button
                type="submit"
                disabled={busy}
                style={{
                  padding: "6px 10px",
                  borderRadius: 5,
                  border: "none",
                  background: "#0284c7",
                  color: "#ffffff",
                  fontSize: 11,
                  fontWeight: 700,
                  cursor: busy ? "wait" : "pointer",
                }}
              >
                {busy ? "Creating..." : "Create Custom Tool"}
              </button>
            </form>
          )}

          {errorText && (
            <div
              style={{
                padding: "6px 8px",
                borderRadius: 5,
                background: "rgba(127, 29, 29, 0.65)",
                border: "1px solid #ef4444",
                color: "#fecaca",
                fontSize: 10.5,
                wordBreak: "break-word",
              }}
            >
              {errorText}
            </div>
          )}

          {statusMessage && !errorText && (
            <div
              style={{
                padding: "5px 8px",
                borderRadius: 5,
                background: "rgba(6, 78, 59, 0.45)",
                border: "1px solid #10b981",
                color: "#a7f3d0",
                fontSize: 10.5,
              }}
            >
              {statusMessage}
            </div>
          )}
        </div>
      )}
    </section>
  );
};
