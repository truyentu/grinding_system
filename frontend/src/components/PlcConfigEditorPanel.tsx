import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type {
  PlcBindingKind,
  PlcBindingRuleDTO,
  PlcDataType,
  PlcLiveSyncStatusDTO,
  PlcMappingConfigDTO,
  PlcSandboxStatusDTO,
  PlcTestReadResponseDTO,
  SimStateFrame,
} from "../types/sim.ts";
import { PLC_BINDING_KINDS, PLC_DATA_TYPES } from "../types/sim.ts";
import {
  computeScaledEngineeringPreview,
  createBlankPlcRule,
  formatSmc606AddressHint,
  isLoopbackPlcHost,
  isPlcToSimKind,
  STANDARD_PROCESS_IO_TARGETS,
  STANDARD_SIM_FEEDBACK_TARGETS,
  validatePlcMappingRules,
} from "../utils/plcConfigHelpers.ts";

export interface PlcConfigEditorPanelProps {
  machineId: string;
  axisNames: readonly string[];
  simState?: SimStateFrame | null;
}

const DEFAULT_SANDBOX_STATUS: PlcSandboxStatusDTO = {
  running: false,
  host: "127.0.0.1",
  port: null,
  machine_id: null,
};

const DEFAULT_LIVE_SYNC_STATUS: PlcLiveSyncStatusDTO = {
  running: false,
  machine_id: null,
  host: "127.0.0.1",
  port: 502,
  hz: 30,
  allow_live_hardware: false,
  cycle_count: 0,
  last_step_ms: 0,
};

const COMPACT_INPUT_STYLE: React.CSSProperties = {
  width: "100%",
  boxSizing: "border-box",
  padding: "4px 6px",
  borderRadius: 5,
  border: "1px solid #334155",
  background: "#0f172a",
  color: "#f1f5f9",
  fontSize: 10.5,
  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
};

const DATA_TYPE_LABELS: Record<PlcDataType, string> = {
  COIL: "COIL (1-bit)",
  HOLDING_INT16: "INT16 (DWS)",
  HOLDING_UINT16: "UINT16 (DWU)",
  HOLDING_INT32_BE: "INT32_BE (DDS)",
  HOLDING_FLOAT32_BE: "FLOAT32_BE (DR)",
  HOLDING_FLOAT32_CDAB: "FLOAT32_CDAB (DR)",
  HOLDING_BITMASK: "BITMASK (DWS.bit)",
};

const KIND_LABELS: Record<PlcBindingKind, string> = {
  axis_position: "axis_position (PLC→Sim)",
  two_pos_link: "two_pos_link (PLC→Sim)",
  process_io: "process_io (PLC→Sim)",
  sim_feedback: "sim_feedback (Sim→PLC)",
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

function unwrapPlcConfigPayload(
  payload: unknown,
  fallbackMachineId: string,
): PlcMappingConfigDTO {
  const rawObj =
    payload &&
    typeof payload === "object" &&
    "config" in payload &&
    (payload as { config?: unknown }).config &&
    typeof (payload as { config?: unknown }).config === "object"
      ? ((payload as { config: Record<string, unknown> }).config)
      : ((payload ?? {}) as Record<string, unknown>);

  const rawRules = Array.isArray(rawObj.rules) ? rawObj.rules : [];
  const rules: PlcBindingRuleDTO[] = rawRules.map((item, idx) => {
    const r = (item ?? {}) as Record<string, unknown>;
    return {
      rule_id: typeof r.rule_id === "string" ? r.rule_id : `rule_${idx + 1}`,
      enabled: r.enabled !== undefined ? Boolean(r.enabled) : true,
      kind: PLC_BINDING_KINDS.includes(r.kind as PlcBindingKind)
        ? (r.kind as PlcBindingKind)
        : "axis_position",
      target_id: typeof r.target_id === "string" ? r.target_id : "",
      data_type: PLC_DATA_TYPES.includes(r.data_type as PlcDataType)
        ? (r.data_type as PlcDataType)
        : "HOLDING_FLOAT32_BE",
      address: typeof r.address === "number" ? r.address : 0,
      bit_index: typeof r.bit_index === "number" ? r.bit_index : 0,
      scale: typeof r.scale === "number" ? r.scale : 1.0,
      offset: typeof r.offset === "number" ? r.offset : 0.0,
      pos_when_false: typeof r.pos_when_false === "number" ? r.pos_when_false : 0.0,
      pos_when_true: typeof r.pos_when_true === "number" ? r.pos_when_true : 50.0,
      description: typeof r.description === "string" ? r.description : "",
    };
  });

  return {
    machine_id:
      typeof rawObj.machine_id === "string"
        ? rawObj.machine_id
        : fallbackMachineId,
    protocol: "modbus_tcp",
    unit_id: typeof rawObj.unit_id === "number" ? rawObj.unit_id : 1,
    poll_hz: typeof rawObj.poll_hz === "number" ? rawObj.poll_hz : 50,
    rules,
  };
}

function isLiveSyncRunning(status: PlcLiveSyncStatusDTO): boolean {
  return Boolean(status.running ?? status.active ?? status.connected);
}

function parseSafePort(raw: string, fallback = 502): number {
  const parsed = parseInt(raw, 10);
  return Number.isFinite(parsed) && parsed > 0 && parsed <= 65535
    ? parsed
    : fallback;
}

function parseSafeHz(raw: string, fallback = 30): number {
  const parsed = parseFloat(raw);
  return Number.isFinite(parsed) && parsed > 0 && parsed <= 250
    ? parsed
    : fallback;
}

function formatLiveValue(val: unknown): string {
  if (typeof val === "boolean") return val ? "TRUE" : "FALSE";
  if (typeof val === "number") {
    if (!Number.isFinite(val)) return String(val);
    return Number.isInteger(val) ? String(val) : val.toFixed(3);
  }
  if (val === null || val === undefined) return "—";
  return String(val);
}

function parsePokerInputValue(
  raw: string,
  dataType: PlcDataType,
): { ok: true; value: number | boolean } | { ok: false; error: string } {
  const trimmed = raw.trim().toLowerCase();
  if (dataType === "COIL" || dataType === "HOLDING_BITMASK") {
    if (trimmed === "true" || trimmed === "1" || trimmed === "on") {
      return { ok: true, value: true };
    }
    if (trimmed === "false" || trimmed === "0" || trimmed === "off") {
      return { ok: true, value: false };
    }
    return {
      ok: false,
      error: "Boolean registers accept true/false or 1/0.",
    };
  }
  const num = Number(raw.trim());
  if (!raw.trim() || !Number.isFinite(num)) {
    return { ok: false, error: "Enter a finite numeric value." };
  }
  if (
    dataType === "HOLDING_INT16" ||
    dataType === "HOLDING_UINT16" ||
    dataType === "HOLDING_INT32_BE"
  ) {
    return { ok: true, value: Math.trunc(num) };
  }
  return { ok: true, value: num };
}

export const PlcConfigEditorPanel: React.FC<PlcConfigEditorPanelProps> = ({
  machineId,
  axisNames,
  simState = null,
}) => {
  const [expanded, setExpanded] = useState<boolean>(true);
  const [config, setConfig] = useState<PlcMappingConfigDTO | null>(null);
  const [dirty, setDirty] = useState<boolean>(false);
  const [persistToDisk, setPersistToDisk] = useState<boolean>(false);

  const [sandboxStatus, setSandboxStatus] = useState<PlcSandboxStatusDTO>(
    DEFAULT_SANDBOX_STATUS,
  );
  const [liveSyncStatus, setLiveSyncStatus] = useState<PlcLiveSyncStatusDTO>(
    DEFAULT_LIVE_SYNC_STATUS,
  );

  const [host, setHost] = useState<string>("127.0.0.1");
  const [portInput, setPortInput] = useState<string>("502");
  const [hzInput, setHzInput] = useState<string>("30");
  const [allowLiveHardware, setAllowLiveHardware] = useState<boolean>(false);

  const [testReadResult, setTestReadResult] =
    useState<PlcTestReadResponseDTO | null>(null);
  const [busyAction, setBusyAction] = useState<string | null>(null);
  const [errorText, setErrorText] = useState<string | null>(null);
  const [statusMessage, setStatusMessage] = useState<string | null>(null);

  // Per-rule UI draft helpers (custom target editing + raw decimal typing)
  const [customTargetRows, setCustomTargetRows] = useState<
    Record<number, boolean>
  >({});
  const [rawNumDrafts, setRawNumDrafts] = useState<Record<string, string>>({});

  // Quick Sandbox Register Poker state
  const [pokerRuleId, setPokerRuleId] = useState<string>("");
  const [pokerValueInput, setPokerValueInput] = useState<string>("0");

  const syncPollInFlightRef = useRef(false);

  const rules = config?.rules ?? [];
  const validation = useMemo(() => validatePlcMappingRules(rules), [rules]);
  const duplicateTargetSet = useMemo(
    () => new Set(validation.duplicateTargets),
    [validation.duplicateTargets],
  );

  const syncRunning = isLiveSyncRunning(liveSyncStatus);
  const nonLoopbackBlocked = !allowLiveHardware && !isLoopbackPlcHost(host);

  const feedbackTargetPresets = useMemo(
    () => [
      ...STANDARD_SIM_FEEDBACK_TARGETS,
      ...axisNames.flatMap((axis) => [`EL_P:${axis}`, `EL_N:${axis}`]),
    ],
    [axisNames],
  );

  const getTargetPresetsForKind = useCallback(
    (kind: PlcBindingKind): string[] => {
      switch (kind) {
        case "axis_position":
        case "two_pos_link":
          return [...axisNames];
        case "process_io":
          return [...STANDARD_PROCESS_IO_TARGETS];
        case "sim_feedback":
          return feedbackTargetPresets;
      }
    },
    [axisNames, feedbackTargetPresets],
  );

  // Load machine PLC config + sandbox status + live-sync status on mount / machine switch
  useEffect(() => {
    const controller = new AbortController();
    setErrorText(null);
    setStatusMessage(null);
    setTestReadResult(null);
    setDirty(false);
    setCustomTargetRows({});
    setRawNumDrafts({});

    const loadAll = async () => {
      setBusyAction("loading");
      try {
        const encodedId = encodeURIComponent(machineId);
        const [cfgRes, sbRes, syncRes] = await Promise.all([
          fetch(`/api/machines/${encodedId}/plc-config`, {
            signal: controller.signal,
          }),
          fetch("/api/plc-sandbox/status", { signal: controller.signal }),
          fetch(`/api/machines/${encodedId}/plc-config/live-sync/status`, {
            signal: controller.signal,
          }),
        ]);

        if (cfgRes.ok) {
          const cfgPayload = await cfgRes.json();
          const parsedCfg = unwrapPlcConfigPayload(cfgPayload, machineId);
          setConfig(parsedCfg);
          if (parsedCfg.rules.length > 0) {
            setPokerRuleId(parsedCfg.rules[0].rule_id);
          }
        } else {
          const detail = await extractApiError(cfgRes);
          setErrorText(`Failed to load PLC config (${cfgRes.status}): ${detail}`);
        }

        if (sbRes.ok) {
          const sb = (await sbRes.json()) as PlcSandboxStatusDTO;
          setSandboxStatus(sb);
          if (sb.running && sb.port !== null && sb.port !== undefined) {
            setHost(sb.host || "127.0.0.1");
            setPortInput(String(sb.port));
          }
        }

        if (syncRes.ok) {
          const sync = (await syncRes.json()) as PlcLiveSyncStatusDTO;
          setLiveSyncStatus(sync);
          if (isLiveSyncRunning(sync)) {
            setHost(sync.host || "127.0.0.1");
            setPortInput(String(sync.port));
            setHzInput(String(sync.hz));
            setAllowLiveHardware(Boolean(sync.allow_live_hardware));
          }
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === "AbortError") return;
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`PLC Config load error: ${msg}`);
      } finally {
        setBusyAction(null);
      }
    };

    void loadAll();
    return () => {
      controller.abort();
    };
  }, [machineId]);

  // Keep pokerRuleId aligned with available rules
  useEffect(() => {
    if (rules.length === 0) {
      setPokerRuleId("");
      return;
    }
    const stillExists = rules.some((r) => r.rule_id === pokerRuleId);
    if (!stillExists) {
      const preferred = rules.find((r) => r.enabled) ?? rules[0];
      setPokerRuleId(preferred.rule_id);
    }
  }, [rules, pokerRuleId]);

  // Poll live-sync status strictly while running; stops cleanly on stop or unmount
  useEffect(() => {
    if (!syncRunning) return;
    const controller = new AbortController();
    const encodedId = encodeURIComponent(machineId);

    const pollStatus = async () => {
      if (syncPollInFlightRef.current) return;
      syncPollInFlightRef.current = true;
      try {
        const res = await fetch(
          `/api/machines/${encodedId}/plc-config/live-sync/status`,
          { signal: controller.signal },
        );
        if (!res.ok) return;
        const data = (await res.json()) as PlcLiveSyncStatusDTO;
        setLiveSyncStatus(data);
      } catch (err) {
        if (err instanceof DOMException && err.name === "AbortError") return;
      } finally {
        syncPollInFlightRef.current = false;
      }
    };

    const timer = window.setInterval(() => {
      void pollStatus();
    }, 500);
    return () => {
      window.clearInterval(timer);
      controller.abort();
    };
  }, [machineId, syncRunning]);

  const updateRuleAt = useCallback(
    (index: number, patch: Partial<PlcBindingRuleDTO>) => {
      setConfig((prev) => {
        if (!prev) return prev;
        const nextRules = prev.rules.map((r, i) =>
          i === index ? { ...r, ...patch } : r,
        );
        return { ...prev, rules: nextRules };
      });
      setDirty(true);
    },
    [],
  );

  const handleAddRule = useCallback(() => {
    setConfig((prev) => {
      const base: PlcMappingConfigDTO = prev ?? {
        machine_id: machineId,
        protocol: "modbus_tcp",
        unit_id: 1,
        poll_hz: 50,
        rules: [],
      };
      const newRule = createBlankPlcRule(base.rules, axisNames[0] ?? "X");
      return {
        ...base,
        rules: [...base.rules, newRule],
      };
    });
    setDirty(true);
    setStatusMessage("Added new binding rule (remember to Save Mapping).");
    setErrorText(null);
  }, [axisNames, machineId]);

  const handleDeleteRule = useCallback((index: number) => {
    setConfig((prev) => {
      if (!prev) return prev;
      return {
        ...prev,
        rules: prev.rules.filter((_, i) => i !== index),
      };
    });
    setCustomTargetRows({});
    setRawNumDrafts({});
    setDirty(true);
  }, []);

  const handleSaveMapping = useCallback(async () => {
    if (!config) return;
    if (!validation.valid) {
      setErrorText(
        `Cannot save invalid mapping: ${validation.errors.join(" ")}`,
      );
      return;
    }

    setBusyAction("saving");
    setErrorText(null);
    setStatusMessage(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/plc-config`,
        {
          method: "PUT",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            config: { ...config, machine_id: machineId },
            persist: persistToDisk,
          }),
        },
      );
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Save Mapping failed (${res.status}): ${detail}`);
        return;
      }
      const data = await res.json();
      const saved = unwrapPlcConfigPayload(data, machineId);
      setConfig(saved);
      setDirty(false);
      setRawNumDrafts({});
      setStatusMessage(
        persistToDisk
          ? `Saved & persisted ${saved.rules.length} PLC rules for ${machineId}.`
          : `Applied ${saved.rules.length} PLC rules in memory for ${machineId}.`,
      );
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Save Mapping error: ${msg}`);
    } finally {
      setBusyAction(null);
    }
  }, [config, machineId, persistToDisk, validation.errors, validation.valid]);

  const handleResetDefault = useCallback(async () => {
    setBusyAction("resetting");
    setErrorText(null);
    setStatusMessage(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/plc-config/reset-default`,
        { method: "POST" },
      );
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Reset Default failed (${res.status}): ${detail}`);
        return;
      }
      const data = await res.json();
      const restored = unwrapPlcConfigPayload(data, machineId);
      setConfig(restored);
      setDirty(false);
      setCustomTargetRows({});
      setRawNumDrafts({});
      setTestReadResult(null);
      setStatusMessage(
        `Restored default SMC606-IEC mapping (${restored.rules.length} rules).`,
      );
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Reset Default error: ${msg}`);
    } finally {
      setBusyAction(null);
    }
  }, [machineId]);

  const handleToggleSandbox = useCallback(async () => {
    setBusyAction("sandbox");
    setErrorText(null);
    setStatusMessage(null);
    try {
      if (sandboxStatus.running) {
        const res = await fetch("/api/plc-sandbox/stop", { method: "POST" });
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Stop Sandbox failed (${res.status}): ${detail}`);
          return;
        }
        const data = (await res.json()) as PlcSandboxStatusDTO;
        setSandboxStatus(data);
        setStatusMessage("Stopped Local SoftPLC Sandbox.");
        return;
      }

      const res = await fetch("/api/plc-sandbox/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ machine_id: machineId }),
      });
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Start Sandbox failed (${res.status}): ${detail}`);
        return;
      }
      const data = (await res.json()) as PlcSandboxStatusDTO;
      setSandboxStatus(data);
      const nextHost = data.host || "127.0.0.1";
      setHost(nextHost);
      if (data.port !== null && data.port !== undefined) {
        setPortInput(String(data.port));
      }
      setStatusMessage(
        `SoftPLC Sandbox active on ${nextHost}:${String(data.port ?? "?")}`,
      );
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Sandbox error: ${msg}`);
    } finally {
      setBusyAction(null);
    }
  }, [machineId, sandboxStatus.running]);

  const handleTestRead = useCallback(async () => {
    const safePort = parseSafePort(portInput, 502);
    const trimmedHost = host.trim() || "127.0.0.1";
    setBusyAction("test-read");
    setErrorText(null);
    setStatusMessage(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/plc-config/test-read`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            host: trimmedHost,
            port: safePort,
            allow_live_hardware: allowLiveHardware,
          }),
        },
      );
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Test Read rejected (${res.status}): ${detail}`);
        return;
      }
      const data = (await res.json()) as PlcTestReadResponseDTO;
      setTestReadResult(data);
      if (!data.ok && data.error) {
        setErrorText(`ConnectionTester reported error: ${data.error}`);
      } else {
        setStatusMessage(
          `ConnectionTester read OK in ${data.latency_ms.toFixed(2)} ms.`,
        );
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Test Read error: ${msg}`);
    } finally {
      setBusyAction(null);
    }
  }, [allowLiveHardware, host, machineId, portInput]);

  const handleToggleLiveSync = useCallback(async () => {
    setBusyAction("live-sync");
    setErrorText(null);
    setStatusMessage(null);
    const encodedId = encodeURIComponent(machineId);
    try {
      if (syncRunning) {
        const res = await fetch(
          `/api/machines/${encodedId}/plc-config/live-sync/stop`,
          { method: "POST" },
        );
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Stop Live Sync failed (${res.status}): ${detail}`);
          return;
        }
        const data = (await res.json()) as PlcLiveSyncStatusDTO;
        setLiveSyncStatus(data);
        setStatusMessage("Stopped PLC Live Sync.");
        return;
      }

      const safePort = parseSafePort(portInput, 502);
      const safeHz = parseSafeHz(hzInput, 30);
      const trimmedHost = host.trim() || "127.0.0.1";
      const res = await fetch(
        `/api/machines/${encodedId}/plc-config/live-sync/start`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            host: trimmedHost,
            port: safePort,
            hz: safeHz,
            allow_live_hardware: allowLiveHardware,
          }),
        },
      );
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Start Live Sync rejected (${res.status}): ${detail}`);
        return;
      }
      const data = (await res.json()) as PlcLiveSyncStatusDTO;
      setLiveSyncStatus(data);
      setStatusMessage(
        `PLC Live Sync active (${trimmedHost}:${safePort} @ ${safeHz} Hz).`,
      );
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Live Sync error: ${msg}`);
    } finally {
      setBusyAction(null);
    }
  }, [allowLiveHardware, host, hzInput, machineId, portInput, syncRunning]);

  const selectedPokerRule = useMemo(
    () => rules.find((r) => r.rule_id === pokerRuleId) ?? null,
    [pokerRuleId, rules],
  );

  const pokerParsed = useMemo(() => {
    if (!selectedPokerRule) return null;
    return parsePokerInputValue(pokerValueInput, selectedPokerRule.data_type);
  }, [pokerValueInput, selectedPokerRule]);

  const pokerEngineeringPreview = useMemo(() => {
    if (!selectedPokerRule || !pokerParsed || !pokerParsed.ok) return null;
    return computeScaledEngineeringPreview(
      pokerParsed.value,
      selectedPokerRule,
    );
  }, [pokerParsed, selectedPokerRule]);

  const handleWriteSandbox = useCallback(
    async (overrideValue?: number | boolean) => {
      if (!selectedPokerRule) return;
      let finalVal: number | boolean;
      if (overrideValue !== undefined) {
        finalVal = overrideValue;
        setPokerValueInput(String(overrideValue));
      } else {
        const parsed = parsePokerInputValue(
          pokerValueInput,
          selectedPokerRule.data_type,
        );
        if (!parsed.ok) {
          setErrorText(parsed.error);
          return;
        }
        finalVal = parsed.value;
      }

      setBusyAction("poke");
      setErrorText(null);
      setStatusMessage(null);
      try {
        const res = await fetch("/api/plc-sandbox/write", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            data_type: selectedPokerRule.data_type,
            address: selectedPokerRule.address,
            bit_index: selectedPokerRule.bit_index,
            value: finalVal,
          }),
        });
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Sandbox write failed (${res.status}): ${detail}`);
          return;
        }
        const hint = formatSmc606AddressHint(
          selectedPokerRule.data_type,
          selectedPokerRule.address,
          selectedPokerRule.bit_index,
        );
        setStatusMessage(
          `Wrote ${String(finalVal)} to ${hint} (${selectedPokerRule.target_id}).`,
        );
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`Sandbox write error: ${msg}`);
      } finally {
        setBusyAction(null);
      }
    },
    [pokerValueInput, selectedPokerRule],
  );

  const isBusy = busyAction !== null;

  const renderDecimalInput = (
    draftKey: string,
    numericVal: number,
    onCommit: (nextVal: number) => void,
    disabled = false,
  ) => {
    const displayed =
      draftKey in rawNumDrafts ? rawNumDrafts[draftKey] : String(numericVal);
    return (
      <input
        type="text"
        inputMode="decimal"
        disabled={disabled}
        value={displayed}
        onChange={(e) => {
          const nextRaw = e.target.value;
          setRawNumDrafts((prev) => ({ ...prev, [draftKey]: nextRaw }));
          const trimmed = nextRaw.trim();
          if (trimmed !== "" && trimmed !== "-" && trimmed !== ".") {
            const parsed = Number(trimmed);
            if (Number.isFinite(parsed)) {
              onCommit(parsed);
            }
          }
        }}
        onBlur={() => {
          const raw = rawNumDrafts[draftKey];
          if (raw !== undefined) {
            const parsed = Number(raw.trim());
            onCommit(Number.isFinite(parsed) ? parsed : 0);
            setRawNumDrafts((prev) => {
              const copy = { ...prev };
              delete copy[draftKey];
              return copy;
            });
          }
        }}
        style={COMPACT_INPUT_STYLE}
      />
    );
  };

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Collapsible Header */}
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
          {expanded ? "▼" : "▶"} PLC ConfigEditor &amp; ConnectionTester
        </span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            padding: "2px 6px",
            borderRadius: 4,
            background: syncRunning
              ? "rgba(16, 185, 129, 0.18)"
              : sandboxStatus.running
                ? "rgba(2, 132, 199, 0.2)"
                : "#1e293b",
            border: `1px solid ${
              syncRunning
                ? "#10b981"
                : sandboxStatus.running
                  ? "#38bdf8"
                  : "#334155"
            }`,
            color: syncRunning
              ? "#6ee7b7"
              : sandboxStatus.running
                ? "#7dd3fc"
                : "#94a3b8",
          }}
        >
          {syncRunning
            ? "SYNC LIVE"
            : sandboxStatus.running
              ? `SANDBOX :${sandboxStatus.port ?? "?"}`
              : `${rules.length} rules`}
        </span>
      </button>

      {expanded && (
        <div
          style={{
            padding: 10,
            background: "#1e293b",
            border: `1px solid ${syncRunning ? "#10b981" : "#334155"}`,
            borderRadius: 8,
            display: "flex",
            flexDirection: "column",
            gap: 10,
          }}
        >
          {/* Section 1: Local SoftPLC Sandbox & Connection Target */}
          <div
            style={{
              display: "flex",
              flexDirection: "column",
              gap: 6,
              padding: 8,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                gap: 6,
              }}
            >
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 700,
                  textTransform: "uppercase",
                  letterSpacing: "0.04em",
                  color: "#cbd5e1",
                }}
              >
                1. SoftPLC Sandbox &amp; Target
              </span>
              <span
                style={{
                  fontSize: 9.5,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  color: sandboxStatus.running ? "#4ade80" : "#64748b",
                }}
              >
                {sandboxStatus.running
                  ? `${sandboxStatus.host}:${sandboxStatus.port ?? "?"}`
                  : "SANDBOX OFF"}
              </span>
            </div>

            <button
              type="button"
              disabled={isBusy}
              onClick={() => void handleToggleSandbox()}
              style={{
                width: "100%",
                padding: "6px 8px",
                borderRadius: 5,
                border: "none",
                background: sandboxStatus.running ? "#b91c1c" : "#0284c7",
                color: "#ffffff",
                fontSize: 11,
                fontWeight: 600,
                cursor: isBusy ? "wait" : "pointer",
              }}
            >
              {busyAction === "sandbox"
                ? sandboxStatus.running
                  ? "Stopping Sandbox..."
                  : "Starting Sandbox..."
                : sandboxStatus.running
                  ? `Stop Sandbox (${sandboxStatus.host}:${sandboxStatus.port ?? ""})`
                  : "Start SoftPLC Sandbox"}
            </button>

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1.5fr 0.8fr 0.7fr",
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
                <span>Host</span>
                <input
                  type="text"
                  aria-label="PLC Target Host"
                  disabled={syncRunning || isBusy}
                  value={host}
                  onChange={(e) => setHost(e.target.value)}
                  style={{
                    ...COMPACT_INPUT_STYLE,
                    border: `1px solid ${nonLoopbackBlocked ? "#f59e0b" : "#334155"}`,
                  }}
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
                <span>Port</span>
                <input
                  type="number"
                  aria-label="PLC Target Port"
                  min={1}
                  max={65535}
                  disabled={syncRunning || isBusy}
                  value={portInput}
                  onChange={(e) => setPortInput(e.target.value)}
                  style={COMPACT_INPUT_STYLE}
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
                <span>Hz</span>
                <input
                  type="number"
                  aria-label="PLC Live Sync Hz"
                  min={1}
                  max={250}
                  step={5}
                  disabled={syncRunning || isBusy}
                  value={hzInput}
                  onChange={(e) => setHzInput(e.target.value)}
                  style={COMPACT_INPUT_STYLE}
                />
              </label>
            </div>

            <label
              style={{
                display: "flex",
                alignItems: "center",
                justifyContent: "space-between",
                gap: 6,
                padding: "4px 6px",
                borderRadius: 5,
                background: allowLiveHardware
                  ? "rgba(245, 158, 11, 0.16)"
                  : "#1e293b",
                border: `1px solid ${allowLiveHardware ? "#f59e0b" : "#334155"}`,
                fontSize: 10,
                color: allowLiveHardware ? "#fde68a" : "#94a3b8",
                cursor: syncRunning || isBusy ? "not-allowed" : "pointer",
              }}
            >
              <span
                style={{ display: "inline-flex", alignItems: "center", gap: 5 }}
              >
                <input
                  type="checkbox"
                  disabled={syncRunning || isBusy}
                  checked={allowLiveHardware}
                  onChange={(e) => setAllowLiveHardware(e.target.checked)}
                />
                Allow Live Hardware
              </span>
              <span style={{ fontSize: 9.5, fontWeight: 700 }}>
                {allowLiveHardware ? "HIL ARMED" : "SIL LOOPBACK"}
              </span>
            </label>

            {nonLoopbackBlocked && (
              <div
                style={{
                  padding: "5px 7px",
                  borderRadius: 5,
                  background: "rgba(120, 53, 15, 0.5)",
                  border: "1px solid #f59e0b",
                  color: "#fde68a",
                  fontSize: 10,
                  lineHeight: 1.35,
                }}
              >
                Safety Guard: Non-loopback host &apos;{host.trim()}&apos; is
                blocked while <code>allow_live_hardware</code> is OFF. Use
                loopback (<code>127.0.0.1</code>) or explicitly arm live
                hardware.
              </div>
            )}

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1fr 1fr",
                gap: 6,
              }}
            >
              <button
                type="button"
                disabled={isBusy}
                onClick={() => void handleTestRead()}
                style={{
                  padding: "6px 8px",
                  borderRadius: 5,
                  border: "1px solid #38bdf8",
                  background: "#0f172a",
                  color: "#7dd3fc",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: isBusy ? "wait" : "pointer",
                }}
              >
                {busyAction === "test-read"
                  ? "Reading..."
                  : "Test Read (ConnectionTester)"}
              </button>
              <button
                type="button"
                disabled={isBusy}
                onClick={() => void handleToggleLiveSync()}
                style={{
                  padding: "6px 8px",
                  borderRadius: 5,
                  border: "none",
                  background: syncRunning ? "#dc2626" : "#059669",
                  color: "#ffffff",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: isBusy ? "wait" : "pointer",
                }}
              >
                {busyAction === "live-sync"
                  ? syncRunning
                    ? "Stopping..."
                    : "Starting..."
                  : syncRunning
                    ? "Stop Live Sync"
                    : "Start Live Sync"}
              </button>
            </div>

            {syncRunning && (
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  padding: "4px 6px",
                  borderRadius: 4,
                  background: "rgba(16, 185, 129, 0.12)",
                  border: "1px solid #10b981",
                  fontSize: 10,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  color: "#6ee7b7",
                }}
              >
                <span>Cycles: {liveSyncStatus.cycle_count ?? 0}</span>
                <span>
                  Step: {(liveSyncStatus.last_step_ms ?? 0).toFixed(2)} ms
                </span>
              </div>
            )}

            {liveSyncStatus.last_error && (
              <div
                style={{
                  padding: "4px 6px",
                  borderRadius: 4,
                  background: "rgba(127, 29, 29, 0.55)",
                  border: "1px solid #ef4444",
                  fontSize: 10,
                  color: "#fecaca",
                }}
              >
                Sync Error: {liveSyncStatus.last_error}
              </div>
            )}

            {testReadResult && (
              <div
                style={{
                  padding: "6px 7px",
                  borderRadius: 5,
                  background: testReadResult.ok
                    ? "rgba(6, 78, 59, 0.4)"
                    : "rgba(127, 29, 29, 0.55)",
                  border: `1px solid ${testReadResult.ok ? "#10b981" : "#ef4444"}`,
                  fontSize: 10,
                  display: "flex",
                  flexDirection: "column",
                  gap: 3,
                }}
              >
                <div
                  style={{
                    display: "flex",
                    justifyContent: "space-between",
                    fontWeight: 700,
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                    color: testReadResult.ok ? "#6ee7b7" : "#fecaca",
                  }}
                >
                  <span>
                    {testReadResult.ok
                      ? "ConnectionTester: OK"
                      : "ConnectionTester: FAIL"}
                  </span>
                  <span>{testReadResult.latency_ms.toFixed(2)} ms</span>
                </div>
                <div
                  style={{
                    color: "#cbd5e1",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                    fontSize: 9.5,
                  }}
                >
                  Axes:{" "}
                  {Object.keys(testReadResult.decoded_axes ?? {}).length > 0
                    ? Object.entries(testReadResult.decoded_axes)
                        .map(([k, v]) => `${k}=${formatLiveValue(v)}`)
                        .join(" ")
                    : "—"}
                </div>
              </div>
            )}
          </div>

          {/* Feedback / Error Banners */}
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
          {statusMessage && (
            <div
              style={{
                padding: "5px 8px",
                borderRadius: 5,
                background: "rgba(2, 132, 199, 0.16)",
                border: "1px solid #0284c7",
                color: "#bae6fd",
                fontSize: 10.5,
                wordBreak: "break-word",
              }}
            >
              {statusMessage}
            </div>
          )}

          {/* Section 2: Declarative Variable Mapping Table (ConfigEditor) */}
          <div
            style={{
              display: "flex",
              flexDirection: "column",
              gap: 6,
              padding: 8,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                gap: 6,
              }}
            >
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 700,
                  textTransform: "uppercase",
                  letterSpacing: "0.04em",
                  color: "#cbd5e1",
                }}
              >
                2. Variable Mapping ({rules.length})
              </span>
              {dirty && (
                <span
                  style={{
                    fontSize: 9.5,
                    fontWeight: 700,
                    color: "#fbbf24",
                  }}
                >
                  UNSAVED EDITS
                </span>
              )}
            </div>

            <div style={{ display: "flex", gap: 5, flexWrap: "wrap" }}>
              <button
                type="button"
                disabled={isBusy}
                onClick={handleAddRule}
                style={{
                  padding: "4px 8px",
                  borderRadius: 5,
                  border: "1px solid #475569",
                  background: "#1e293b",
                  color: "#e2e8f0",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: isBusy ? "wait" : "pointer",
                }}
              >
                + Add Rule
              </button>
              <button
                type="button"
                disabled={isBusy || !config || !validation.valid}
                onClick={() => void handleSaveMapping()}
                style={{
                  flex: 1,
                  padding: "4px 8px",
                  borderRadius: 5,
                  border: "none",
                  background:
                    !config || !validation.valid ? "#334155" : "#0284c7",
                  color: "#ffffff",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor:
                    isBusy || !config || !validation.valid
                      ? "not-allowed"
                      : "pointer",
                }}
              >
                {busyAction === "saving" ? "Saving..." : "Save Mapping"}
              </button>
              <button
                type="button"
                disabled={isBusy}
                onClick={() => void handleResetDefault()}
                style={{
                  padding: "4px 8px",
                  borderRadius: 5,
                  border: "1px solid #475569",
                  background: "#1e293b",
                  color: "#cbd5e1",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: isBusy ? "wait" : "pointer",
                }}
              >
                Reset Default
              </button>
            </div>

            <label
              style={{
                display: "inline-flex",
                alignItems: "center",
                gap: 5,
                fontSize: 10,
                color: "#94a3b8",
                cursor: "pointer",
              }}
            >
              <input
                type="checkbox"
                checked={persistToDisk}
                onChange={(e) => setPersistToDisk(e.target.checked)}
              />
              Persist mapping to disk (<code>plc_mapping.json</code>)
            </label>

            {!validation.valid && (
              <div
                role="alert"
                style={{
                  padding: "6px 7px",
                  borderRadius: 5,
                  background: "rgba(127, 29, 29, 0.55)",
                  border: "1px solid #ef4444",
                  color: "#fecaca",
                  fontSize: 10,
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                }}
              >
                <strong>Mapping Validation Issues:</strong>
                {validation.errors.map((err, i) => (
                  <span key={i}>• {err}</span>
                ))}
              </div>
            )}

            <div
              style={{
                display: "flex",
                flexDirection: "column",
                gap: 6,
                maxHeight: 340,
                overflowY: "auto",
                paddingRight: 2,
              }}
            >
              {rules.length === 0 ? (
                <div style={{ fontSize: 10.5, color: "#64748b", padding: 6 }}>
                  {busyAction === "loading"
                    ? "Loading PLC mapping rules..."
                    : "No PLC binding rules configured. Click '+ Add Rule' or 'Reset Default'."}
                </div>
              ) : (
                rules.map((rule, index) => {
                  const presets = getTargetPresetsForKind(rule.kind);
                  const isCustomTarget =
                    Boolean(customTargetRows[index]) ||
                    (rule.target_id.length > 0 &&
                      !presets.includes(rule.target_id));
                  const isDuplicate =
                    rule.enabled &&
                    isPlcToSimKind(rule.kind) &&
                    duplicateTargetSet.has(rule.target_id.trim());
                  const addressHint = formatSmc606AddressHint(
                    rule.data_type,
                    rule.address,
                    rule.bit_index,
                  );
                  const liveRuleValue =
                    testReadResult?.rule_values?.[rule.rule_id];
                  const simAxisVal =
                    rule.kind === "axis_position" ||
                    rule.kind === "two_pos_link"
                      ? simState?.axes?.[rule.target_id]
                      : undefined;

                  return (
                    <div
                      key={`${index}-${rule.rule_id}`}
                      style={{
                        padding: 7,
                        borderRadius: 6,
                        background: "#1e293b",
                        border: `1px solid ${
                          isDuplicate
                            ? "#ef4444"
                            : rule.enabled
                              ? "#334155"
                              : "#1e293b"
                        }`,
                        opacity: rule.enabled ? 1 : 0.72,
                        display: "flex",
                        flexDirection: "column",
                        gap: 5,
                      }}
                    >
                      {/* Row 1: Enable + Rule ID + Delete */}
                      <div
                        style={{
                          display: "flex",
                          alignItems: "center",
                          gap: 5,
                        }}
                      >
                        <input
                          type="checkbox"
                          title="Enable rule"
                          checked={rule.enabled}
                          onChange={(e) =>
                            updateRuleAt(index, { enabled: e.target.checked })
                          }
                        />
                        <input
                          type="text"
                          aria-label={`Rule ID ${index + 1}`}
                          value={rule.rule_id}
                          onChange={(e) =>
                            updateRuleAt(index, { rule_id: e.target.value })
                          }
                          style={{
                            ...COMPACT_INPUT_STYLE,
                            flex: 1,
                            fontWeight: 700,
                            color: "#e2e8f0",
                          }}
                        />
                        <button
                          type="button"
                          onClick={() => handleDeleteRule(index)}
                          style={{
                            padding: "3px 6px",
                            borderRadius: 4,
                            border: "1px solid #7f1d1d",
                            background: "rgba(127, 29, 29, 0.45)",
                            color: "#fecaca",
                            fontSize: 9.5,
                            fontWeight: 600,
                            cursor: "pointer",
                          }}
                        >
                          Delete
                        </button>
                      </div>

                      {/* Row 2: Kind + Target */}
                      <div
                        style={{
                          display: "grid",
                          gridTemplateColumns: "1fr 1fr",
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
                          <span>Kind</span>
                          <select
                            aria-label={`Kind ${rule.rule_id}`}
                            value={rule.kind}
                            onChange={(e) => {
                              const nextKind = e.target.value as PlcBindingKind;
                              const nextPresets =
                                getTargetPresetsForKind(nextKind);
                              const shouldUpdateTarget =
                                !rule.target_id ||
                                (nextPresets.length > 0 &&
                                  !nextPresets.includes(rule.target_id));
                              updateRuleAt(index, {
                                kind: nextKind,
                                target_id: shouldUpdateTarget
                                  ? (nextPresets[0] ?? rule.target_id)
                                  : rule.target_id,
                              });
                            }}
                            style={COMPACT_INPUT_STYLE}
                          >
                            {PLC_BINDING_KINDS.map((k) => (
                              <option key={k} value={k}>
                                {KIND_LABELS[k]}
                              </option>
                            ))}
                          </select>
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
                          <span
                            style={{
                              display: "flex",
                              justifyContent: "space-between",
                            }}
                          >
                            <span>Target</span>
                            {isCustomTarget && presets.length > 0 && (
                              <button
                                type="button"
                                onClick={() => {
                                  setCustomTargetRows((prev) => ({
                                    ...prev,
                                    [index]: false,
                                  }));
                                  updateRuleAt(index, {
                                    target_id: presets[0],
                                  });
                                }}
                                style={{
                                  border: "none",
                                  background: "transparent",
                                  color: "#38bdf8",
                                  fontSize: 9,
                                  padding: 0,
                                  cursor: "pointer",
                                }}
                              >
                                Presets
                              </button>
                            )}
                          </span>
                          {isCustomTarget ? (
                            <input
                              type="text"
                              aria-label={`Custom target ${rule.rule_id}`}
                              value={rule.target_id}
                              placeholder="Axis / IO ID"
                              onChange={(e) =>
                                updateRuleAt(index, {
                                  target_id: e.target.value,
                                })
                              }
                              style={COMPACT_INPUT_STYLE}
                            />
                          ) : (
                            <select
                              aria-label={`Target ${rule.rule_id}`}
                              value={rule.target_id}
                              onChange={(e) => {
                                if (e.target.value === "__custom__") {
                                  setCustomTargetRows((prev) => ({
                                    ...prev,
                                    [index]: true,
                                  }));
                                } else {
                                  updateRuleAt(index, {
                                    target_id: e.target.value,
                                  });
                                }
                              }}
                              style={COMPACT_INPUT_STYLE}
                            >
                              {presets.map((t) => (
                                <option key={t} value={t}>
                                  {t}
                                </option>
                              ))}
                              <option value="__custom__">Custom...</option>
                            </select>
                          )}
                        </label>
                      </div>

                      {/* Row 3: DataType + Address + BitIndex */}
                      <div
                        style={{
                          display: "grid",
                          gridTemplateColumns:
                            rule.data_type === "HOLDING_BITMASK"
                              ? "1.4fr 0.8fr 0.55fr"
                              : "1.5fr 0.85fr",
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
                          <span>Data Type</span>
                          <select
                            aria-label={`Data type ${rule.rule_id}`}
                            value={rule.data_type}
                            onChange={(e) =>
                              updateRuleAt(index, {
                                data_type: e.target.value as PlcDataType,
                              })
                            }
                            style={COMPACT_INPUT_STYLE}
                          >
                            {PLC_DATA_TYPES.map((dt) => (
                              <option key={dt} value={dt}>
                                {DATA_TYPE_LABELS[dt]}
                              </option>
                            ))}
                          </select>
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
                          <span>Wire Addr</span>
                          <input
                            type="number"
                            min={0}
                            step={1}
                            value={rule.address}
                            onChange={(e) => {
                              const parsed = parseInt(e.target.value, 10);
                              updateRuleAt(index, {
                                address: Number.isFinite(parsed) ? parsed : 0,
                              });
                            }}
                            style={COMPACT_INPUT_STYLE}
                          />
                        </label>

                        {rule.data_type === "HOLDING_BITMASK" && (
                          <label
                            style={{
                              display: "flex",
                              flexDirection: "column",
                              gap: 2,
                              fontSize: 9.5,
                              color: "#94a3b8",
                            }}
                          >
                            <span>Bit</span>
                            <input
                              type="number"
                              min={0}
                              max={15}
                              step={1}
                              value={rule.bit_index}
                              onChange={(e) => {
                                const parsed = parseInt(e.target.value, 10);
                                updateRuleAt(index, {
                                  bit_index: Number.isFinite(parsed)
                                    ? parsed
                                    : 0,
                                });
                              }}
                              style={COMPACT_INPUT_STYLE}
                            />
                          </label>
                        )}
                      </div>

                      {/* Row 4: Scaling or 2-pos bounds */}
                      {rule.kind === "axis_position" && (
                        <div
                          style={{
                            display: "grid",
                            gridTemplateColumns: "1fr 1fr",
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
                            <span>Scale</span>
                            {renderDecimalInput(
                              `scale-${index}`,
                              rule.scale,
                              (val) => updateRuleAt(index, { scale: val }),
                            )}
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
                            <span>Offset</span>
                            {renderDecimalInput(
                              `offset-${index}`,
                              rule.offset,
                              (val) => updateRuleAt(index, { offset: val }),
                            )}
                          </label>
                        </div>
                      )}

                      {rule.kind === "two_pos_link" && (
                        <div
                          style={{
                            display: "grid",
                            gridTemplateColumns: "1fr 1fr",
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
                            <span>False Pos</span>
                            {renderDecimalInput(
                              `falsepos-${index}`,
                              rule.pos_when_false,
                              (val) =>
                                updateRuleAt(index, { pos_when_false: val }),
                            )}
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
                            <span>True Pos</span>
                            {renderDecimalInput(
                              `truepos-${index}`,
                              rule.pos_when_true,
                              (val) =>
                                updateRuleAt(index, { pos_when_true: val }),
                            )}
                          </label>
                        </div>
                      )}

                      {/* Row 5: SMC606 / HMI Address Hint + Live Decoded Value */}
                      <div
                        style={{
                          display: "flex",
                          justifyContent: "space-between",
                          alignItems: "center",
                          gap: 6,
                          flexWrap: "wrap",
                          paddingTop: 2,
                          borderTop: "1px solid #334155",
                          fontSize: 9.5,
                          fontFamily:
                            "ui-monospace, SFMono-Regular, Menlo, monospace",
                        }}
                      >
                        <span
                          style={{
                            padding: "1px 5px",
                            borderRadius: 4,
                            background: "rgba(2, 132, 199, 0.16)",
                            color: "#7dd3fc",
                          }}
                        >
                          {addressHint}
                        </span>
                        <span style={{ color: "#94a3b8" }}>
                          {liveRuleValue !== undefined ? (
                            <strong style={{ color: "#4ade80" }}>
                              PLC: {formatLiveValue(liveRuleValue)}
                            </strong>
                          ) : typeof simAxisVal === "number" ? (
                            <span>Sim: {simAxisVal.toFixed(2)}</span>
                          ) : (
                            <span>{rule.target_id || "—"}</span>
                          )}
                        </span>
                      </div>
                    </div>
                  );
                })
              )}
            </div>
          </div>

          {/* Section 3: Quick Sandbox Register Poker (when Sandbox is running) */}
          {sandboxStatus.running && (
            <div
              style={{
                display: "flex",
                flexDirection: "column",
                gap: 6,
                padding: 8,
                borderRadius: 6,
                background: "#0f172a",
                border: "1px solid #0284c7",
              }}
            >
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 700,
                  textTransform: "uppercase",
                  letterSpacing: "0.04em",
                  color: "#7dd3fc",
                }}
              >
                3. Quick Sandbox Register Poker
              </span>

              {rules.length === 0 ? (
                <div style={{ fontSize: 10, color: "#64748b" }}>
                  Add at least one rule to poke SoftPLC registers.
                </div>
              ) : (
                <>
                  <select
                    aria-label="Sandbox Poker Rule"
                    value={selectedPokerRule?.rule_id ?? ""}
                    onChange={(e) => {
                      const nextId = e.target.value;
                      setPokerRuleId(nextId);
                      const nextRule = rules.find((r) => r.rule_id === nextId);
                      if (
                        nextRule &&
                        (nextRule.data_type === "COIL" ||
                          nextRule.data_type === "HOLDING_BITMASK")
                      ) {
                        setPokerValueInput("true");
                      } else {
                        setPokerValueInput("0");
                      }
                    }}
                    style={COMPACT_INPUT_STYLE}
                  >
                    {rules.map((r) => (
                      <option key={r.rule_id} value={r.rule_id}>
                        {r.rule_id} · {r.target_id} (
                        {formatSmc606AddressHint(
                          r.data_type,
                          r.address,
                          r.bit_index,
                        )}
                        )
                      </option>
                    ))}
                  </select>

                  <div style={{ display: "flex", gap: 6 }}>
                    <input
                      type="text"
                      aria-label="SoftPLC Register Value"
                      value={pokerValueInput}
                      onChange={(e) => setPokerValueInput(e.target.value)}
                      placeholder={
                        selectedPokerRule?.data_type === "COIL" ||
                        selectedPokerRule?.data_type === "HOLDING_BITMASK"
                          ? "true / false"
                          : "float or int"
                      }
                      style={{ ...COMPACT_INPUT_STYLE, flex: 1 }}
                    />
                    <button
                      type="button"
                      disabled={isBusy || !selectedPokerRule}
                      onClick={() => void handleWriteSandbox()}
                      style={{
                        padding: "5px 10px",
                        borderRadius: 5,
                        border: "none",
                        background: "#0284c7",
                        color: "#ffffff",
                        fontSize: 10.5,
                        fontWeight: 600,
                        cursor: isBusy ? "wait" : "pointer",
                        whiteSpace: "nowrap",
                      }}
                    >
                      {busyAction === "poke" ? "Writing..." : "Write to SoftPLC"}
                    </button>
                  </div>

                  {selectedPokerRule &&
                    (selectedPokerRule.data_type === "COIL" ||
                      selectedPokerRule.data_type === "HOLDING_BITMASK") && (
                      <div style={{ display: "flex", gap: 6 }}>
                        <button
                          type="button"
                          disabled={isBusy}
                          onClick={() => void handleWriteSandbox(true)}
                          style={{
                            flex: 1,
                            padding: "4px 6px",
                            borderRadius: 4,
                            border: "1px solid #10b981",
                            background: "rgba(16, 185, 129, 0.14)",
                            color: "#6ee7b7",
                            fontSize: 10,
                            fontWeight: 600,
                            cursor: "pointer",
                          }}
                        >
                          Set TRUE
                        </button>
                        <button
                          type="button"
                          disabled={isBusy}
                          onClick={() => void handleWriteSandbox(false)}
                          style={{
                            flex: 1,
                            padding: "4px 6px",
                            borderRadius: 4,
                            border: "1px solid #475569",
                            background: "#1e293b",
                            color: "#cbd5e1",
                            fontSize: 10,
                            fontWeight: 600,
                            cursor: "pointer",
                          }}
                        >
                          Set FALSE
                        </button>
                      </div>
                    )}

                  {selectedPokerRule && pokerEngineeringPreview !== null && (
                    <div
                      style={{
                        fontSize: 10,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                        color: "#94a3b8",
                      }}
                    >
                      Eng Preview:{" "}
                      <strong style={{ color: "#38bdf8" }}>
                        {selectedPokerRule.target_id} ={" "}
                        {formatLiveValue(pokerEngineeringPreview)}
                      </strong>
                    </div>
                  )}
                </>
              )}
            </div>
          )}
        </div>
      )}
    </section>
  );
};
