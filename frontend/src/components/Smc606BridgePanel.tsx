import React, { useCallback, useEffect, useRef, useState } from "react";
import type {
  Smc606BridgeProtocol,
  Smc606BridgeStatusDTO,
  Smc606ConnectRequestDTO,
} from "../types/sim.ts";

export interface Smc606BridgePanelProps {
  activeMachineId?: string | null;
}

const DEFAULT_STATUS: Smc606BridgeStatusDTO = {
  connected: false,
  protocol: "modbus_tcp",
  host: "127.0.0.1",
  port: 502,
  hz: 50,
  allow_live_hardware: false,
  machine_id: null,
  cycle_count: 0,
  last_step_ms: 0,
  virtual_io: {
    IN20_Probe: false,
    EL_P: {},
    EL_N: {},
    group_stop_interlock: false,
  },
};

function isLoopbackHost(host: string): boolean {
  const normalized = host.trim().toLowerCase();
  return (
    normalized === "127.0.0.1" ||
    normalized === "localhost" ||
    normalized === "::1"
  );
}

async function extractErrorDetail(res: Response): Promise<string> {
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
    return text.slice(0, 240);
  } catch {
    return `HTTP ${res.status}`;
  }
}

function activeAxesList(flags: Record<string, boolean> | undefined): string[] {
  if (!flags) return [];
  return Object.entries(flags)
    .filter(([, active]) => Boolean(active))
    .map(([axis]) => axis);
}

export const Smc606BridgePanel: React.FC<Smc606BridgePanelProps> = ({
  activeMachineId = null,
}) => {
  const [status, setStatus] = useState<Smc606BridgeStatusDTO>(DEFAULT_STATUS);
  const [protocol, setProtocol] = useState<Smc606BridgeProtocol>("modbus_tcp");
  const [host, setHost] = useState("127.0.0.1");
  const [portInput, setPortInput] = useState("502");
  const [hzInput, setHzInput] = useState("50");
  const [allowLiveHardware, setAllowLiveHardware] = useState(false);
  const [busy, setBusy] = useState(false);
  const [errorText, setErrorText] = useState<string | null>(null);

  const inFlightRef = useRef(false);

  const fetchStatus = useCallback(
    async (signal?: AbortSignal, syncForm = false) => {
      if (inFlightRef.current) return;
      inFlightRef.current = true;
      try {
        const res = await fetch("/api/bridge/smc606/status", { signal });
        if (!res.ok) return;
        const data = (await res.json()) as Smc606BridgeStatusDTO;
        setStatus(data);
        if (syncForm && data.connected) {
          setProtocol(data.protocol);
          setHost(data.host);
          setPortInput(String(data.port));
          setHzInput(String(data.hz));
          setAllowLiveHardware(Boolean(data.allow_live_hardware));
        }
      } catch (err) {
        if (err instanceof DOMException && err.name === "AbortError") {
          return;
        }
      } finally {
        inFlightRef.current = false;
      }
    },
    [],
  );

  // Single status probe on mount (Studio mode only; component never mounts in ?embed=true)
  useEffect(() => {
    const controller = new AbortController();
    void fetchStatus(controller.signal, true);
    return () => {
      controller.abort();
    };
  }, [fetchStatus]);

  // Graceful polling strictly while connected; stops cleanly on disconnect or unmount
  useEffect(() => {
    if (!status.connected) return;
    const controller = new AbortController();
    const timer = window.setInterval(() => {
      void fetchStatus(controller.signal, false);
    }, 500);
    return () => {
      window.clearInterval(timer);
      controller.abort();
    };
  }, [status.connected, fetchStatus]);

  const handleProtocolChange = (next: Smc606BridgeProtocol) => {
    setProtocol(next);
    if (portInput === "502" || portInput === "5000") {
      setPortInput(next === "modbus_tcp" ? "502" : "5000");
    }
  };

  const handleToggleConnection = async () => {
    setBusy(true);
    setErrorText(null);
    try {
      if (status.connected) {
        const res = await fetch("/api/bridge/smc606/disconnect", {
          method: "POST",
        });
        if (!res.ok) {
          const detail = await extractErrorDetail(res);
          setErrorText(`Disconnect failed: ${detail}`);
          return;
        }
        const data = (await res.json()) as Smc606BridgeStatusDTO;
        setStatus(data);
        return;
      }

      const parsedPort = parseInt(portInput, 10);
      const parsedHz = parseFloat(hzInput);
      const safePort =
        Number.isFinite(parsedPort) && parsedPort > 0 && parsedPort <= 65535
          ? parsedPort
          : protocol === "modbus_tcp"
            ? 502
            : 5000;
      const safeHz =
        Number.isFinite(parsedHz) && parsedHz > 0 && parsedHz <= 250
          ? parsedHz
          : 50;

      const reqBody: Smc606ConnectRequestDTO = {
        protocol,
        host: host.trim() || "127.0.0.1",
        port: safePort,
        hz: safeHz,
        allow_live_hardware: allowLiveHardware,
        machine_id: activeMachineId ?? undefined,
      };

      const res = await fetch("/api/bridge/smc606/connect", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(reqBody),
      });
      if (!res.ok) {
        const detail = await extractErrorDetail(res);
        setErrorText(`Connect rejected (${res.status}): ${detail}`);
        return;
      }
      const data = (await res.json()) as Smc606BridgeStatusDTO;
      setStatus(data);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Bridge request failed: ${msg}`);
    } finally {
      setBusy(false);
    }
  };

  const elPActive = activeAxesList(status.virtual_io?.EL_P);
  const elNActive = activeAxesList(status.virtual_io?.EL_N);
  const probeActive = Boolean(status.virtual_io?.IN20_Probe);
  const groupStopActive = Boolean(status.virtual_io?.group_stop_interlock);
  const stepMs =
    typeof status.last_step_ms === "number" && Number.isFinite(status.last_step_ms)
      ? status.last_step_ms
      : 0;
  const nonLoopbackBlocked = !allowLiveHardware && !isLoopbackHost(host);

  const renderLed = (
    label: string,
    active: boolean,
    activeColor: string,
    activeBg: string,
    suffix?: string,
  ) => (
    <div
      style={{
        display: "flex",
        alignItems: "center",
        gap: 6,
        padding: "5px 7px",
        borderRadius: 5,
        background: active ? activeBg : "#0f172a",
        border: `1px solid ${active ? activeColor : "#334155"}`,
        fontSize: 10.5,
      }}
    >
      <span
        style={{
          width: 8,
          height: 8,
          borderRadius: "50%",
          background: active ? activeColor : "#334155",
          boxShadow: active ? `0 0 6px ${activeColor}` : "none",
          flexShrink: 0,
        }}
      />
      <span
        style={{
          fontWeight: 700,
          color: active ? "#f8fafc" : "#94a3b8",
          fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
        }}
      >
        {label}
      </span>
      {suffix && (
        <span
          style={{
            marginLeft: "auto",
            fontSize: 9.5,
            color: active ? "#fde68a" : "#64748b",
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
          }}
        >
          {suffix}
        </span>
      )}
    </div>
  );

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Header & Bridge Connection Pill */}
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
            fontSize: 11,
            fontWeight: 600,
            textTransform: "uppercase",
            letterSpacing: "0.05em",
            color: "#94a3b8",
          }}
        >
          SMC606-IEC SIL/HIL Bridge
        </span>
        <span
          style={{
            display: "inline-flex",
            alignItems: "center",
            gap: 5,
            fontSize: 10,
            fontWeight: 700,
            padding: "2px 7px",
            borderRadius: 999,
            background: status.connected
              ? "rgba(16, 185, 129, 0.18)"
              : "rgba(100, 116, 139, 0.2)",
            border: `1px solid ${status.connected ? "#10b981" : "#475569"}`,
            color: status.connected ? "#6ee7b7" : "#94a3b8",
          }}
        >
          <span
            style={{
              width: 6,
              height: 6,
              borderRadius: "50%",
              background: status.connected ? "#10b981" : "#64748b",
            }}
          />
          {status.connected ? "ONLINE" : "STANDBY"}
        </span>
      </div>

      {/* Main Card */}
      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${groupStopActive ? "#ef4444" : "#334155"}`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 8,
        }}
      >
        {/* Protocol Selector */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
          {(
            [
              { id: "modbus_tcp", label: "Modbus TCP 502" },
              { id: "raw_tcp", label: "Raw TCP 5000" },
            ] as const
          ).map((item) => {
            const active = protocol === item.id;
            return (
              <button
                key={item.id}
                type="button"
                disabled={status.connected || busy}
                onClick={() => handleProtocolChange(item.id)}
                style={{
                  padding: "5px 6px",
                  borderRadius: 5,
                  border: active ? "1px solid #38bdf8" : "1px solid #334155",
                  background: active ? "#0284c7" : "#0f172a",
                  color: active ? "#ffffff" : "#cbd5e1",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: status.connected || busy ? "not-allowed" : "pointer",
                  opacity: status.connected ? 0.75 : 1,
                }}
              >
                {item.label}
              </button>
            );
          })}
        </div>

        {/* Host / Port / Hz Grid */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1.5fr 0.85fr 0.75fr",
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
              disabled={status.connected || busy}
              value={host}
              onChange={(e) => setHost(e.target.value)}
              style={{
                width: "100%",
                boxSizing: "border-box",
                padding: "5px 6px",
                borderRadius: 5,
                border: `1px solid ${nonLoopbackBlocked ? "#f59e0b" : "#334155"}`,
                background: "#0f172a",
                color: "#f1f5f9",
                fontSize: 11,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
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
              min={1}
              max={65535}
              disabled={status.connected || busy}
              value={portInput}
              onChange={(e) => setPortInput(e.target.value)}
              style={{
                width: "100%",
                boxSizing: "border-box",
                padding: "5px 6px",
                borderRadius: 5,
                border: "1px solid #334155",
                background: "#0f172a",
                color: "#f1f5f9",
                fontSize: 11,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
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
            <span>Hz</span>
            <input
              type="number"
              min={1}
              max={250}
              step={5}
              disabled={status.connected || busy}
              value={hzInput}
              onChange={(e) => setHzInput(e.target.value)}
              style={{
                width: "100%",
                boxSizing: "border-box",
                padding: "5px 6px",
                borderRadius: 5,
                border: "1px solid #334155",
                background: "#0f172a",
                color: "#f1f5f9",
                fontSize: 11,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
              }}
            />
          </label>
        </div>

        {/* Loopback SIL Safety Guard Toggle */}
        <label
          style={{
            display: "flex",
            alignItems: "center",
            justifyContent: "space-between",
            gap: 6,
            padding: "5px 7px",
            borderRadius: 5,
            background: allowLiveHardware
              ? "rgba(245, 158, 11, 0.16)"
              : "#0f172a",
            border: `1px solid ${allowLiveHardware ? "#f59e0b" : "#334155"}`,
            fontSize: 10.5,
            color: allowLiveHardware ? "#fde68a" : "#94a3b8",
            cursor: status.connected || busy ? "not-allowed" : "pointer",
          }}
        >
          <span style={{ display: "inline-flex", alignItems: "center", gap: 5 }}>
            <input
              type="checkbox"
              disabled={status.connected || busy}
              checked={allowLiveHardware}
              onChange={(e) => setAllowLiveHardware(e.target.checked)}
            />
            Allow Live Hardware
          </span>
          <span style={{ fontSize: 9.5, fontWeight: 700 }}>
            {allowLiveHardware ? "HIL ARMED" : "SIL LOOPBACK"}
          </span>
        </label>

        {/* Connect / Disconnect Button */}
        <button
          type="button"
          disabled={busy}
          onClick={() => void handleToggleConnection()}
          style={{
            width: "100%",
            padding: "7px 10px",
            borderRadius: 6,
            border: "none",
            background: status.connected ? "#dc2626" : "#0284c7",
            color: "#ffffff",
            fontSize: 11.5,
            fontWeight: 600,
            cursor: busy ? "wait" : "pointer",
          }}
        >
          {busy
            ? status.connected
              ? "Disconnecting..."
              : "Connecting..."
            : status.connected
              ? "Disconnect SMC606 Bridge"
              : "Connect SMC606 Bridge"}
        </button>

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

        {/* Virtual I/O LED Grid */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 5,
          }}
        >
          {renderLed(
            "IN20_Probe",
            probeActive,
            "#c084fc",
            "rgba(88, 28, 135, 0.55)",
            probeActive ? "LATCH" : "IDLE",
          )}
          {renderLed(
            "GroupStop",
            groupStopActive,
            "#ef4444",
            "rgba(127, 29, 29, 0.65)",
            groupStopActive ? "TRIP" : "OK",
          )}
          {renderLed(
            "EL+",
            elPActive.length > 0,
            "#f59e0b",
            "rgba(120, 53, 15, 0.55)",
            elPActive.length > 0 ? elPActive.join(",") : "OK",
          )}
          {renderLed(
            "EL-",
            elNActive.length > 0,
            "#f59e0b",
            "rgba(120, 53, 15, 0.55)",
            elNActive.length > 0 ? elNActive.join(",") : "OK",
          )}
        </div>

        {/* Cycle Count & Core Step Latency */}
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
            padding: "5px 8px",
            borderRadius: 5,
            background: "#0f172a",
            border: "1px solid #334155",
            fontSize: 10.5,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            color: "#cbd5e1",
          }}
        >
          <span>Cycles: {status.cycle_count}</span>
          <span
            style={{
              color:
                !status.connected
                  ? "#64748b"
                  : stepMs <= 2.0
                    ? "#4ade80"
                    : "#fbbf24",
            }}
          >
            Step: {stepMs.toFixed(2)} ms
          </span>
        </div>
      </div>
    </section>
  );
};
