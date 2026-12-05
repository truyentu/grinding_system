import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { EmbedHud } from "./components/EmbedHud.tsx";
import { GcodeDebuggerPanel } from "./components/GcodeDebuggerPanel.tsx";
import { MachineBuilderPanel } from "./components/MachineBuilderPanel.tsx";
import { MachineViewport3D } from "./components/MachineViewport3D.tsx";
import { M6ProcessPanel } from "./components/M6ProcessPanel.tsx";
import { MetrologyPanel } from "./components/MetrologyPanel.tsx";
import { OperatorHmiView } from "./components/OperatorHmiView.tsx";
import { PlcConfigEditorPanel } from "./components/PlcConfigEditorPanel.tsx";
import { PressbrakeStatusPanel } from "./components/PressbrakeStatusPanel.tsx";
import { Smc606BridgePanel } from "./components/Smc606BridgePanel.tsx";
import { ToolingManagerPanel } from "./components/ToolingManagerPanel.tsx";
import type {
  BuilderPickMode,
  CameraPreset,
  CollisionLevel,
  DecodedWorkpieceMesh,
  GizmoMode,
  GrinderCamSynthesizeRequestDTO,
  GrinderCamSynthesizeResponseDTO,
  GrinderCertificationReportDTO,
  GrinderCertificationRunRequestDTO,
  MachineManifestDTO,
  MachineSummary,
  ManifestMutationResponseDTO,
  MetrologyQueryDTO,
  MetrologyReportDTO,
  MetrologySliceMode,
  ShellVisibilityMode,
  SimStateFrame,
  StudioMode,
  SurfacePickHitDTO,
  TelemetryFrame,
  UpdateToolingResponseDTO,
  Vec3,
  WsServerJsonMessage,
  WsSimCommand,
} from "./types/sim.ts";
import { SHELL_VISIBILITY_MODES } from "./types/sim.ts";
import {
  ballFluteResultToMetrologyReport,
  fluteGulletResultToMetrologyReport,
  fluteResultToMetrologyReport,
  radialFluteResultToMetrologyReport,
} from "./utils/certificationHelpers.ts";
import {
  buildCollisionAlertMessage,
  buildErrorMessage,
  buildReadyMessage,
  computeCollisionAlertSignature,
  getCategoryDefaultFrameMode,
  parseEmbedQueryParams,
  parseInboundEmbedMessage,
  postToEmbedHost,
} from "./utils/embedBridge.ts";
import { shouldTriggerBreakpointPause } from "./utils/gcodeHelpers.ts";
import {
  CAMERA_PRESET_METADATA,
  COLLISION_LEVEL_STYLES,
  getHighestCollisionLevel,
  normalizeEventLevel,
} from "./utils/viewportHelpers.ts";
import { isM6MachineCategory } from "./utils/m6ProcessHelpers.ts";
import {
  type OperatorGrinderEndpointKind,
  parseOperatorLaunchParams,
} from "./utils/operatorHmiHelpers.ts";
import { decodeWorkpieceMeshBinary } from "./utils/workpieceMeshDecoder.ts";

type WsStatus = "connecting" | "connected" | "disconnected" | "error";

const SHELL_MODE_LABELS: Record<ShellVisibilityMode, string> = {
  SOLID: "SOLID",
  XRAY_GHOST: "X-RAY",
  HIDDEN: "HIDDEN",
};

const WS_BADGE_STYLE: Record<WsStatus, { bg: string; dot: string; text: string }> = {
  connected: { bg: "rgba(16, 185, 129, 0.16)", dot: "#10b981", text: "60Hz LIVE" },
  connecting: { bg: "rgba(245, 158, 11, 0.16)", dot: "#f59e0b", text: "CONNECTING" },
  disconnected: { bg: "rgba(148, 163, 184, 0.16)", dot: "#94a3b8", text: "OFFLINE" },
  error: { bg: "rgba(239, 68, 68, 0.18)", dot: "#ef4444", text: "WS ERROR" },
};

export const App: React.FC = () => {
  const embedConfig = useMemo(
    () => parseEmbedQueryParams(typeof window !== "undefined" ? window.location.search : ""),
    [],
  );
  const operatorLaunch = useMemo(
    () =>
      parseOperatorLaunchParams(
        typeof window !== "undefined" ? window.location.search : "",
      ),
    [],
  );

  const [machines, setMachines] = useState<MachineSummary[]>([]);
  const [manifest, setManifest] = useState<MachineManifestDTO | null>(null);
  const [simState, setSimState] = useState<SimStateFrame | null>(null);
  const [dynamicWorkpieceMesh, setDynamicWorkpieceMesh] =
    useState<DecodedWorkpieceMesh | null>(null);
  const [metrologyReport, setMetrologyReport] =
    useState<MetrologyReportDTO | null>(null);
  const [metrologyInspecting, setMetrologyInspecting] = useState(false);
  const [wsStatus, setWsStatus] = useState<WsStatus>("connecting");
  const [playing, setPlaying] = useState(false);
  const [errorBanner, setErrorBanner] = useState<string | null>(null);

  // Camera & Visibility display controls (rendering only; collision checks always active)
  const [cameraPreset, setCameraPreset] = useState<CameraPreset>(embedConfig.camera);
  const [cameraTriggerNonce, setCameraTriggerNonce] = useState(0);
  const [frameDisplayModeOverride, setFrameDisplayModeOverride] =
    useState<ShellVisibilityMode | null>(embedConfig.frameMode);
  const [showAopdLaserVolume, setShowAopdLaserVolume] = useState(true);
  const [showCollisionHighlights, setShowCollisionHighlights] = useState(true);

  // M4/M7/M18 Studio Mode (Operator HMI | Simulation | Machine Builder — never active when ?embed=true)
  const [studioMode, setStudioMode] = useState<StudioMode>(() =>
    embedConfig.embed ? "simulation" : operatorLaunch.initialStudioMode,
  );
  const [selectedJointId, setSelectedJointId] = useState<string | null>(null);
  const [gizmoMode, setGizmoMode] = useState<GizmoMode>("translate");
  const [keepWorldPose, setKeepWorldPose] = useState<boolean>(false);
  const [builderPickMode, setBuilderPickMode] = useState<BuilderPickMode>("none");
  const [measureP1, setMeasureP1] = useState<Vec3 | null>(null);
  const [measureP2, setMeasureP2] = useState<Vec3 | null>(null);
  const [pendingSurfacePick, setPendingSurfacePick] = useState<{
    seq: number;
    mode: BuilderPickMode;
    hit: SurfacePickHitDTO;
  } | null>(null);
  const [pendingPivotCommit, setPendingPivotCommit] = useState<{
    seq: number;
    jointId: string;
    originXyz: Vec3;
    originRpy: Vec3;
  } | null>(null);

  const [breakpoints, setBreakpoints] = useState<Set<number>>(() => new Set());
  const [certificationReport, setCertificationReport] =
    useState<GrinderCertificationReportDTO | null>(null);
  const [hasSynthesizedCam, setHasSynthesizedCam] = useState<boolean>(false);
  const [selectedCertFluteIndex, setSelectedCertFluteIndex] =
    useState<number>(1);
  const [selectedSliceMode, setSelectedSliceMode] =
    useState<MetrologySliceMode>("endface");
  const [selectedRadialZIndex, setSelectedRadialZIndex] = useState<number>(0);
  const [certifyingCam, setCertifyingCam] = useState<boolean>(false);
  const [synthesizingCam, setSynthesizingCam] = useState<boolean>(false);
  const quickCertifyTriggerRef = useRef<(() => Promise<void>) | null>(null);

  const wsRef = useRef<WebSocket | null>(null);
  const builderSeqRef = useRef<number>(0);
  const selectedMachineIdRef = useRef<string | null>(
    embedConfig.machine ?? operatorLaunch.machine,
  );
  const simStateRef = useRef<SimStateFrame | null>(null);
  const manifestRef = useRef<MachineManifestDTO | null>(null);
  const frameModeOverrideRef = useRef<ShellVisibilityMode | null>(embedConfig.frameMode);
  const showAopdRef = useRef<boolean>(showAopdLaserVolume);
  const showHighlightsRef = useRef<boolean>(showCollisionHighlights);
  const breakpointsRef = useRef<Set<number>>(breakpoints);
  const playingRef = useRef<boolean>(playing);
  const prevGcodeLineRef = useRef<number | null>(null);
  const lastSyncedToolRef = useRef<{ machineId: string; toolId: string | null } | null>(null);
  const lastReadyMachineRef = useRef<string | null>(null);
  const lastAlertSigRef = useRef<string | null>(null);
  const hadPreviousAlertRef = useRef<boolean>(false);
  const telemetryRequestSeqRef = useRef<number>(0);
  const telemetryAppliedSeqRef = useRef<number>(0);

  simStateRef.current = simState;
  manifestRef.current = manifest;
  frameModeOverrideRef.current = frameDisplayModeOverride;
  showAopdRef.current = showAopdLaserVolume;
  showHighlightsRef.current = showCollisionHighlights;
  breakpointsRef.current = breakpoints;
  playingRef.current = playing;

  const emitHostError = useCallback((code: string, message: string) => {
    setErrorBanner(`${code}: ${message}`);
    postToEmbedHost(buildErrorMessage(code, message));
  }, []);

  const sendWsCommand = useCallback((cmd: WsSimCommand): boolean => {
    const ws = wsRef.current;
    if (!ws || ws.readyState !== WebSocket.OPEN) {
      return false;
    }
    ws.send(JSON.stringify(cmd));
    return true;
  }, []);

  const syncVisibilityToBackend = useCallback(
    (
      mode: ShellVisibilityMode,
      aopdVisible: boolean,
      highlightsVisible: boolean,
    ) => {
      sendWsCommand({
        cmd: "set_visibility_state",
        frameDisplayMode: mode,
        showAopdLaserVolume: aopdVisible,
        showCollisionHighlights: highlightsVisible,
      });
    },
    [sendWsCommand],
  );

  const loadMachinePackage = useCallback(
    async (machineId: string, notifyBackend: boolean): Promise<boolean> => {
      try {
        const res = await fetch(`/api/machines/${encodeURIComponent(machineId)}`);
        if (!res.ok) {
          emitHostError(
            "MACHINE_NOT_FOUND",
            `Failed to fetch manifest for '${machineId}' (HTTP ${res.status}).`,
          );
          return false;
        }
        const dto: MachineManifestDTO = await res.json();
        setErrorBanner(null);
        playingRef.current = false;
        setPlaying(false);
        prevGcodeLineRef.current = null;
        lastSyncedToolRef.current = null;
        setBreakpoints(new Set());
        setDynamicWorkpieceMesh(null);
        setMetrologyReport(null);
        setMetrologyInspecting(false);
        setCertificationReport(null);
        setHasSynthesizedCam(false);
        setSelectedCertFluteIndex(1);
        setCertifyingCam(false);
        setSynthesizingCam(false);
        setBuilderPickMode("none");
        setMeasureP1(null);
        setMeasureP2(null);
        selectedMachineIdRef.current = dto.machine_id;
        telemetryAppliedSeqRef.current = telemetryRequestSeqRef.current;
        setManifest(dto);
        setSelectedJointId(dto.joints[0]?.id ?? null);

        if (
          !embedConfig.cameraSpecified &&
          dto.runtime_options?.default_camera_preset
        ) {
          setCameraPreset(dto.runtime_options.default_camera_preset);
          setCameraTriggerNonce((n) => n + 1);
        }

        if (notifyBackend || simStateRef.current?.machine_id !== dto.machine_id) {
          sendWsCommand({ cmd: "select_machine", machine_id: dto.machine_id });
        }
        return true;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        emitHostError("MANIFEST_FETCH_ERROR", message);
        return false;
      }
    },
    [embedConfig.cameraSpecified, emitHostError, sendWsCommand],
  );

  // 1. Initial REST discovery of available machines
  useEffect(() => {
    let cancelled = false;

    const bootstrap = async () => {
      try {
        const res = await fetch("/api/machines");
        if (!res.ok) {
          if (!cancelled) {
            emitHostError(
              "API_UNAVAILABLE",
              `GET /api/machines returned HTTP ${res.status}.`,
            );
          }
          return;
        }
        const list: MachineSummary[] = await res.json();
        if (cancelled) return;
        setMachines(list);

        const requestedMachine = embedConfig.machine ?? operatorLaunch.machine;
        if (requestedMachine) {
          const loaded = await loadMachinePackage(requestedMachine, true);
          if (!loaded && list.length > 0 && !cancelled) {
            await loadMachinePackage(list[0].machine_id, true);
          }
        } else if (list.length > 0) {
          await loadMachinePackage(list[0].machine_id, false);
        }
      } catch (err) {
        if (!cancelled) {
          const msg = err instanceof Error ? err.message : String(err);
          emitHostError("API_NETWORK_ERROR", msg);
        }
      }
    };

    void bootstrap();
    return () => {
      cancelled = true;
    };
  }, [embedConfig.machine, emitHostError, loadMachinePackage, operatorLaunch.machine]);

  // 2. WebSocket /ws/sim 60 Hz connection with graceful auto-reconnect
  useEffect(() => {
    let disposed = false;
    let reconnectTimer: number | null = null;
    let retryDelayMs = 1500;

    const connect = () => {
      if (disposed) return;
      setWsStatus("connecting");
      const proto = window.location.protocol === "https:" ? "wss" : "ws";
      const ws = new WebSocket(`${proto}://${window.location.host}/ws/sim`);
      ws.binaryType = "arraybuffer";
      wsRef.current = ws;

      ws.onopen = () => {
        if (disposed) return;
        retryDelayMs = 1500;
        setWsStatus("connected");
        setErrorBanner(null);

        if (selectedMachineIdRef.current) {
          ws.send(
            JSON.stringify({
              cmd: "select_machine",
              machine_id: selectedMachineIdRef.current,
            } satisfies WsSimCommand),
          );
        }

        if (frameModeOverrideRef.current !== null) {
          ws.send(
            JSON.stringify({
              cmd: "set_visibility_state",
              frameDisplayMode: frameModeOverrideRef.current,
              showAopdLaserVolume: showAopdRef.current,
              showCollisionHighlights: showHighlightsRef.current,
            } satisfies WsSimCommand),
          );
        }
      };

      ws.onmessage = (ev) => {
        if (disposed) return;

        // M3 Binary Workpiece Mesh Delta Stream (0x01, 10-20 Hz) — isolated from 60 Hz JSON pose frames
        if (ev.data instanceof ArrayBuffer) {
          try {
            const decoded = decodeWorkpieceMeshBinary(ev.data);
            setDynamicWorkpieceMesh(decoded);
          } catch (err) {
            const msg = err instanceof Error ? err.message : String(err);
            emitHostError("WS_MESH_DECODE_ERROR", msg);
          }
          return;
        }

        if (typeof Blob !== "undefined" && ev.data instanceof Blob) {
          void ev.data
            .arrayBuffer()
            .then((buf) => {
              if (disposed) return;
              try {
                const decoded = decodeWorkpieceMeshBinary(buf);
                setDynamicWorkpieceMesh(decoded);
              } catch (err) {
                const msg = err instanceof Error ? err.message : String(err);
                emitHostError("WS_MESH_DECODE_ERROR", msg);
              }
            })
            .catch((err) => {
              if (disposed) return;
              const msg = err instanceof Error ? err.message : String(err);
              emitHostError("WS_MESH_DECODE_ERROR", msg);
            });
          return;
        }

        try {
          const parsed = JSON.parse(String(ev.data)) as WsServerJsonMessage;
          if (!parsed || typeof parsed !== "object") return;

          if (parsed.type === "sim_state") {
            const matchesMachine =
              !selectedMachineIdRef.current ||
              parsed.machine_id === selectedMachineIdRef.current;

            if (matchesMachine) {
              const currGcodeLine =
                typeof parsed.gcode_line === "number" &&
                Number.isFinite(parsed.gcode_line)
                  ? Math.trunc(parsed.gcode_line)
                  : null;

              if (
                shouldTriggerBreakpointPause(
                  prevGcodeLineRef.current,
                  currGcodeLine,
                  breakpointsRef.current,
                  playingRef.current,
                )
              ) {
                playingRef.current = false;
                setPlaying(false);
                if (ws.readyState === WebSocket.OPEN) {
                  ws.send(JSON.stringify({ cmd: "pause" } satisfies WsSimCommand));
                }
              }
              prevGcodeLineRef.current = currGcodeLine;
            }

            setSimState(parsed);
            if (
              parsed.has_fatal_crash ||
              (parsed.total_frames > 0 &&
                parsed.frame_index >= parsed.total_frames - 1)
            ) {
              playingRef.current = false;
              setPlaying(false);
            }
          } else if (parsed.type === "metrology_report") {
            if (
              !selectedMachineIdRef.current ||
              parsed.machine_id === selectedMachineIdRef.current
            ) {
              setMetrologyReport(parsed.report);
              setMetrologyInspecting(false);
            }
          }
        } catch (err) {
          const msg = err instanceof Error ? err.message : String(err);
          emitHostError("WS_FRAME_PARSE_ERROR", msg);
        }
      };

      ws.onerror = () => {
        if (disposed) return;
        setWsStatus("error");
      };

      ws.onclose = () => {
        if (disposed) return;
        setWsStatus("disconnected");
        playingRef.current = false;
        setPlaying(false);
        setMetrologyInspecting(false);
        reconnectTimer = window.setTimeout(() => {
          retryDelayMs = Math.min(5000, Math.round(retryDelayMs * 1.5));
          connect();
        }, retryDelayMs);
      };
    };

    connect();

    return () => {
      disposed = true;
      if (reconnectTimer !== null) {
        window.clearTimeout(reconnectTimer);
      }
      if (wsRef.current) {
        wsRef.current.close();
        wsRef.current = null;
      }
    };
  }, [emitHostError]);

  // 3. Emit outbound `sim:ready` once per loaded machine package
  useEffect(() => {
    if (!manifest) return;
    if (lastReadyMachineRef.current === manifest.machine_id) return;
    lastReadyMachineRef.current = manifest.machine_id;
    postToEmbedHost(buildReadyMessage(manifest.machine_id, manifest.world_up));
  }, [manifest]);

  // 4. Emit deduplicated outbound `sim:collision_alert` on alert state transitions
  const activeSimState = useMemo(() => {
    if (!simState) return null;
    if (manifest && simState.machine_id !== manifest.machine_id) {
      return null;
    }
    return simState;
  }, [simState, manifest]);

  useEffect(() => {
    if (!activeSimState) return;
    const hasAlert = activeSimState.has_fatal_crash || activeSimState.events.length > 0;
    const sig = computeCollisionAlertSignature(
      activeSimState.has_fatal_crash,
      activeSimState.events,
    );

    if (sig === lastAlertSigRef.current) return;
    if (!hasAlert && !hadPreviousAlertRef.current) {
      lastAlertSigRef.current = sig;
      return;
    }

    lastAlertSigRef.current = sig;
    hadPreviousAlertRef.current = hasAlert;
    postToEmbedHost(
      buildCollisionAlertMessage(
        activeSimState.has_fatal_crash,
        activeSimState.events,
      ),
    );
  }, [activeSimState]);

  // Reload machine manifest (incremented mesh_revision) when mid-program T<n> M6 swaps active tool
  useEffect(() => {
    if (!activeSimState) return;
    const machineId = activeSimState.machine_id;
    const nextToolId = activeSimState.active_tool_id ?? null;
    const prev = lastSyncedToolRef.current;

    if (
      prev &&
      prev.machineId === machineId &&
      nextToolId !== null &&
      prev.toolId !== nextToolId
    ) {
      let cancelled = false;
      void fetch(`/api/machines/${encodeURIComponent(machineId)}`)
        .then(async (res) => {
          if (!res.ok || cancelled) return;
          const dto = (await res.json()) as MachineManifestDTO;
          if (!cancelled && selectedMachineIdRef.current === dto.machine_id) {
            setManifest(dto);
          }
        })
        .catch(() => {
          // Ignore transient manifest refresh failures during playback
        });
      lastSyncedToolRef.current = { machineId, toolId: nextToolId };
      return () => {
        cancelled = true;
      };
    }

    lastSyncedToolRef.current = { machineId, toolId: nextToolId };
    return undefined;
  }, [activeSimState?.machine_id, activeSimState?.active_tool_id]);

  // 5. Handle inbound `window.postMessage` (channel: "machine_sim_studio")
  const handlePushTelemetry = useCallback(
    (telemetry: TelemetryFrame) => {
      const currentState = simStateRef.current;
      const currentManifest = manifestRef.current;
      const targetMachineId =
        currentManifest?.machine_id ?? selectedMachineIdRef.current;
      const allowedAxes = currentManifest
        ? new Set(Object.keys(currentManifest.axis_mapping))
        : null;

      const mergedAxes: Record<string, number> = {
        ...(currentState?.axes ?? {}),
      };
      let matchedAnyAxis = false;

      for (const sample of telemetry.axes) {
        const val =
          typeof sample.encoderMm === "number" && Number.isFinite(sample.encoderMm)
            ? sample.encoderMm
            : typeof sample.commandMm === "number" && Number.isFinite(sample.commandMm)
              ? sample.commandMm
              : null;
        if (val === null) {
          continue;
        }
        if (!allowedAxes || allowedAxes.has(sample.axisId)) {
          mergedAxes[sample.axisId] = val;
          matchedAnyAxis = true;
        }
      }

      // Apply zero-hop local preview overlay immediately for cycle_phase & pressbrake_state
      setSimState((prev) => {
        if (!prev) return prev;
        return {
          ...prev,
          axes: mergedAxes,
          cycle_phase: telemetry.cyclePhase,
          pressbrake_state: {
            ...(prev.pressbrake_state ?? {}),
            pedal: telemetry.pedal ?? "Released",
            safety_sto_latched: telemetry.safetyStoLatched,
            y1_y2_skew_mm:
              typeof telemetry.y1Y2SkewMm === "number" &&
              Number.isFinite(telemetry.y1Y2SkewMm)
                ? telemetry.y1Y2SkewMm
                : 0,
            active_fault_codes: Array.isArray(telemetry.activeFaultCodes)
              ? telemetry.activeFaultCodes
              : [],
            sub_phase: telemetry.subPhase ?? null,
            trigger_mode: telemetry.triggerMode ?? "OperatorPedal",
            automation_handshake: telemetry.automationHandshake ?? null,
          },
        };
      });

      // Forward full TelemetryFrame v1.1 to backend REST endpoint when a machine is loaded
      // so full FK, E22 sheet folding, link_scales, and E01..E26 collision alerts propagate.
      if (targetMachineId) {
        const reqSeq = ++telemetryRequestSeqRef.current;
        void fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/telemetry`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(telemetry),
          },
        )
          .then(async (res) => {
            if (!res.ok) {
              if (matchedAnyAxis) {
                sendWsCommand({ cmd: "jog", axes: mergedAxes });
              }
              return;
            }
            const updated = (await res.json()) as SimStateFrame;
            if (
              updated &&
              typeof updated === "object" &&
              updated.type === "sim_state" &&
              reqSeq >= telemetryAppliedSeqRef.current &&
              selectedMachineIdRef.current === targetMachineId
            ) {
              telemetryAppliedSeqRef.current = reqSeq;
              setSimState(updated);
            }
          })
          .catch(() => {
            // Network errors are caught gracefully; fall back to WS jog preview if connected
            if (matchedAnyAxis) {
              sendWsCommand({ cmd: "jog", axes: mergedAxes });
            }
          });
      } else if (matchedAnyAxis) {
        sendWsCommand({ cmd: "jog", axes: mergedAxes });
      }
    },
    [sendWsCommand],
  );

  useEffect(() => {
    const onWindowMessage = (event: MessageEvent) => {
      const parsed = parseInboundEmbedMessage(event.data);
      if (parsed.status === "ignored") return;
      if (parsed.status === "invalid") {
        emitHostError(parsed.code, parsed.message);
        return;
      }

      const msg = parsed.message;
      switch (msg.type) {
        case "sim:set_camera":
          setCameraPreset(msg.payload.preset);
          setCameraTriggerNonce((n) => n + 1);
          break;

        case "sim:set_visibility": {
          const nextMode =
            msg.payload.frameDisplayMode ??
            frameModeOverrideRef.current ??
            getCategoryDefaultFrameMode(manifestRef.current?.machine_category);
          const nextAopd =
            msg.payload.showAopdLaserVolume ?? showAopdRef.current;
          const nextHighlights =
            msg.payload.showCollisionHighlights ?? showHighlightsRef.current;

          if (msg.payload.frameDisplayMode !== undefined) {
            setFrameDisplayModeOverride(msg.payload.frameDisplayMode);
          }
          if (msg.payload.showAopdLaserVolume !== undefined) {
            setShowAopdLaserVolume(msg.payload.showAopdLaserVolume);
          }
          if (msg.payload.showCollisionHighlights !== undefined) {
            setShowCollisionHighlights(msg.payload.showCollisionHighlights);
          }

          syncVisibilityToBackend(nextMode, nextAopd, nextHighlights);
          break;
        }

        case "sim:select_machine":
          void loadMachinePackage(msg.payload.machine_id, true);
          break;

        case "sim:push_telemetry":
          handlePushTelemetry(msg.payload);
          break;
      }
    };

    window.addEventListener("message", onWindowMessage);
    return () => window.removeEventListener("message", onWindowMessage);
  }, [
    emitHostError,
    handlePushTelemetry,
    loadMachinePackage,
    syncVisibilityToBackend,
  ]);

  // -------------------------------------------------------------------------
  // Interactive UI Handlers
  // -------------------------------------------------------------------------

  const handleSelectCamera = useCallback((preset: CameraPreset) => {
    setCameraPreset(preset);
    setCameraTriggerNonce((n) => n + 1);
  }, []);

  const handleSelectShellMode = useCallback(
    (mode: ShellVisibilityMode) => {
      setFrameDisplayModeOverride(mode);
      syncVisibilityToBackend(mode, showAopdLaserVolume, showCollisionHighlights);
    },
    [showAopdLaserVolume, showCollisionHighlights, syncVisibilityToBackend],
  );

  const handleResetShellModeAuto = useCallback(() => {
    setFrameDisplayModeOverride(null);
    const defaultMode = getCategoryDefaultFrameMode(manifest?.machine_category);
    syncVisibilityToBackend(
      defaultMode,
      showAopdLaserVolume,
      showCollisionHighlights,
    );
  }, [
    manifest?.machine_category,
    showAopdLaserVolume,
    showCollisionHighlights,
    syncVisibilityToBackend,
  ]);

  const handleToggleHighlights = useCallback(() => {
    const next = !showCollisionHighlights;
    setShowCollisionHighlights(next);
    const mode =
      frameDisplayModeOverride ??
      getCategoryDefaultFrameMode(manifest?.machine_category);
    syncVisibilityToBackend(mode, showAopdLaserVolume, next);
  }, [
    frameDisplayModeOverride,
    manifest?.machine_category,
    showAopdLaserVolume,
    showCollisionHighlights,
    syncVisibilityToBackend,
  ]);

  const handleToggleAopdVolume = useCallback(() => {
    const next = !showAopdLaserVolume;
    setShowAopdLaserVolume(next);
    const mode =
      frameDisplayModeOverride ??
      getCategoryDefaultFrameMode(manifest?.machine_category);
    syncVisibilityToBackend(mode, next, showCollisionHighlights);
  }, [
    frameDisplayModeOverride,
    manifest?.machine_category,
    showAopdLaserVolume,
    showCollisionHighlights,
    syncVisibilityToBackend,
  ]);

  const handleJog = useCallback(
    (axis: string, value: number) => {
      if (playing) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }
      const nextAxes = { ...(activeSimState?.axes ?? {}), [axis]: value };
      sendWsCommand({ cmd: "jog", axes: nextAxes });
    },
    [playing, sendWsCommand, activeSimState?.axes],
  );

  const handleToggleSpindle = useCallback(() => {
    sendWsCommand({
      cmd: "jog",
      axes: activeSimState?.axes ?? {},
      spindle_on: !activeSimState?.spindle_on,
    });
  }, [sendWsCommand, activeSimState?.axes, activeSimState?.spindle_on]);

  const handleHome = useCallback(() => {
    playingRef.current = false;
    prevGcodeLineRef.current = null;
    setPlaying(false);
    setMetrologyReport(null);
    setMetrologyInspecting(false);
    sendWsCommand({ cmd: "pause" });
    sendWsCommand({ cmd: "home" });
  }, [sendWsCommand]);

  const handleInspectMetrology = useCallback(
    (query: MetrologyQueryDTO) => {
      if (sendWsCommand({ cmd: "inspect_metrology", query })) {
        setMetrologyInspecting(true);
      }
    },
    [sendWsCommand],
  );

  const handleResetStock = useCallback(() => {
    setMetrologyReport(null);
    setMetrologyInspecting(false);
    setCertificationReport(null);
    setHasSynthesizedCam(false);
    sendWsCommand({ cmd: "reset_stock" });
  }, [sendWsCommand]);

  const handleRegisterQuickCertify = useCallback(
    (trigger: (() => Promise<void>) | null) => {
      quickCertifyTriggerRef.current = trigger;
    },
    [],
  );

  const handleRunCertification = useCallback(
    async (
      req: GrinderCertificationRunRequestDTO,
    ): Promise<GrinderCertificationReportDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setCertifyingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/certification/run`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("CERTIFICATION_FAILED", detail);
          return null;
        }

        const report = (await res.json()) as GrinderCertificationReportDTO;
        setCertificationReport(report);
        setHasSynthesizedCam(false);
        const firstFlute = report.flute_results[0] ?? null;
        setSelectedCertFluteIndex(firstFlute?.flute_index ?? 1);
        if (firstFlute) {
          setMetrologyReport(
            fluteResultToMetrologyReport(
              firstFlute,
              report.subtractive_summary,
            ),
          );
        }
        setMetrologyInspecting(false);

        if (report.active_wheel_tool_id) {
          void fetch(
            `/api/machines/${encodeURIComponent(targetMachineId)}`,
          ).then(async (mRes) => {
            if (!mRes.ok) return;
            const dto = (await mRes.json()) as MachineManifestDTO;
            if (selectedMachineIdRef.current === dto.machine_id) {
              setManifest(dto);
            }
          });
        }
        return report;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("CERTIFICATION_ERROR", msg);
        return null;
      } finally {
        setCertifyingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleSynthesizeCam = useCallback(
    async (
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setSynthesizingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/cam/synthesize-endface`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("CAM_SYNTHESIS_FAILED", detail);
          return null;
        }

        const synResp = (await res.json()) as GrinderCamSynthesizeResponseDTO;
        setCertificationReport(synResp);
        setHasSynthesizedCam(true);
        setSelectedSliceMode("endface");
        setSelectedRadialZIndex(0);
        const firstFlute = synResp.flute_results[0] ?? null;
        setSelectedCertFluteIndex(firstFlute?.flute_index ?? 1);
        if (firstFlute) {
          setMetrologyReport(
            fluteResultToMetrologyReport(
              firstFlute,
              synResp.subtractive_summary,
            ),
          );
        }
        setMetrologyInspecting(false);

        if (synResp.active_wheel_tool_id) {
          void fetch(
            `/api/machines/${encodeURIComponent(targetMachineId)}`,
          ).then(async (mRes) => {
            if (!mRes.ok) return;
            const dto = (await mRes.json()) as MachineManifestDTO;
            if (selectedMachineIdRef.current === dto.machine_id) {
              setManifest(dto);
            }
          });
        }
        return synResp;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("CAM_SYNTHESIS_ERROR", msg);
        return null;
      } finally {
        setSynthesizingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleSynthesizeHelicalCam = useCallback(
    async (
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setSynthesizingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/cam/synthesize-helical-regrind`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("HELICAL_CAM_SYNTHESIS_FAILED", detail);
          return null;
        }

        const synResp = (await res.json()) as GrinderCamSynthesizeResponseDTO;
        setCertificationReport(synResp);
        setHasSynthesizedCam(true);

        const radialSlices = synResp.radial_slice_results ?? [];
        if (radialSlices.length > 0 && synResp.flute_results.length === 0) {
          setSelectedSliceMode("radial_od");
          setSelectedRadialZIndex(0);
          const firstRFlute = radialSlices[0].flute_results[0] ?? null;
          setSelectedCertFluteIndex(firstRFlute?.flute_index ?? 1);
          if (firstRFlute) {
            setMetrologyReport(
              radialFluteResultToMetrologyReport(
                radialSlices[0],
                firstRFlute,
                synResp.subtractive_summary,
              ),
            );
          }
        } else {
          setSelectedSliceMode("endface");
          setSelectedRadialZIndex(0);
          const firstFlute = synResp.flute_results[0] ?? null;
          setSelectedCertFluteIndex(firstFlute?.flute_index ?? 1);
          if (firstFlute) {
            setMetrologyReport(
              fluteResultToMetrologyReport(
                firstFlute,
                synResp.subtractive_summary,
              ),
            );
          }
        }
        setMetrologyInspecting(false);

        if (synResp.active_wheel_tool_id) {
          void fetch(
            `/api/machines/${encodeURIComponent(targetMachineId)}`,
          ).then(async (mRes) => {
            if (!mRes.ok) return;
            const dto = (await mRes.json()) as MachineManifestDTO;
            if (selectedMachineIdRef.current === dto.machine_id) {
              setManifest(dto);
            }
          });
        }
        return synResp;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("HELICAL_CAM_SYNTHESIS_ERROR", msg);
        return null;
      } finally {
        setSynthesizingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleSynthesizeBallNoseCam = useCallback(
    async (
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setSynthesizingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/cam/synthesize-ballnose-5axis`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("BALLNOSE_CAM_SYNTHESIS_FAILED", detail);
          return null;
        }

        const synResp = (await res.json()) as GrinderCamSynthesizeResponseDTO;
        setCertificationReport(synResp);
        setHasSynthesizedCam(true);

        const ballFlutes = synResp.ball_nose_results ?? [];
        const radialSlices = synResp.radial_slice_results ?? [];
        if (ballFlutes.length > 0) {
          setSelectedSliceMode("ball_meridional");
          setSelectedRadialZIndex(0);
          const firstBFlute = ballFlutes[0];
          setSelectedCertFluteIndex(firstBFlute.flute_index);
          setMetrologyReport(
            ballFluteResultToMetrologyReport(
              firstBFlute,
              synResp.subtractive_summary,
            ),
          );
        } else if (radialSlices.length > 0) {
          setSelectedSliceMode("radial_od");
          setSelectedRadialZIndex(0);
          const firstRFlute = radialSlices[0].flute_results[0] ?? null;
          setSelectedCertFluteIndex(firstRFlute?.flute_index ?? 1);
          if (firstRFlute) {
            setMetrologyReport(
              radialFluteResultToMetrologyReport(
                radialSlices[0],
                firstRFlute,
                synResp.subtractive_summary,
              ),
            );
          }
        }
        setMetrologyInspecting(false);

        if (synResp.active_wheel_tool_id) {
          void fetch(
            `/api/machines/${encodeURIComponent(targetMachineId)}`,
          ).then(async (mRes) => {
            if (!mRes.ok) return;
            const dto = (await mRes.json()) as MachineManifestDTO;
            if (selectedMachineIdRef.current === dto.machine_id) {
              setManifest(dto);
            }
          });
        }
        return synResp;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("BALLNOSE_CAM_SYNTHESIS_ERROR", msg);
        return null;
      } finally {
        setSynthesizingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleSynthesizeFlutingFromSolidCam = useCallback(
    async (
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setSynthesizingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/cam/synthesize-fluting-from-solid`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("FLUTING_CAM_SYNTHESIS_FAILED", detail);
          return null;
        }

        const synResp = (await res.json()) as GrinderCamSynthesizeResponseDTO;
        setCertificationReport(synResp);
        setHasSynthesizedCam(true);

        const radialSlices = synResp.radial_slice_results ?? [];
        const hasGulletRake = radialSlices.some((s) =>
          s.flute_results.some(
            (f) =>
              f.measured_radial_rake_deg !== null &&
              f.measured_radial_rake_deg !== undefined,
          ),
        );
        if (radialSlices.length > 0 && hasGulletRake) {
          const gulletIdx = Math.max(
            0,
            radialSlices.findIndex((s) =>
              s.flute_results.some(
                (f) =>
                  f.measured_radial_rake_deg !== null &&
                  f.measured_radial_rake_deg !== undefined,
              ),
            ),
          );
          setSelectedSliceMode("flute_gullet");
          setSelectedRadialZIndex(gulletIdx);
          const activeSlice = radialSlices[gulletIdx];
          const firstGFlute = activeSlice?.flute_results[0] ?? null;
          setSelectedCertFluteIndex(firstGFlute?.flute_index ?? 1);
          if (activeSlice && firstGFlute) {
            setMetrologyReport(
              fluteGulletResultToMetrologyReport(
                activeSlice,
                firstGFlute,
                synResp.subtractive_summary,
              ),
            );
          }
        } else if (synResp.flute_results.length > 0) {
          setSelectedSliceMode("endface");
          setSelectedRadialZIndex(0);
          const firstFlute = synResp.flute_results[0];
          setSelectedCertFluteIndex(firstFlute.flute_index);
          setMetrologyReport(
            fluteResultToMetrologyReport(
              firstFlute,
              synResp.subtractive_summary,
            ),
          );
        }
        setMetrologyInspecting(false);

        if (synResp.active_wheel_tool_id) {
          void fetch(
            `/api/machines/${encodeURIComponent(targetMachineId)}`,
          ).then(async (mRes) => {
            if (!mRes.ok) return;
            const dto = (await mRes.json()) as MachineManifestDTO;
            if (selectedMachineIdRef.current === dto.machine_id) {
              setManifest(dto);
            }
          });
        }
        return synResp;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("FLUTING_CAM_SYNTHESIS_ERROR", msg);
        return null;
      } finally {
        setSynthesizingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleSynthesizeMrAe20DualWheelCam = useCallback(
    async (
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      const targetMachineId =
        manifestRef.current?.machine_id ?? selectedMachineIdRef.current;
      if (!targetMachineId) return null;

      if (playingRef.current) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }

      setSynthesizingCam(true);
      setErrorBanner(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(targetMachineId)}/cam/synthesize-mr-ae20-dualwheel`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              ...req,
              sync_to_session: true,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          let detail = `HTTP ${res.status}`;
          try {
            const parsedErr = (await res.json()) as { detail?: unknown };
            if (typeof parsedErr.detail === "string") {
              detail = parsedErr.detail;
            }
          } catch {
            // keep status fallback
          }
          emitHostError("DUALWHEEL_CAM_SYNTHESIS_FAILED", detail);
          return null;
        }

        const synResp = (await res.json()) as GrinderCamSynthesizeResponseDTO;
        setCertificationReport(synResp);
        setHasSynthesizedCam(true);
        const radialSlices = synResp.radial_slice_results ?? [];
        if (synResp.flute_results.length > 0) {
          setSelectedSliceMode("endface");
          setSelectedRadialZIndex(0);
          const firstFlute = synResp.flute_results[0];
          setSelectedCertFluteIndex(firstFlute.flute_index);
          setMetrologyReport(
            fluteResultToMetrologyReport(
              firstFlute,
              synResp.subtractive_summary,
            ),
          );
        } else if (radialSlices.length > 0) {
          setSelectedSliceMode("radial_od");
          setSelectedRadialZIndex(0);
          const firstRFlute = radialSlices[0].flute_results[0] ?? null;
          setSelectedCertFluteIndex(firstRFlute?.flute_index ?? 1);
          if (firstRFlute) {
            setMetrologyReport(
              radialFluteResultToMetrologyReport(
                radialSlices[0],
                firstRFlute,
                synResp.subtractive_summary,
              ),
            );
          }
        }
        setMetrologyInspecting(false);
        return synResp;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        emitHostError("DUALWHEEL_CAM_SYNTHESIS_ERROR", msg);
        return null;
      } finally {
        setSynthesizingCam(false);
      }
    },
    [emitHostError, sendWsCommand],
  );

  const handleCertifyActiveCam = useCallback(() => {
    if (quickCertifyTriggerRef.current) {
      void quickCertifyTriggerRef.current();
      return;
    }
    void handleRunCertification({
      workspace_sample_filename: "endface_grinding_10mm_4flute.nc",
      tool_recipe_id: "10mm_4flute_standard",
      datum_mode: "auto_probe_and_touch_off",
      sync_to_session: true,
      allow_live_hardware: false,
    });
  }, [handleRunCertification]);

  const handleSelectCertificationFlute = useCallback(
    (fluteIndex: number) => {
      setSelectedCertFluteIndex(fluteIndex);
      if (!certificationReport) return;
      if (selectedSliceMode === "ball_meridional") {
        const matchedB = (certificationReport.ball_nose_results ?? []).find(
          (f) => f.flute_index === fluteIndex,
        );
        if (matchedB) {
          setMetrologyReport(
            ballFluteResultToMetrologyReport(
              matchedB,
              certificationReport.subtractive_summary,
            ),
          );
          return;
        }
      }
      if (selectedSliceMode === "flute_gullet") {
        const rsList = certificationReport.radial_slice_results ?? [];
        const activeRs =
          rsList[Math.max(0, Math.min(rsList.length - 1, selectedRadialZIndex))];
        const matchedG = activeRs?.flute_results.find(
          (f) => f.flute_index === fluteIndex,
        );
        if (activeRs && matchedG) {
          setMetrologyReport(
            fluteGulletResultToMetrologyReport(
              activeRs,
              matchedG,
              certificationReport.subtractive_summary,
            ),
          );
          return;
        }
      }
      if (selectedSliceMode === "radial_od") {
        const rsList = certificationReport.radial_slice_results ?? [];
        const activeRs =
          rsList[Math.max(0, Math.min(rsList.length - 1, selectedRadialZIndex))];
        const matchedR = activeRs?.flute_results.find(
          (f) => f.flute_index === fluteIndex,
        );
        if (activeRs && matchedR) {
          setMetrologyReport(
            radialFluteResultToMetrologyReport(
              activeRs,
              matchedR,
              certificationReport.subtractive_summary,
            ),
          );
          return;
        }
      }
      const matched = certificationReport.flute_results.find(
        (f) => f.flute_index === fluteIndex,
      );
      if (matched) {
        setMetrologyReport(
          fluteResultToMetrologyReport(
            matched,
            certificationReport.subtractive_summary,
          ),
        );
      }
    },
    [certificationReport, selectedRadialZIndex, selectedSliceMode],
  );

  const handleSelectSliceMode = useCallback(
    (mode: MetrologySliceMode, radialZIndex = 0) => {
      setSelectedSliceMode(mode);
      setSelectedRadialZIndex(radialZIndex);
      if (!certificationReport) return;
      if (mode === "ball_meridional") {
        const bList = certificationReport.ball_nose_results ?? [];
        const matchedB =
          bList.find((f) => f.flute_index === selectedCertFluteIndex) ??
          bList[0];
        if (matchedB) {
          setMetrologyReport(
            ballFluteResultToMetrologyReport(
              matchedB,
              certificationReport.subtractive_summary,
            ),
          );
        }
        return;
      }
      if (mode === "flute_gullet") {
        const rsList = certificationReport.radial_slice_results ?? [];
        const activeRs =
          rsList[Math.max(0, Math.min(rsList.length - 1, radialZIndex))];
        const matchedG =
          activeRs?.flute_results.find(
            (f) => f.flute_index === selectedCertFluteIndex,
          ) ?? activeRs?.flute_results[0];
        if (activeRs && matchedG) {
          setMetrologyReport(
            fluteGulletResultToMetrologyReport(
              activeRs,
              matchedG,
              certificationReport.subtractive_summary,
            ),
          );
        }
        return;
      }
      if (mode === "radial_od") {
        const rsList = certificationReport.radial_slice_results ?? [];
        const activeRs =
          rsList[Math.max(0, Math.min(rsList.length - 1, radialZIndex))];
        const matchedR =
          activeRs?.flute_results.find(
            (f) => f.flute_index === selectedCertFluteIndex,
          ) ?? activeRs?.flute_results[0];
        if (activeRs && matchedR) {
          setMetrologyReport(
            radialFluteResultToMetrologyReport(
              activeRs,
              matchedR,
              certificationReport.subtractive_summary,
            ),
          );
        }
      } else {
        const matched =
          certificationReport.flute_results.find(
            (f) => f.flute_index === selectedCertFluteIndex,
          ) ?? certificationReport.flute_results[0];
        if (matched) {
          setMetrologyReport(
            fluteResultToMetrologyReport(
              matched,
              certificationReport.subtractive_summary,
            ),
          );
        }
      }
    },
    [certificationReport, selectedCertFluteIndex],
  );

  const handleTogglePlay = useCallback(() => {
    if (!activeSimState || activeSimState.total_frames === 0) return;
    if (playing) {
      playingRef.current = false;
      setPlaying(false);
      sendWsCommand({ cmd: "pause" });
    } else {
      if (
        activeSimState.has_fatal_crash ||
        activeSimState.frame_index >= activeSimState.total_frames - 1
      ) {
        prevGcodeLineRef.current = null;
        setMetrologyReport(null);
        setMetrologyInspecting(false);
        sendWsCommand({ cmd: "step_frame", frame_index: 0 });
      }
      playingRef.current = true;
      setPlaying(true);
      sendWsCommand({ cmd: "play" });
    }
  }, [playing, sendWsCommand, activeSimState]);

  const handlePlayCycleOnly = useCallback(() => {
    prevGcodeLineRef.current = null;
    sendWsCommand({ cmd: "step_frame", frame_index: 0 });
    playingRef.current = true;
    setPlaying(true);
    sendWsCommand({ cmd: "play" });
  }, [sendWsCommand]);

  const handlePauseCycleOnly = useCallback(() => {
    playingRef.current = false;
    setPlaying(false);
    sendWsCommand({ cmd: "pause" });
  }, [sendWsCommand]);

  const handleOperatorGrinderCamSynthesis = useCallback(
    async (
      endpointKind: OperatorGrinderEndpointKind,
      req: GrinderCamSynthesizeRequestDTO,
    ): Promise<GrinderCamSynthesizeResponseDTO | null> => {
      if (endpointKind === "mr_ae20_dualwheel") {
        return handleSynthesizeMrAe20DualWheelCam(req);
      }
      if (endpointKind === "helical_4axis") {
        return handleSynthesizeHelicalCam(req);
      }
      if (endpointKind === "endface_4axis") {
        return handleSynthesizeCam(req);
      }
      if (endpointKind === "ballnose_5axis") {
        return handleSynthesizeBallNoseCam(req);
      }
      return handleSynthesizeFlutingFromSolidCam(req);
    },
    [
      handleSynthesizeBallNoseCam,
      handleSynthesizeCam,
      handleSynthesizeFlutingFromSolidCam,
      handleSynthesizeHelicalCam,
      handleSynthesizeMrAe20DualWheelCam,
    ],
  );

  const handleStepFrame = useCallback(
    (nextIndex: number) => {
      if (!activeSimState || activeSimState.total_frames === 0) return;
      const clamped = Math.max(
        0,
        Math.min(activeSimState.total_frames - 1, nextIndex),
      );
      if (playing) {
        playingRef.current = false;
        setPlaying(false);
        sendWsCommand({ cmd: "pause" });
      }
      sendWsCommand({ cmd: "step_frame", frame_index: clamped });
    },
    [playing, sendWsCommand, activeSimState],
  );

  // M8 G-Code Synchronized Debugger & Tooling Manager Handlers
  const handleToggleBreakpoint = useCallback((lineNumber: number) => {
    setBreakpoints((prev) => {
      const next = new Set(prev);
      if (next.has(lineNumber)) {
        next.delete(lineNumber);
      } else {
        next.add(lineNumber);
      }
      return next;
    });
  }, []);

  const handleClearBreakpoints = useCallback(() => {
    setBreakpoints(new Set());
  }, []);

  const handleGcodeProgramLoaded = useCallback(() => {
    playingRef.current = false;
    prevGcodeLineRef.current = null;
    setPlaying(false);
    setMetrologyReport(null);
    setMetrologyInspecting(false);
  }, []);

  const handleToolingUpdated = useCallback(
    (response: UpdateToolingResponseDTO) => {
      if (
        selectedMachineIdRef.current &&
        response.machine_id !== selectedMachineIdRef.current
      ) {
        return;
      }
      const activePocket = response.tooling.active_pocket ?? null;
      const activeToolId = activePocket
        ? (response.tooling.pockets?.[activePocket] ?? null)
        : null;
      lastSyncedToolRef.current = {
        machineId: response.machine_id,
        toolId: activeToolId,
      };
      setManifest(response.manifest);
    },
    [],
  );

  // M4/M7 Visual Machine Builder Handlers (Full Studio Mode Only)
  const handleSwitchStudioMode = useCallback(
    (nextMode: StudioMode) => {
      if (nextMode === "builder") {
        if (playing) {
          playingRef.current = false;
          setPlaying(false);
          sendWsCommand({ cmd: "pause" });
        }
        const currentManifest = manifestRef.current;
        if (currentManifest && currentManifest.joints.length > 0) {
          setSelectedJointId((prev) =>
            prev && currentManifest.joints.some((j) => j.id === prev)
              ? prev
              : currentManifest.joints[0].id,
          );
        }
      } else {
        setBuilderPickMode("none");
      }
      setStudioMode(nextMode);
    },
    [playing, sendWsCommand],
  );

  const handleSurfacePick = useCallback(
    (hit: SurfacePickHitDTO) => {
      if (builderPickMode === "measure_p1") {
        setMeasureP1(hit.pointWorld);
        setMeasureP2(null);
        setBuilderPickMode("measure_p2");
        return;
      }
      if (builderPickMode === "measure_p2") {
        setMeasureP2(hit.pointWorld);
        setBuilderPickMode("none");
        return;
      }
      if (
        builderPickMode === "pick_joint_pivot" ||
        builderPickMode === "pick_tool_mount" ||
        builderPickMode === "pick_workpiece_mount"
      ) {
        const seq = ++builderSeqRef.current;
        setPendingSurfacePick({ seq, mode: builderPickMode, hit });
        setBuilderPickMode("none");
      }
    },
    [builderPickMode],
  );

  const handleJointPivotCommit = useCallback(
    (jointId: string, originXyz: Vec3, originRpy: Vec3) => {
      const seq = ++builderSeqRef.current;
      setPendingPivotCommit({ seq, jointId, originXyz, originRpy });
    },
    [],
  );

  const handleClearMeasurement = useCallback(() => {
    setMeasureP1(null);
    setMeasureP2(null);
  }, []);

  const handleJointOriginChange = useCallback(
    (jointId: string, originXyz: Vec3, originRpy: Vec3) => {
      setManifest((prev) => {
        if (!prev) return prev;
        return {
          ...prev,
          joints: prev.joints.map((j) =>
            j.id === jointId
              ? { ...j, origin_xyz: originXyz, origin_rpy: originRpy }
              : j,
          ),
        };
      });
      sendWsCommand({
        cmd: "update_joint_origin",
        joint_id: jointId,
        origin_xyz: originXyz,
        origin_rpy: originRpy,
      });
    },
    [sendWsCommand],
  );

  const upsertMachineSummary = useCallback((dto: MachineManifestDTO) => {
    const summary: MachineSummary = {
      machine_id: dto.machine_id,
      display_name: dto.display_name,
      world_up: dto.world_up,
      machine_category: dto.machine_category,
      axes: Object.keys(dto.axis_mapping),
    };
    setMachines((prev) => {
      const exists = prev.some((m) => m.machine_id === summary.machine_id);
      if (exists) {
        return prev.map((m) =>
          m.machine_id === summary.machine_id ? summary : m,
        );
      }
      return [...prev, summary];
    });
  }, []);

  const refreshMachinesList = useCallback(
    async (ensureManifest?: MachineManifestDTO) => {
      try {
        const res = await fetch("/api/machines");
        if (res.ok) {
          const list = (await res.json()) as MachineSummary[];
          if (
            ensureManifest &&
            !list.some((m) => m.machine_id === ensureManifest.machine_id)
          ) {
            list.push({
              machine_id: ensureManifest.machine_id,
              display_name: ensureManifest.display_name,
              world_up: ensureManifest.world_up,
              machine_category: ensureManifest.machine_category,
              axes: Object.keys(ensureManifest.axis_mapping),
            });
          }
          setMachines(list);
          return;
        }
      } catch {
        // Fallback to local summary upsert
      }
      if (ensureManifest) {
        upsertMachineSummary(ensureManifest);
      }
    },
    [upsertMachineSummary],
  );

  const handleManifestSaved = useCallback(
    (
      response: ManifestMutationResponseDTO,
      focusJointId?: string | null,
    ) => {
      const nextManifest = response.manifest;
      const machineChanged =
        selectedMachineIdRef.current !== nextManifest.machine_id;
      selectedMachineIdRef.current = nextManifest.machine_id;
      if (machineChanged) {
        setBuilderPickMode("none");
        setMeasureP1(null);
        setMeasureP2(null);
      }
      setManifest(nextManifest);
      setSelectedJointId((prev) => {
        if (
          focusJointId &&
          nextManifest.joints.some((j) => j.id === focusJointId)
        ) {
          return focusJointId;
        }
        if (prev && nextManifest.joints.some((j) => j.id === prev)) {
          return prev;
        }
        return nextManifest.joints[0]?.id ?? null;
      });
      const preservedAxes =
        !machineChanged && simStateRef.current?.axes
          ? { ...simStateRef.current.axes }
          : undefined;
      sendWsCommand({
        cmd: "select_machine",
        machine_id: nextManifest.machine_id,
        ...(preservedAxes ? { axes: preservedAxes } : {}),
      });
      void refreshMachinesList(nextManifest);
    },
    [refreshMachinesList, sendWsCommand],
  );

  const handleUrdfImported = useCallback(
    (response: ManifestMutationResponseDTO) => {
      const nextManifest = response.manifest;
      setErrorBanner(null);
      setPlaying(false);
      setDynamicWorkpieceMesh(null);
      setMetrologyReport(null);
      setMetrologyInspecting(false);
      setBuilderPickMode("none");
      setMeasureP1(null);
      setMeasureP2(null);
      selectedMachineIdRef.current = nextManifest.machine_id;
      setManifest(nextManifest);
      setSelectedJointId(nextManifest.joints[0]?.id ?? null);
      sendWsCommand({
        cmd: "select_machine",
        machine_id: nextManifest.machine_id,
      });
      void refreshMachinesList(nextManifest);
    },
    [refreshMachinesList, sendWsCommand],
  );

  const selectedJoint = useMemo(
    () => manifest?.joints.find((j) => j.id === selectedJointId) ?? null,
    [manifest, selectedJointId],
  );

  const pressbrakeSkewLimits = useMemo(() => {
    const gantryJoint = manifest?.joints.find(
      (j) => j.type === "dual_gantry_coupled",
    );
    const rawWarn = gantryJoint?.skew_warning_mm;
    const rawTrip = gantryJoint?.skew_trip_mm;
    const rawMaxTilt = gantryJoint?.max_tilt_mm;
    return {
      warningSkewMm:
        typeof rawWarn === "number" && Number.isFinite(rawWarn) && rawWarn > 0
          ? rawWarn
          : 0.3,
      tripSkewMm:
        typeof rawTrip === "number" && Number.isFinite(rawTrip) && rawTrip > 0
          ? rawTrip
          : 1.0,
      maxTiltMm:
        typeof rawMaxTilt === "number" &&
        Number.isFinite(rawMaxTilt) &&
        rawMaxTilt > 0
          ? rawMaxTilt
          : 1.5,
    };
  }, [manifest]);

  const machineAxisNames = useMemo(
    () => Object.keys(manifest?.axis_mapping ?? {}),
    [manifest],
  );

  const highestLevel: CollisionLevel | null = getHighestCollisionLevel(
    Boolean(activeSimState?.has_fatal_crash),
    activeSimState?.events,
  );
  const statusStyle = highestLevel ? COLLISION_LEVEL_STYLES[highestLevel] : null;
  const advisoryThreshold =
    manifest?.collision_rules?.advisory_threshold_mm ?? 5.0;
  const effectiveWorldUp = activeSimState?.world_up ?? manifest?.world_up ?? "+Z";
  const maxFrameIdx = Math.max(0, (activeSimState?.total_frames ?? 1) - 1);
  const wsBadge = WS_BADGE_STYLE[wsStatus];

  // -------------------------------------------------------------------------
  // Chrome-less Embedded Mode (?embed=true) — 100vw x 100vh
  // -------------------------------------------------------------------------
  if (embedConfig.embed) {
    return (
      <div
        style={{
          position: "relative",
          width: "100vw",
          height: "100vh",
          overflow: "hidden",
          background: "#0b1120",
        }}
      >
        {manifest ? (
          <MachineViewport3D
            machineId={manifest.machine_id}
            worldUp={effectiveWorldUp}
            machineCategory={manifest.machine_category}
            links={manifest.links}
            hasWorkpiece={manifest.has_workpiece}
            dynamicWorkpieceMesh={dynamicWorkpieceMesh}
            runtimeOptions={manifest.runtime_options}
            advisoryThresholdMm={advisoryThreshold}
            simState={activeSimState}
            cameraPreset={cameraPreset}
            cameraTriggerNonce={cameraTriggerNonce}
            frameDisplayModeOverride={frameDisplayModeOverride}
            showAopdLaserVolume={showAopdLaserVolume}
            showCollisionHighlights={showCollisionHighlights}
            onViewportError={emitHostError}
          />
        ) : (
          <div
            style={{
              width: "100%",
              height: "100%",
              display: "flex",
              alignItems: "center",
              justifyContent: "center",
              color: "#94a3b8",
              fontSize: 13,
            }}
          >
            {errorBanner ?? "Loading 3D Digital Twin..."}
          </div>
        )}

        {embedConfig.hud === "minimal" && (
          <EmbedHud
            machineName={manifest?.display_name ?? "MachineSim Studio"}
            worldUp={effectiveWorldUp}
            wsStatus={wsStatus}
            simState={activeSimState}
            cameraPreset={cameraPreset}
            activeShellMode={frameDisplayModeOverride}
            showCollisionHighlights={showCollisionHighlights}
            showAopdLaserVolume={showAopdLaserVolume}
            onSelectCamera={handleSelectCamera}
            onSelectShellMode={handleSelectShellMode}
            onToggleHighlights={handleToggleHighlights}
            onToggleAopdVolume={handleToggleAopdVolume}
          />
        )}
      </div>
    );
  }

  // -------------------------------------------------------------------------
  // M18 Configurable Shop-Floor Touch Operator HMI Mode (?mode=operator)
  // -------------------------------------------------------------------------
  if (studioMode === "operator") {
    return (
      <OperatorHmiView
        machines={machines}
        manifest={manifest}
        simState={activeSimState}
        dynamicWorkpieceMesh={dynamicWorkpieceMesh}
        metrologyReport={metrologyReport}
        certificationReport={certificationReport}
        hasSynthesizedCam={hasSynthesizedCam}
        selectedSliceMode={selectedSliceMode}
        selectedFluteIndex={selectedCertFluteIndex}
        wsStatus={wsStatus}
        playing={playing}
        synthesizingCam={synthesizingCam}
        cameraPreset={cameraPreset}
        cameraTriggerNonce={cameraTriggerNonce}
        frameDisplayModeOverride={frameDisplayModeOverride}
        showAopdLaserVolume={showAopdLaserVolume}
        showCollisionHighlights={showCollisionHighlights}
        advisoryThresholdMm={advisoryThreshold}
        initialLanguageOverride={operatorLaunch.language}
        initialLite2dOverride={operatorLaunch.lite2d}
        onChangeStudioMode={handleSwitchStudioMode}
        onSelectMachine={async (id) => {
          await loadMachinePackage(id, true);
        }}
        onSelectCamera={handleSelectCamera}
        onSelectShellMode={handleSelectShellMode}
        onSelectSliceMode={(mode) => handleSelectSliceMode(mode, 0)}
        onSelectFlute={handleSelectCertificationFlute}
        onSendWsCommand={sendWsCommand}
        onPlayCycle={handlePlayCycleOnly}
        onPauseCycle={handlePauseCycleOnly}
        onStepFrame={handleStepFrame}
        onRunGrinderCamSynthesis={handleOperatorGrinderCamSynthesis}
        onViewportError={emitHostError}
      />
    );
  }

  // -------------------------------------------------------------------------
  // Full Studio Mode (embed=false)
  // -------------------------------------------------------------------------
  return (
    <div
      style={{
        display: "grid",
        gridTemplateColumns: "360px 1fr",
        width: "100vw",
        height: "100vh",
        overflow: "hidden",
        background: "#0b1120",
      }}
    >
      {/* Left Industrial Studio Control Sidebar */}
      <aside
        style={{
          padding: 16,
          background: "#0f172a",
          borderRight: "1px solid #1e293b",
          overflowY: "auto",
          display: "flex",
          flexDirection: "column",
          gap: 14,
        }}
      >
        {/* Header & Connection Status */}
        <header style={{ display: "flex", flexDirection: "column", gap: 8 }}>
          <div
            style={{
              display: "flex",
              alignItems: "center",
              justifyContent: "space-between",
              gap: 8,
            }}
          >
            <div style={{ display: "flex", alignItems: "center", gap: 8 }}>
              <h1
                style={{
                  margin: 0,
                  fontSize: 17,
                  fontWeight: 700,
                  color: "#38bdf8",
                  letterSpacing: "-0.01em",
                }}
              >
                MachineSim Studio
              </h1>
              <span
                style={{
                  fontSize: 10,
                  fontWeight: 700,
                  padding: "2px 6px",
                  borderRadius: 4,
                  background: "#1e293b",
                  color: "#cbd5e1",
                }}
              >
                v1.1
              </span>
            </div>
            <span
              style={{
                display: "inline-flex",
                alignItems: "center",
                gap: 6,
                padding: "3px 8px",
                borderRadius: 999,
                background: wsBadge.bg,
                fontSize: 10,
                fontWeight: 700,
                color: "#f1f5f9",
              }}
            >
              <span
                style={{
                  width: 7,
                  height: 7,
                  borderRadius: "50%",
                  background: wsBadge.dot,
                }}
              />
              {wsBadge.text}
            </span>
          </div>

          {manifest && (
            <div style={{ display: "flex", gap: 6, flexWrap: "wrap" }}>
              <span
                style={{
                  fontSize: 11,
                  padding: "2px 7px",
                  borderRadius: 4,
                  background: "#1e293b",
                  color: "#38bdf8",
                  fontWeight: 600,
                }}
              >
                world_up: {effectiveWorldUp}
              </span>
              <span
                style={{
                  fontSize: 11,
                  padding: "2px 7px",
                  borderRadius: 4,
                  background: "#1e293b",
                  color: "#cbd5e1",
                }}
              >
                {manifest.machine_category}
              </span>
              <span
                style={{
                  fontSize: 11,
                  padding: "2px 7px",
                  borderRadius: 4,
                  background: "#1e293b",
                  color: "#94a3b8",
                }}
              >
                {Object.keys(manifest.axis_mapping).length} axes
              </span>
            </div>
          )}

          {/* M4/M18 Studio Mode Switch (Operator HMI | Simulation | Machine Builder) */}
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 4,
              padding: 3,
              borderRadius: 7,
              background: "#0b1120",
              border: "1px solid #1e293b",
            }}
          >
            {(
              [
                { id: "operator", label: "Operator HMI" },
                { id: "simulation", label: "Simulation" },
                { id: "builder", label: "Machine Builder" },
              ] as const
            ).map((tab) => {
              const active = studioMode === tab.id;
              return (
                <button
                  key={tab.id}
                  type="button"
                  onClick={() => handleSwitchStudioMode(tab.id)}
                  style={{
                    padding: "6px 8px",
                    borderRadius: 5,
                    border: active ? "1px solid #38bdf8" : "1px solid transparent",
                    background: active ? "#0284c7" : "transparent",
                    color: active ? "#ffffff" : "#94a3b8",
                    fontSize: 11.5,
                    fontWeight: 600,
                    cursor: "pointer",
                  }}
                >
                  {tab.label}
                </button>
              );
            })}
          </div>
        </header>

        {errorBanner && (
          <div
            style={{
              padding: "8px 10px",
              borderRadius: 6,
              background: "rgba(127, 29, 29, 0.7)",
              border: "1px solid #ef4444",
              fontSize: 11,
              color: "#fecaca",
              wordBreak: "break-word",
            }}
          >
            {errorBanner}
          </div>
        )}

        {/* Machine Package Selector */}
        <section>
          <label
            htmlFor="machine-selector"
            style={{
              display: "block",
              fontSize: 11,
              fontWeight: 600,
              textTransform: "uppercase",
              letterSpacing: "0.05em",
              color: "#94a3b8",
              marginBottom: 6,
            }}
          >
            Machine Package
          </label>
          <select
            id="machine-selector"
            value={manifest?.machine_id ?? ""}
            onChange={(e) => {
              if (e.target.value) {
                void loadMachinePackage(e.target.value, true);
              }
            }}
            style={{
              width: "100%",
              padding: "8px 10px",
              background: "#1e293b",
              color: "#f8fafc",
              border: "1px solid #334155",
              borderRadius: 6,
              fontSize: 13,
              cursor: "pointer",
            }}
          >
            {machines.map((m) => (
              <option key={m.machine_id} value={m.machine_id}>
                {m.display_name} ({m.world_up})
              </option>
            ))}
          </select>
        </section>

        {/* 4-Tier Safety & Collision Banner + Event Log */}
        <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
          <div
            className={highestLevel === "CRITICAL" ? "mss-pulse-critical" : undefined}
            style={{
              padding: "10px 12px",
              borderRadius: 8,
              background: statusStyle ? statusStyle.bgHex : "rgba(6, 78, 59, 0.78)",
              border: `1px solid ${statusStyle ? statusStyle.borderHex : "#10b981"}`,
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                fontWeight: 700,
                fontSize: 12,
                color: statusStyle ? statusStyle.textHex : "#d1fae5",
              }}
            >
              <span>
                {highestLevel === "CRITICAL"
                  ? "CRITICAL CRASH — MOTION HALTED"
                  : highestLevel === "GUARD_TRIP"
                    ? "GUARD / PROBE TRIPPED"
                    : highestLevel === "ADVISORY"
                      ? "ADVISORY WARNING"
                      : highestLevel === "PROCESS"
                        ? "ACTIVE PROCESS CONTACT"
                        : "SAFE — NO COLLISION"}
              </span>
              <span
                style={{
                  fontSize: 10,
                  padding: "1px 6px",
                  borderRadius: 4,
                  background: "rgba(15, 23, 42, 0.45)",
                }}
              >
                {activeSimState?.spindle_on ? "SPINDLE ON" : "SPINDLE OFF"}
              </span>
            </div>
            <div style={{ fontSize: 12, color: "#f1f5f9", marginTop: 4 }}>
              Phase: <strong>{activeSimState?.label ?? "-"}</strong>
              {activeSimState?.cycle_phase ? ` (${activeSimState.cycle_phase})` : ""}
            </div>
          </div>

          {activeSimState && activeSimState.events.length > 0 && (
            <div style={{ display: "flex", flexDirection: "column", gap: 5 }}>
              {activeSimState.events.map((ev, idx) => {
                const lvl = normalizeEventLevel(ev);
                const st = COLLISION_LEVEL_STYLES[lvl];
                return (
                  <div
                    key={`${ev.a}-${ev.b}-${lvl}-${idx}`}
                    style={{
                      padding: "6px 8px",
                      borderRadius: 6,
                      background: "#1e293b",
                      borderLeft: `3px solid ${st.hex}`,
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
                        gap: 6,
                      }}
                    >
                      <span style={{ fontWeight: 700, color: st.hex }}>
                        {st.label}
                      </span>
                      {typeof ev.overlap_volume_mm3 === "number" &&
                        ev.overlap_volume_mm3 > 0 && (
                          <span style={{ color: "#94a3b8", fontSize: 10 }}>
                            {ev.overlap_volume_mm3.toFixed(2)} mm³
                          </span>
                        )}
                    </div>
                    <div style={{ color: "#e2e8f0" }}>
                      {ev.a} ↔ {ev.b}
                    </div>
                    {ev.message && (
                      <div style={{ color: "#94a3b8", fontSize: 10 }}>
                        {ev.message}
                      </div>
                    )}
                  </div>
                );
              })}
            </div>
          )}
        </section>

        {/* Camera Presets (5 standardized v1.1 views) */}
        <section>
          <div
            style={{
              fontSize: 11,
              fontWeight: 600,
              textTransform: "uppercase",
              letterSpacing: "0.05em",
              color: "#94a3b8",
              marginBottom: 6,
            }}
          >
            Camera Presets
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 6,
            }}
          >
            {CAMERA_PRESET_METADATA.map((item) => {
              const active = cameraPreset === item.preset;
              return (
                <button
                  key={item.preset}
                  type="button"
                  onClick={() => handleSelectCamera(item.preset)}
                  title={`${item.preset}: ${item.description}`}
                  style={{
                    padding: "6px 6px",
                    borderRadius: 6,
                    border: active
                      ? "1px solid #38bdf8"
                      : "1px solid #334155",
                    background: active ? "#0284c7" : "#1e293b",
                    color: active ? "#ffffff" : "#cbd5e1",
                    fontSize: 11,
                    fontWeight: 600,
                    cursor: "pointer",
                    textAlign: "center",
                  }}
                >
                  {item.shortLabel}
                </button>
              );
            })}
          </div>
        </section>

        {/* Shell Visibility & Overlay Toggles */}
        <section>
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              marginBottom: 6,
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
              Shell / Hood Visibility
            </span>
            {frameDisplayModeOverride !== null && (
              <button
                type="button"
                onClick={handleResetShellModeAuto}
                style={{
                  background: "transparent",
                  border: "none",
                  color: "#38bdf8",
                  fontSize: 10,
                  cursor: "pointer",
                  padding: 0,
                }}
              >
                Reset Default
              </button>
            )}
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 6,
              marginBottom: 8,
            }}
          >
            {SHELL_VISIBILITY_MODES.map((mode) => {
              const active = frameDisplayModeOverride === mode;
              return (
                <button
                  key={mode}
                  type="button"
                  onClick={() => handleSelectShellMode(mode)}
                  style={{
                    padding: "6px 6px",
                    borderRadius: 6,
                    border: active
                      ? "1px solid #38bdf8"
                      : "1px solid #334155",
                    background: active ? "#0284c7" : "#1e293b",
                    color: active ? "#ffffff" : "#cbd5e1",
                    fontSize: 11,
                    fontWeight: 600,
                    cursor: "pointer",
                  }}
                >
                  {SHELL_MODE_LABELS[mode]}
                </button>
              );
            })}
          </div>
          <div style={{ display: "flex", gap: 12, fontSize: 11, color: "#cbd5e1" }}>
            <label
              style={{
                display: "inline-flex",
                alignItems: "center",
                gap: 5,
                cursor: "pointer",
              }}
            >
              <input
                type="checkbox"
                checked={showCollisionHighlights}
                onChange={handleToggleHighlights}
              />
              Highlights
            </label>
            <label
              style={{
                display: "inline-flex",
                alignItems: "center",
                gap: 5,
                cursor: "pointer",
              }}
            >
              <input
                type="checkbox"
                checked={showAopdLaserVolume}
                onChange={handleToggleAopdVolume}
              />
              AOPD Volume
            </label>
          </div>
          <div style={{ fontSize: 10, color: "#64748b", marginTop: 4 }}>
            Render-only visibility — collision checks remain 100% active.
          </div>
        </section>

        {studioMode === "builder" ? (
          manifest ? (
            <MachineBuilderPanel
              manifest={manifest}
              machines={machines}
              simState={activeSimState}
              wsConnected={wsStatus === "connected"}
              selectedJointId={selectedJointId}
              gizmoMode={gizmoMode}
              keepWorldPose={keepWorldPose}
              builderPickMode={builderPickMode}
              measureP1={measureP1}
              measureP2={measureP2}
              pendingSurfacePick={pendingSurfacePick}
              pendingPivotCommit={pendingPivotCommit}
              onSelectJoint={setSelectedJointId}
              onChangeGizmoMode={setGizmoMode}
              onChangeKeepWorldPose={setKeepWorldPose}
              onChangeBuilderPickMode={setBuilderPickMode}
              onClearMeasurement={handleClearMeasurement}
              onJointOriginChange={handleJointOriginChange}
              onManifestSaved={handleManifestSaved}
              onUrdfImported={handleUrdfImported}
            />
          ) : (
            <div style={{ fontSize: 11, color: "#64748b" }}>
              Waiting for machine manifest...
            </div>
          )
        ) : (
          <>
            {/* M5 Pressbrake 7-Axis Status Card (Studio Simulation Mode Only; hidden in ?embed=true) */}
            {manifest?.machine_category === "pressbrake" && (
              <PressbrakeStatusPanel
                simState={activeSimState}
                runtimeOptions={manifest.runtime_options}
                showAopdLaserVolume={showAopdLaserVolume}
                warningSkewMm={pressbrakeSkewLimits.warningSkewMm}
                tripSkewMm={pressbrakeSkewLimits.tripSkewMm}
                maxTiltMm={pressbrakeSkewLimits.maxTiltMm}
              />
            )}

            {/* M6 Multi-Machine Process Telemetry Panel (Laser Tube / Arc Welder / Spray Painter) */}
            {manifest && isM6MachineCategory(manifest.machine_category) && (
              <M6ProcessPanel
                machineCategory={manifest.machine_category}
                simState={activeSimState}
                wsConnected={wsStatus === "connected"}
                onResetStock={handleResetStock}
              />
            )}

            {/* M8 Multi-Dialect G-Code / ISO Synchronized Step Debugger */}
            {manifest && (
              <GcodeDebuggerPanel
                machineId={manifest.machine_id}
                machineCategory={manifest.machine_category}
                simState={activeSimState}
                wsConnected={wsStatus === "connected"}
                breakpoints={breakpoints}
                onToggleBreakpoint={handleToggleBreakpoint}
                onClearBreakpoints={handleClearBreakpoints}
                onStepFrame={handleStepFrame}
                onProgramLoaded={handleGcodeProgramLoaded}
                certifying={certifyingCam}
                synthesizing={synthesizingCam}
                onRunCertification={handleRunCertification}
                onSynthesizeCam={handleSynthesizeCam}
                onSynthesizeHelicalCam={handleSynthesizeHelicalCam}
                onSynthesizeBallNoseCam={handleSynthesizeBallNoseCam}
                onSynthesizeFlutingFromSolidCam={handleSynthesizeFlutingFromSolidCam}
                onSynthesizeMrAe20DualWheelCam={handleSynthesizeMrAe20DualWheelCam}
                onRegisterQuickCertify={handleRegisterQuickCertify}
              />
            )}

            {/* M8 Decoupled ToolSet & Tooling Pocket Manager */}
            {manifest && (
              <ToolingManagerPanel
                machineId={manifest.machine_id}
                machineCategory={manifest.machine_category}
                simState={activeSimState}
                onToolingUpdated={handleToolingUpdated}
              />
            )}

            {/* Manual Axis Jog Controls */}
            <section>
          <div
            style={{
              fontSize: 11,
              fontWeight: 600,
              textTransform: "uppercase",
              letterSpacing: "0.05em",
              color: "#94a3b8",
              marginBottom: 8,
            }}
          >
            Manual Axis Jog
          </div>
          {manifest &&
            Object.entries(manifest.axis_mapping).map(([axisName, jointId]) => {
              const j = manifest.joints.find((item) => item.id === jointId);
              const isRotary = j?.type === "revolute";
              const min = j?.limits ? j.limits[0] : isRotary ? -180 : -200;
              const max = j?.limits ? j.limits[1] : isRotary ? 180 : 200;
              const val = activeSimState?.axes[axisName] ?? j?.home ?? 0;
              const jogStep = max - min <= 10 ? 0.05 : 0.1;
              return (
                <div key={axisName} style={{ marginBottom: 9 }}>
                  <div
                    style={{
                      display: "flex",
                      justifyContent: "space-between",
                      fontSize: 12,
                      marginBottom: 2,
                    }}
                  >
                    <strong style={{ color: "#e2e8f0" }}>Axis {axisName}</strong>
                    <span
                      style={{
                        fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                        color: "#38bdf8",
                      }}
                    >
                      {val.toFixed(2)} {isRotary ? "deg" : "mm"}
                    </span>
                  </div>
                  <input
                    type="range"
                    aria-label={`Jog Axis ${axisName}`}
                    min={min}
                    max={max}
                    step={jogStep}
                    value={val}
                    onChange={(e) => handleJog(axisName, parseFloat(e.target.value))}
                    style={{ width: "100%" }}
                  />
                </div>
              );
            })}

          <div style={{ display: "flex", gap: 8, marginTop: 8 }}>
            <button
              type="button"
              onClick={handleToggleSpindle}
              style={{
                flex: 1,
                padding: "8px 10px",
                background: activeSimState?.spindle_on ? "#0284c7" : "#334155",
                color: "#ffffff",
                border: "none",
                borderRadius: 6,
                fontSize: 12,
                fontWeight: 600,
                cursor: "pointer",
              }}
            >
              Spindle: {activeSimState?.spindle_on ? "ON" : "OFF"}
            </button>
            <button
              type="button"
              onClick={handleHome}
              style={{
                padding: "8px 14px",
                background: "#475569",
                color: "#ffffff",
                border: "none",
                borderRadius: 6,
                fontSize: 12,
                fontWeight: 600,
                cursor: "pointer",
              }}
            >
              Home
            </button>
          </div>
        </section>

        {/* M3 Subtractive Edge Metrology & Live Stock Inspector (Studio Mode Only, non-pressbrake & non-M6) */}
        {manifest &&
          manifest.machine_category !== "pressbrake" &&
          !isM6MachineCategory(manifest.machine_category) &&
          (manifest.machine_category === "grinder" ||
            manifest.has_workpiece ||
            metrologyReport !== null ||
            dynamicWorkpieceMesh !== null) && (
            <MetrologyPanel
              machineId={manifest.machine_id}
              machineCategory={manifest.machine_category}
              wsConnected={wsStatus === "connected"}
              removedVolumeMm3={activeSimState?.stock_removed_volume_mm3}
              stockMeshVersion={activeSimState?.stock_mesh_version}
              dynamicWorkpieceMesh={dynamicWorkpieceMesh}
              metrologyReport={metrologyReport}
              inspecting={metrologyInspecting}
              onInspectMetrology={handleInspectMetrology}
              onResetStock={handleResetStock}
              certificationReport={certificationReport}
              hasSynthesizedCam={hasSynthesizedCam}
              selectedFluteIndex={selectedCertFluteIndex}
              selectedSliceMode={selectedSliceMode}
              selectedRadialZIndex={selectedRadialZIndex}
              certifying={certifyingCam}
              onCertifyActiveCam={handleCertifyActiveCam}
              onSelectCertificationFlute={handleSelectCertificationFlute}
              onSelectSliceMode={handleSelectSliceMode}
            />
          )}

        {/* M4 SMC606-IEC Live SIL/HIL Bridge Status Panel (Studio Mode Only) */}
        <Smc606BridgePanel activeMachineId={manifest?.machine_id ?? null} />

        {/* M9 Declarative PLC Variable Mapper (ConfigEditor) & ConnectionTester (Studio Mode Only) */}
        {manifest && (
          <PlcConfigEditorPanel
            machineId={manifest.machine_id}
            axisNames={machineAxisNames}
            simState={activeSimState}
          />
        )}

        {/* Watchlist Clearances */}
        <section>
          <div
            style={{
              fontSize: 11,
              fontWeight: 600,
              textTransform: "uppercase",
              letterSpacing: "0.05em",
              color: "#94a3b8",
              marginBottom: 6,
            }}
          >
            Watchlist Clearances
          </div>
          {activeSimState && activeSimState.clearances.length > 0 ? (
            <div style={{ display: "flex", flexDirection: "column", gap: 5 }}>
              {activeSimState.clearances.map((c, idx) => {
                const isClose = c.distance_mm < advisoryThreshold;
                return (
                  <div
                    key={`${c.a}-${c.b}-${idx}`}
                    style={{
                      display: "flex",
                      justifyContent: "space-between",
                      alignItems: "center",
                      fontSize: 11,
                      padding: "6px 8px",
                      background: "#1e293b",
                      borderRadius: 5,
                      borderLeft: `3px solid ${isClose ? "#ef4444" : "#eab308"}`,
                    }}
                  >
                    <span style={{ color: "#cbd5e1" }}>
                      {c.a} ↔ {c.b}
                    </span>
                    <strong
                      style={{
                        fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                        color: isClose ? "#f87171" : "#fde047",
                      }}
                    >
                      {c.distance_mm.toFixed(2)} mm
                    </strong>
                  </div>
                );
              })}
            </div>
          ) : (
            <div style={{ fontSize: 11, color: "#64748b" }}>
              No active clearance pairs.
            </div>
          )}
        </section>

        {/* Virtual Probe HighSpeedLatch (IN20) */}
        <section>
          <div
            style={{
              fontSize: 11,
              fontWeight: 600,
              textTransform: "uppercase",
              letterSpacing: "0.05em",
              color: "#94a3b8",
              marginBottom: 6,
            }}
          >
            Probe HighSpeedLatch ({activeSimState?.probe_latch?.plc_input ?? "IN20 / IN21"})
          </div>
          <div
            style={{
              fontSize: 11,
              padding: "8px 10px",
              background: "#1e293b",
              borderRadius: 6,
              border: activeSimState?.probe_latch
                ? `1px solid ${activeSimState.probe_latch.overtravel_exceeded ? "#ef4444" : "#a855f7"}`
                : "1px solid #334155",
            }}
          >
            {activeSimState?.probe_latch ? (
              <div style={{ display: "flex", flexDirection: "column", gap: 4 }}>
                <div
                  style={{
                    display: "flex",
                    justifyContent: "space-between",
                    fontWeight: 700,
                    color: activeSimState.probe_latch.overtravel_exceeded
                      ? "#f87171"
                      : "#c084fc",
                  }}
                >
                  <span>
                    {activeSimState.probe_latch.plc_input} TRIGGERED ({activeSimState.probe_latch.sensor_id})
                  </span>
                </div>
                <div
                  style={{
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                    color: "#e2e8f0",
                    fontSize: 10.5,
                  }}
                >
                  {Object.entries(activeSimState.probe_latch.latched_axes)
                    .map(([k, v]) => `${k}=${v.toFixed(3)}`)
                    .join("  ")}
                </div>
                <div style={{ color: "#94a3b8" }}>
                  Overtravel:{" "}
                  <strong
                    style={{
                      color: activeSimState.probe_latch.overtravel_exceeded
                        ? "#f87171"
                        : "#4ade80",
                    }}
                  >
                    {activeSimState.probe_latch.overtravel_mm.toFixed(3)} mm
                  </strong>
                  {activeSimState.probe_latch.overtravel_exceeded && (
                    <span style={{ color: "#f87171", fontWeight: 700 }}>
                      {" "}
                      [{activeSimState.probe_latch.fault_code ?? "SETTER_OVERTRAVEL_BROKEN"}]
                    </span>
                  )}
                </div>
              </div>
            ) : (
              <span style={{ color: "#64748b" }}>
                Probe standby — awaiting armed touch latch.
              </span>
            )}
          </div>
        </section>

        {/* Optional Pressbrake Telemetry Fallback (non-pressbrake category only) */}
        {manifest?.machine_category !== "pressbrake" &&
          activeSimState?.pressbrake_state && (
          <section>
            <div
              style={{
                fontSize: 11,
                fontWeight: 600,
                textTransform: "uppercase",
                letterSpacing: "0.05em",
                color: "#94a3b8",
                marginBottom: 6,
              }}
            >
              Pressbrake Telemetry
            </div>
            <div
              style={{
                fontSize: 11,
                padding: "8px 10px",
                background: "#1e293b",
                borderRadius: 6,
                display: "flex",
                flexDirection: "column",
                gap: 3,
              }}
            >
              <div>
                Pedal: <strong>{activeSimState.pressbrake_state.pedal ?? "-"}</strong>
              </div>
              {typeof activeSimState.pressbrake_state.y1_y2_skew_mm === "number" && (
                <div>
                  |Y1−Y2| Skew:{" "}
                  <strong
                    style={{
                      color:
                        Math.abs(activeSimState.pressbrake_state.y1_y2_skew_mm) > 1.0
                          ? "#f87171"
                          : Math.abs(activeSimState.pressbrake_state.y1_y2_skew_mm) > 0.3
                            ? "#fbbf24"
                            : "#4ade80",
                    }}
                  >
                    {activeSimState.pressbrake_state.y1_y2_skew_mm.toFixed(3)} mm
                  </strong>
                </div>
              )}
              <div>
                STO Latched:{" "}
                <strong>
                  {activeSimState.pressbrake_state.safety_sto_latched ? "YES" : "NO"}
                </strong>
              </div>
            </div>
          </section>
        )}
          </>
        )}
      </aside>

      {/* Right Main Area: 3D Viewport + Timeline Footer */}
      <main
        style={{
          display: "grid",
          gridTemplateRows: "1fr 64px",
          height: "100vh",
          minWidth: 0,
        }}
      >
        <div style={{ position: "relative", width: "100%", height: "100%", minHeight: 0 }}>
          {manifest ? (
            <MachineViewport3D
              machineId={manifest.machine_id}
              worldUp={effectiveWorldUp}
              machineCategory={manifest.machine_category}
              links={manifest.links}
              mounts={manifest.mounts}
              hasWorkpiece={manifest.has_workpiece}
              dynamicWorkpieceMesh={dynamicWorkpieceMesh}
              runtimeOptions={manifest.runtime_options}
              advisoryThresholdMm={advisoryThreshold}
              simState={activeSimState}
              cameraPreset={cameraPreset}
              cameraTriggerNonce={cameraTriggerNonce}
              frameDisplayModeOverride={frameDisplayModeOverride}
              showAopdLaserVolume={showAopdLaserVolume}
              showCollisionHighlights={showCollisionHighlights}
              builderMode={studioMode === "builder"}
              selectedJoint={studioMode === "builder" ? selectedJoint : null}
              gizmoMode={gizmoMode}
              builderPickMode={studioMode === "builder" ? builderPickMode : "none"}
              keepWorldPose={keepWorldPose}
              measureP1={studioMode === "builder" ? measureP1 : null}
              measureP2={studioMode === "builder" ? measureP2 : null}
              onJointOriginChange={handleJointOriginChange}
              onJointPivotCommit={handleJointPivotCommit}
              onSurfacePick={handleSurfacePick}
              onViewportError={emitHostError}
            />
          ) : (
            <div
              style={{
                width: "100%",
                height: "100%",
                display: "flex",
                alignItems: "center",
                justifyContent: "center",
                color: "#94a3b8",
                fontSize: 13,
              }}
            >
              Connecting to MachineSim Studio backend...
            </div>
          )}

          {/* Subtle Top-Right Viewport Readout */}
          <div
            style={{
              position: "absolute",
              top: 10,
              right: 12,
              pointerEvents: "none",
              display: "flex",
              gap: 6,
              fontSize: 11,
            }}
          >
            {studioMode === "builder" && (
              <span
                style={{
                  padding: "3px 8px",
                  borderRadius: 6,
                  background: "rgba(2, 132, 199, 0.85)",
                  border: "1px solid #38bdf8",
                  color: "#ffffff",
                  fontWeight: 700,
                }}
              >
                BUILDER · {keepWorldPose ? "PIVOT-ONLY" : "MOVE PART"} ·{" "}
                {gizmoMode.toUpperCase()}
              </span>
            )}
            {studioMode === "builder" && builderPickMode !== "none" && (
              <span
                style={{
                  padding: "3px 8px",
                  borderRadius: 6,
                  background: "rgba(161, 98, 7, 0.9)",
                  border: "1px solid #facc15",
                  color: "#fef08a",
                  fontWeight: 700,
                }}
              >
                {builderPickMode === "measure_p1"
                  ? "CLICK 3D: MEASURE P1"
                  : builderPickMode === "measure_p2"
                    ? "CLICK 3D: MEASURE P2"
                    : builderPickMode === "pick_joint_pivot"
                      ? "CLICK 3D: JOINT PIVOT"
                      : builderPickMode === "pick_tool_mount"
                        ? "CLICK 3D: TOOL TCP"
                        : "CLICK 3D: WORKPIECE DATUM"}
              </span>
            )}
            {typeof activeSimState?.stock_removed_volume_mm3 === "number" &&
              activeSimState.stock_removed_volume_mm3 > 0 && (
                <span
                  style={{
                    padding: "3px 8px",
                    borderRadius: 6,
                    background: "rgba(22, 78, 99, 0.85)",
                    border: "1px solid #06b6d4",
                    color: "#cffafe",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  Removed: {activeSimState.stock_removed_volume_mm3.toFixed(2)} mm³
                </span>
              )}
            <span
              style={{
                padding: "3px 8px",
                borderRadius: 6,
                background: "rgba(15, 23, 42, 0.78)",
                border: "1px solid #334155",
                color: "#cbd5e1",
              }}
            >
              Cam: {cameraPreset}
            </span>
            <span
              style={{
                padding: "3px 8px",
                borderRadius: 6,
                background: "rgba(15, 23, 42, 0.78)",
                border: "1px solid #334155",
                color: "#cbd5e1",
              }}
            >
              Shell: {frameDisplayModeOverride ?? "AUTO"}
            </span>
          </div>
        </div>

        {/* Timeline Playback Footer */}
        <footer
          style={{
            display: "flex",
            alignItems: "center",
            gap: 10,
            padding: "0 16px",
            background: "#0f172a",
            borderTop: "1px solid #1e293b",
          }}
        >
          <button
            type="button"
            disabled={!activeSimState || activeSimState.total_frames === 0}
            onClick={handleTogglePlay}
            style={{
              minWidth: 108,
              padding: "8px 14px",
              background:
                !activeSimState || activeSimState.total_frames === 0
                  ? "#334155"
                  : playing
                    ? "#f59e0b"
                    : "#0ea5e9",
              color: "#ffffff",
              border: "none",
              borderRadius: 6,
              cursor:
                !activeSimState || activeSimState.total_frames === 0
                  ? "not-allowed"
                  : "pointer",
              fontWeight: 600,
              fontSize: 12,
            }}
          >
            {playing ? "Pause" : "Play Cycle"}
          </button>

          <button
            type="button"
            disabled={!activeSimState || activeSimState.frame_index <= 0}
            onClick={() => handleStepFrame((activeSimState?.frame_index ?? 0) - 1)}
            title="Step Previous Frame"
            style={{
              padding: "7px 10px",
              background: "#1e293b",
              color: "#e2e8f0",
              border: "1px solid #334155",
              borderRadius: 6,
              cursor: "pointer",
              fontSize: 12,
            }}
          >
            ◀
          </button>
          <button
            type="button"
            disabled={!activeSimState || activeSimState.frame_index >= maxFrameIdx}
            onClick={() => handleStepFrame((activeSimState?.frame_index ?? 0) + 1)}
            title="Step Next Frame"
            style={{
              padding: "7px 10px",
              background: "#1e293b",
              color: "#e2e8f0",
              border: "1px solid #334155",
              borderRadius: 6,
              cursor: "pointer",
              fontSize: 12,
            }}
          >
            ▶
          </button>

          <input
            type="range"
            aria-label="Simulation Timeline Scrubber"
            min={0}
            max={maxFrameIdx}
            disabled={!activeSimState || activeSimState.total_frames === 0}
            value={activeSimState?.frame_index ?? 0}
            onChange={(e) => handleStepFrame(parseInt(e.target.value, 10))}
            style={{ flex: 1 }}
          />

          <div
            style={{
              minWidth: 145,
              textAlign: "right",
              fontSize: 12,
              fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
              color: "#cbd5e1",
            }}
          >
            Frame {activeSimState?.frame_index ?? 0} / {maxFrameIdx}
            {manifest?.default_cycle_summary && (
              <div style={{ fontSize: 10, color: "#64748b" }}>
                {manifest.default_cycle_summary.cycle_name}
              </div>
            )}
          </div>
        </footer>
      </main>
    </div>
  );
};
