import React, { useMemo, useState } from "react";
import type {
  GenerateCommissioningResponseDTO,
  HmiModbusRegisterType,
  HmiQuickPresetDTO,
  OperatorHmiLanguage,
  OperatorHmiProfileDTO,
} from "../types/sim.ts";
import { HMI_MODBUS_REGISTER_TYPES } from "../types/sim.ts";
import {
  applyMaskedPinInputChange,
  buildCommissioningArtifactUrl,
  buildOperatorRegisterMapUrl,
  formatMcgs1Based,
  formatWeintek1Based,
  maskPinDisplay,
  parseAirCutOffsetOrFallback,
  resolveLocalizedLabel,
  validateOperatorHmiDraft,
} from "../utils/operatorHmiHelpers.ts";

export interface OperatorConfiguratorTabProps {
  machineId: string;
  profile: OperatorHmiProfileDTO;
  language: OperatorHmiLanguage;
  pinUnlocked: boolean;
  activePin: string;
  onRequestUnlockPin: () => void;
  onProfileSaved: (updated: OperatorHmiProfileDTO, newPin?: string) => void;
  commissioningResult: GenerateCommissioningResponseDTO | null;
  generatingCommissioning: boolean;
  onGenerateCommissioning: (opts: {
    linearJogMm: number;
    rotaryJogDeg: number;
    polarity: "NC" | "NO";
    includeAirCut: boolean;
    airCutZMm: number;
    airCutXMm: number;
  }) => Promise<void>;
}

export const OperatorConfiguratorTab: React.FC<OperatorConfiguratorTabProps> = ({
  machineId,
  profile,
  language,
  pinUnlocked,
  activePin,
  onRequestUnlockPin,
  onProfileSaved,
  commissioningResult,
  generatingCommissioning,
  onGenerateCommissioning,
}) => {
  const isVi = language === "vi";
  const [draft, setDraft] = useState<OperatorHmiProfileDTO>(() =>
    structuredClone(profile),
  );
  const [newPresetVi, setNewPresetVi] = useState("");
  const [newPresetEn, setNewPresetEn] = useState("");
  const [newPresetBadge, setNewPresetBadge] = useState("");
  const [newPinInput, setNewPinInput] = useState("");
  const [persistToDisk, setPersistToDisk] = useState(false);
  const [saving, setSaving] = useState(false);
  const [saveMessage, setSaveMessage] = useState<string | null>(null);
  const [saveError, setSaveError] = useState<string | null>(null);

  // Commissioning pack form state
  const [linJogInput, setLinJogInput] = useState("1.0");
  const [rotJogInput, setRotJogInput] = useState("5.0");
  const [polarity, setPolarity] = useState<"NC" | "NO">("NC");
  const [includeAirCut, setIncludeAirCut] = useState(false);
  const [airZInput, setAirZInput] = useState(
    String(profile.default_air_cut_z_offset_mm),
  );
  const [airXInput, setAirXInput] = useState(
    String(profile.default_air_cut_x_retract_mm),
  );

  React.useEffect(() => {
    setDraft(structuredClone(profile));
    setAirZInput(String(profile.default_air_cut_z_offset_mm));
    setAirXInput(String(profile.default_air_cut_x_retract_mm));
  }, [profile]);

  const draftCheck = useMemo(() => validateOperatorHmiDraft(draft), [draft]);

  if (!pinUnlocked) {
    return (
      <div
        style={{
          padding: 20,
          borderRadius: 10,
          background: "#0f172a",
          border: "1px solid #334155",
          display: "flex",
          flexDirection: "column",
          alignItems: "center",
          gap: 12,
          textAlign: "center",
        }}
      >
        <div style={{ fontSize: 16, fontWeight: 800, color: "#fbbf24" }}>
          {isVi
            ? "🔒 Khu Vực Kỹ Thuật Viên (Yêu Cầu Mở Khóa PIN)"
            : "🔒 Engineer Restricted Zone (PIN Required)"}
        </div>
        <div style={{ fontSize: 13, color: "#cbd5e1", maxWidth: 460 }}>
          {isVi
            ? "Trình cấu hình HMI Configurator, gán thanh ghi Modbus/IEEE Weintek/MCGS và gói nghiệm thu đấu dây tủ điện SMC604/606 được khóa bảo vệ bằng mã PIN Kỹ thuật viên."
            : "HMI Configurator, Weintek/MCGS Modbus/IEEE register mapping, and SMC604/606 cabinet commissioning self-test generation require Engineer PIN unlock."}
        </div>
        <button
          type="button"
          onClick={onRequestUnlockPin}
          style={{
            minHeight: 48,
            padding: "0 22px",
            borderRadius: 8,
            border: "1px solid #f59e0b",
            background: "#b45309",
            color: "#ffffff",
            fontSize: 14,
            fontWeight: 800,
            cursor: "pointer",
          }}
        >
          {isVi ? "Nhập Mã PIN Kỹ Thuật Viên" : "Unlock with Engineer PIN"}
        </button>
      </div>
    );
  }

  const handleTogglePresetVisible = (idx: number) => {
    setDraft((prev) => {
      const next = structuredClone(prev);
      next.quick_presets[idx].visible = !next.quick_presets[idx].visible;
      return next;
    });
  };

  const handleAddPreset = () => {
    const vi = newPresetVi.trim();
    const en = (newPresetEn.trim() || vi);
    if (!vi) return;
    const preset: HmiQuickPresetDTO = {
      preset_id: `custom_${Date.now()}`,
      label: { label_vi: vi, label_en: en },
      badge: newPresetBadge.trim() || "CUSTOM",
      visible: true,
      parameter_overrides: {},
    };
    setDraft((prev) => ({
      ...prev,
      quick_presets: [...prev.quick_presets, preset],
    }));
    setNewPresetVi("");
    setNewPresetEn("");
    setNewPresetBadge("");
  };

  const handleUpdateField = (
    gIdx: number,
    fIdx: number,
    patch: Partial<OperatorHmiProfileDTO["parameter_groups"][0]["fields"][0]>,
  ) => {
    setDraft((prev) => {
      const next = structuredClone(prev);
      next.parameter_groups[gIdx].fields[fIdx] = {
        ...next.parameter_groups[gIdx].fields[fIdx],
        ...patch,
      };
      return next;
    });
  };

  const handleSaveProfile = async () => {
    setSaveError(null);
    setSaveMessage(null);
    if (!draftCheck.valid) {
      setSaveError(draftCheck.errors[0]);
      return;
    }
    setSaving(true);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/operator-hmi`,
        {
          method: "PUT",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            profile: draft,
            engineer_pin: activePin,
            ...(newPinInput.trim() ? { new_engineer_pin: newPinInput.trim() } : {}),
            persist: persistToDisk,
          }),
        },
      );
      if (!res.ok) {
        const txt = await res.text();
        throw new Error(txt || `HTTP ${res.status}`);
      }
      const data = (await res.json()) as { profile: OperatorHmiProfileDTO };
      const rotatedPin = newPinInput.trim() || undefined;
      setNewPinInput("");
      setSaveMessage(
        isVi
          ? "Đã lưu cấu hình Operator HMI thành công!"
          : "Operator HMI configuration saved!",
      );
      onProfileSaved(data.profile, rotatedPin);
    } catch (err) {
      setSaveError(err instanceof Error ? err.message : String(err));
    } finally {
      setSaving(false);
    }
  };

  const handleResetDefault = async () => {
    setSaveError(null);
    setSaveMessage(null);
    setSaving(true);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/operator-hmi/reset-default`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ engineer_pin: activePin, persist: persistToDisk }),
        },
      );
      if (!res.ok) {
        const txt = await res.text();
        throw new Error(txt || `HTTP ${res.status}`);
      }
      const data = (await res.json()) as { profile: OperatorHmiProfileDTO };
      setSaveMessage(
        isVi ? "Đã khôi phục cấu hình mặc định!" : "Restored factory default HMI profile!",
      );
      onProfileSaved(data.profile);
    } catch (err) {
      setSaveError(err instanceof Error ? err.message : String(err));
    } finally {
      setSaving(false);
    }
  };

  return (
    <div style={{ display: "flex", flexDirection: "column", gap: 14 }}>
      {/* SECTION A: Weintek / MCGS Register Map & SMC604/606 Commissioning Self-Test Pack */}
      <section
        style={{
          padding: 12,
          borderRadius: 10,
          background: "#0f172a",
          border: "1px solid #1e293b",
          display: "flex",
          flexDirection: "column",
          gap: 10,
        }}
      >
        <div style={{ fontSize: 14, fontWeight: 800, color: "#38bdf8" }}>
          {isVi
            ? "1. Xuất Bảng Thanh Ghi Weintek / MCGS & Gói Nghiệm Thu Tủ Điện SMC604/606 (ReviewOnly=1)"
            : "1. Weintek / MCGS Register Map & SMC604/606 Cabinet Commissioning Pack (ReviewOnly=1)"}
        </div>

        <div style={{ display: "flex", flexWrap: "wrap", gap: 8 }}>
          {(["json", "csv", "markdown"] as const).map((fmt) => (
            <a
              key={fmt}
              href={buildOperatorRegisterMapUrl(machineId, fmt)}
              download
              style={{
                padding: "9px 12px",
                borderRadius: 7,
                background: "#1e293b",
                border: "1px solid #38bdf8",
                color: "#e0f2fe",
                fontSize: 12,
                fontWeight: 700,
                textDecoration: "none",
              }}
            >
              {isVi ? "Tải Bảng Thanh Ghi" : "Export Register Map"} .{fmt === "markdown" ? "md" : fmt}
            </a>
          ))}
        </div>

        <div
          style={{
            display: "grid",
            gridTemplateColumns: "repeat(auto-fit, minmax(135px, 1fr))",
            gap: 8,
            marginTop: 4,
          }}
        >
          <label style={{ fontSize: 11, color: "#cbd5e1" }}>
            {isVi ? "Nhích dương tuyến tính (mm)" : "Positive Linear Jog (mm)"}
            <input
              type="number"
              step="0.5"
              value={linJogInput}
              onChange={(e) => setLinJogInput(e.target.value)}
              style={{
                width: "100%",
                marginTop: 3,
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
              }}
            />
          </label>
          <label style={{ fontSize: 11, color: "#cbd5e1" }}>
            {isVi ? "Nhích dương trục quay (°)" : "Positive Rotary Jog (°)"}
            <input
              type="number"
              step="1"
              value={rotJogInput}
              onChange={(e) => setRotJogInput(e.target.value)}
              style={{
                width: "100%",
                marginTop: 3,
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
              }}
            />
          </label>
          <label style={{ fontSize: 11, color: "#cbd5e1" }}>
            {isVi ? "Cực tính cảm biến IN20/21" : "Sensor Wiring Polarity"}
            <select
              aria-label={isVi ? "Cực tính cảm biến IN20/21" : "Sensor Wiring Polarity"}
              value={polarity}
              onChange={(e) => setPolarity(e.target.value === "NO" ? "NO" : "NC")}
              style={{
                width: "100%",
                marginTop: 3,
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
              }}
            >
              <option value="NC">NC (Idle=1)</option>
              <option value="NO">NO (Idle=0)</option>
            </select>
          </label>
        </div>

        <label
          style={{
            display: "inline-flex",
            alignItems: "center",
            gap: 8,
            fontSize: 12,
            color: "#e2e8f0",
            cursor: "pointer",
          }}
        >
          <input
            type="checkbox"
            checked={includeAirCut}
            onChange={(e) => setIncludeAirCut(e.target.checked)}
          />
          {isVi
            ? "Kèm biên dịch gói Chạy Khan An Toàn (Air-Cut) từ chu trình CAM hiện hành"
            : "Also compile Safe Air-Cut Dry-Run from cached CAM cycle"}
        </label>

        {includeAirCut && (
          <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: 8 }}>
            <label style={{ fontSize: 11, color: "#cbd5e1" }}>
              Air-Cut +Z Offset (mm)
              <input
                type="number"
                step="1"
                value={airZInput}
                onChange={(e) => setAirZInput(e.target.value)}
                style={{
                  width: "100%",
                  marginTop: 3,
                  padding: "6px 8px",
                  borderRadius: 6,
                  border: "1px solid #334155",
                  background: "#090f1d",
                  color: "#f8fafc",
                }}
              />
            </label>
            <label style={{ fontSize: 11, color: "#cbd5e1" }}>
              Air-Cut -X Retract (mm)
              <input
                type="number"
                step="1"
                value={airXInput}
                onChange={(e) => setAirXInput(e.target.value)}
                style={{
                  width: "100%",
                  marginTop: 3,
                  padding: "6px 8px",
                  borderRadius: 6,
                  border: "1px solid #334155",
                  background: "#090f1d",
                  color: "#f8fafc",
                }}
              />
            </label>
          </div>
        )}

        <button
          type="button"
          disabled={generatingCommissioning}
          onClick={() =>
            void onGenerateCommissioning({
              linearJogMm: parseFloat(linJogInput) || 1.0,
              rotaryJogDeg: parseFloat(rotJogInput) || 5.0,
              polarity,
              includeAirCut,
              airCutZMm: parseAirCutOffsetOrFallback(
                airZInput,
                profile.default_air_cut_z_offset_mm,
              ),
              airCutXMm: parseAirCutOffsetOrFallback(
                airXInput,
                profile.default_air_cut_x_retract_mm,
              ),
            })
          }
          style={{
            minHeight: 46,
            padding: "0 16px",
            borderRadius: 8,
            border: "1px solid #10b981",
            background: "#059669",
            color: "#ffffff",
            fontSize: 13,
            fontWeight: 800,
            cursor: generatingCommissioning ? "wait" : "pointer",
          }}
        >
          {generatingCommissioning
            ? isVi
              ? "Đang sinh .bas & kiểm chứng SIL 127.0.0.1..."
              : "Generating .bas & running 127.0.0.1 SIL..."
            : isVi
              ? "Sinh Gói Nghiệm Thu Đấu Dây (.bas + Checklist, ReviewOnly=1)"
              : "Generate Commissioning Self-Test Pack (.bas + Checklist, ReviewOnly=1)"}
        </button>

        {commissioningResult && (
          <div
            style={{
              padding: 10,
              borderRadius: 8,
              background: "rgba(6, 78, 59, 0.35)",
              border: "1px solid #10b981",
              fontSize: 12,
              display: "flex",
              flexDirection: "column",
              gap: 6,
            }}
          >
            <div style={{ fontWeight: 800, color: "#6ee7b7" }}>
              {commissioningResult.commissioning_pack.controller_family} · ReviewOnly=
              {commissioningResult.review_only} ·{" "}
              {commissioningResult.commissioning_pack.sdk_export_count} SDK Symbols ·{" "}
              {commissioningResult.commissioning_pack.sil_qualification_status}
            </div>
            <div style={{ display: "flex", flexWrap: "wrap", gap: 6 }}>
              <a
                href={buildCommissioningArtifactUrl(machineId, "bas")}
                download
                style={{
                  padding: "6px 10px",
                  borderRadius: 6,
                  background: "#0f172a",
                  border: "1px solid #34d399",
                  color: "#d1fae5",
                  textDecoration: "none",
                  fontWeight: 700,
                }}
              >
                .bas (Self-Test)
              </a>
              <a
                href={buildCommissioningArtifactUrl(machineId, "checklist_md")}
                download
                style={{
                  padding: "6px 10px",
                  borderRadius: 6,
                  background: "#0f172a",
                  border: "1px solid #34d399",
                  color: "#d1fae5",
                  textDecoration: "none",
                  fontWeight: 700,
                }}
              >
                Checklist .md
              </a>
              <a
                href={buildCommissioningArtifactUrl(machineId, "checklist_json")}
                download
                style={{
                  padding: "6px 10px",
                  borderRadius: 6,
                  background: "#0f172a",
                  border: "1px solid #34d399",
                  color: "#d1fae5",
                  textDecoration: "none",
                  fontWeight: 700,
                }}
              >
                Checklist .json
              </a>
              {commissioningResult.air_cut_summary && (
                <>
                  <a
                    href={buildCommissioningArtifactUrl(machineId, "air_cut_nc")}
                    download
                    style={{
                      padding: "6px 10px",
                      borderRadius: 6,
                      background: "#0f172a",
                      border: "1px solid #38bdf8",
                      color: "#e0f2fe",
                      textDecoration: "none",
                      fontWeight: 700,
                    }}
                  >
                    Air-Cut .nc
                  </a>
                  <a
                    href={buildCommissioningArtifactUrl(machineId, "air_cut_bas")}
                    download
                    style={{
                      padding: "6px 10px",
                      borderRadius: 6,
                      background: "#0f172a",
                      border: "1px solid #38bdf8",
                      color: "#e0f2fe",
                      textDecoration: "none",
                      fontWeight: 700,
                    }}
                  >
                    Air-Cut .bas
                  </a>
                  {commissioningResult.air_cut_summary.has_pvt_package && (
                    <a
                      href={buildCommissioningArtifactUrl(machineId, "air_cut_pvt")}
                      download
                      style={{
                        padding: "6px 10px",
                        borderRadius: 6,
                        background: "#0f172a",
                        border: "1px solid #38bdf8",
                        color: "#e0f2fe",
                        textDecoration: "none",
                        fontWeight: 700,
                      }}
                    >
                      Air-Cut .pvt.json
                    </a>
                  )}
                </>
              )}
            </div>
          </div>
        )}
      </section>

      {/* SECTION B: HMI Configurator (Presets, Fields, PIN & Modbus Register Mapping) */}
      <section
        style={{
          padding: 12,
          borderRadius: 10,
          background: "#0f172a",
          border: "1px solid #1e293b",
          display: "flex",
          flexDirection: "column",
          gap: 12,
        }}
      >
        <div style={{ fontSize: 14, fontWeight: 800, color: "#f59e0b" }}>
          {isVi
            ? "2. HMI Configurator — Nút Chọn Nhanh, Giới Hạn Min/Max, Khóa PIN & Thanh Ghi Modbus"
            : "2. HMI Configurator — Presets, Min/Max Bounds, PIN Locks & Modbus Registers"}
        </div>

        {/* Preset Show/Hide & Add */}
        <div>
          <div style={{ fontSize: 12, fontWeight: 700, color: "#cbd5e1", marginBottom: 6 }}>
            {isVi ? "Lưới nút chọn nhanh (Quick Presets):" : "Quick Presets Visibility:"}
          </div>
          <div style={{ display: "flex", flexWrap: "wrap", gap: 6, marginBottom: 8 }}>
            {draft.quick_presets.map((p, idx) => (
              <button
                key={p.preset_id}
                type="button"
                onClick={() => handleTogglePresetVisible(idx)}
                style={{
                  padding: "6px 10px",
                  borderRadius: 6,
                  border: p.visible ? "1px solid #38bdf8" : "1px solid #475569",
                  background: p.visible ? "rgba(2, 132, 199, 0.25)" : "#1e293b",
                  color: p.visible ? "#f8fafc" : "#64748b",
                  fontSize: 11.5,
                  fontWeight: 700,
                  cursor: "pointer",
                }}
              >
                {p.visible ? "✓ " : "✕ "}
                {resolveLocalizedLabel(p.label, language)}
              </button>
            ))}
          </div>

          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(auto-fit, minmax(135px, 1fr))",
              gap: 6,
              minWidth: 0,
            }}
          >
            <input
              type="text"
              placeholder={isVi ? "Nhãn VI nút mới..." : "New preset VI..."}
              value={newPresetVi}
              onChange={(e) => setNewPresetVi(e.target.value)}
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
                fontSize: 12,
                minWidth: 0,
              }}
            />
            <input
              type="text"
              placeholder={isVi ? "Nhãn EN..." : "New preset EN..."}
              value={newPresetEn}
              onChange={(e) => setNewPresetEn(e.target.value)}
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
                fontSize: 12,
                minWidth: 0,
              }}
            />
            <input
              type="text"
              placeholder="Badge"
              value={newPresetBadge}
              onChange={(e) => setNewPresetBadge(e.target.value)}
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
                fontSize: 12,
                minWidth: 0,
              }}
            />
            <button
              type="button"
              onClick={handleAddPreset}
              style={{
                padding: "6px 12px",
                borderRadius: 6,
                border: "1px solid #38bdf8",
                background: "#0284c7",
                color: "#ffffff",
                fontSize: 12,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              + {isVi ? "Thêm" : "Add"}
            </button>
          </div>
        </div>

        {/* Parameter Field Table */}
        {draft.parameter_groups.map((grp, gIdx) => (
          <div
            key={grp.group_id}
            style={{
              display: "flex",
              flexDirection: "column",
              gap: 6,
              borderTop: "1px solid #1e293b",
              paddingTop: 8,
            }}
          >
            <div style={{ fontSize: 12, fontWeight: 700, color: "#93c5fd" }}>
              {resolveLocalizedLabel(grp.label, language)}
            </div>
            {grp.fields.map((fld, fIdx) => {
              const mb = fld.modbus_register;
              return (
                <div
                  key={fld.field_id}
                  style={{
                    padding: 8,
                    borderRadius: 7,
                    background: "#090f1d",
                    border: "1px solid #1e293b",
                    display: "grid",
                    gridTemplateColumns: "repeat(auto-fit, minmax(170px, 1fr))",
                    gap: 6,
                    alignItems: "center",
                    fontSize: 11.5,
                    minWidth: 0,
                  }}
                >
                  <div>
                    <strong style={{ color: "#f8fafc" }}>
                      {resolveLocalizedLabel(fld.label, language)}
                    </strong>
                    <div style={{ fontSize: 10, color: "#64748b" }}>{fld.field_id}</div>
                  </div>

                  <div style={{ display: "flex", gap: 10 }}>
                    <label style={{ display: "inline-flex", alignItems: "center", gap: 4 }}>
                      <input
                        type="checkbox"
                        checked={fld.visible}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, { visible: e.target.checked })
                        }
                      />
                      {isVi ? "Hiện" : "Show"}
                    </label>
                    <label style={{ display: "inline-flex", alignItems: "center", gap: 4 }}>
                      <input
                        type="checkbox"
                        checked={fld.requires_pin}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, { requires_pin: e.target.checked })
                        }
                      />
                      PIN
                    </label>
                  </div>

                  {fld.field_type === "number" && (
                    <div style={{ display: "flex", gap: 4 }}>
                      <input
                        type="number"
                        value={fld.min_value ?? 0}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, {
                            min_value: parseFloat(e.target.value),
                          })
                        }
                        title="Min"
                        style={{
                          width: "50%",
                          padding: "4px 5px",
                          borderRadius: 5,
                          border: "1px solid #334155",
                          background: "#0f172a",
                          color: "#f8fafc",
                        }}
                      />
                      <input
                        type="number"
                        value={fld.max_value ?? 100}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, {
                            max_value: parseFloat(e.target.value),
                          })
                        }
                        title="Max"
                        style={{
                          width: "50%",
                          padding: "4px 5px",
                          borderRadius: 5,
                          border: "1px solid #334155",
                          background: "#0f172a",
                          color: "#f8fafc",
                        }}
                      />
                    </div>
                  )}

                  {mb && (
                    <div
                      style={{
                        display: "flex",
                        flexWrap: "wrap",
                        gap: 4,
                        alignItems: "center",
                        minWidth: 0,
                      }}
                    >
                      <select
                        aria-label={`Modbus register type (${fld.field_id})`}
                        value={mb.register_type}
                        disabled={fld.field_type !== "boolean" && mb.register_type === "COIL"}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, {
                            modbus_register: {
                              ...mb,
                              register_type: e.target.value as HmiModbusRegisterType,
                            },
                          })
                        }
                        style={{
                          padding: "4px",
                          borderRadius: 5,
                          border: "1px solid #334155",
                          background: "#0f172a",
                          color: "#e2e8f0",
                          fontSize: 10.5,
                        }}
                      >
                        {HMI_MODBUS_REGISTER_TYPES.filter((rt) =>
                          fld.field_type === "boolean" ? true : rt !== "COIL",
                        ).map((rt) => (
                          <option key={rt} value={rt}>
                            {rt}
                          </option>
                        ))}
                      </select>
                      <input
                        type="number"
                        aria-label={`Modbus address (${fld.field_id})`}
                        value={mb.address}
                        onChange={(e) =>
                          handleUpdateField(gIdx, fIdx, {
                            modbus_register: {
                              ...mb,
                              address: parseInt(e.target.value, 10) || 0,
                            },
                          })
                        }
                        style={{
                          width: 68,
                          padding: "4px 5px",
                          borderRadius: 5,
                          border: "1px solid #334155",
                          background: "#0f172a",
                          color: "#38bdf8",
                          fontSize: 11,
                        }}
                      />
                      <span style={{ fontSize: 10, color: "#94a3b8", whiteSpace: "nowrap" }}>
                        {formatWeintek1Based(mb.register_type, mb.address)} /{" "}
                        {formatMcgs1Based(mb.register_type, mb.address)}
                      </span>
                    </div>
                  )}
                </div>
              );
            })}
          </div>
        ))}

        {/* Engineer PIN Rotation & Save Controls */}
        <div
          style={{
            display: "flex",
            flexWrap: "wrap",
            gap: 10,
            alignItems: "center",
            borderTop: "1px solid #1e293b",
            paddingTop: 10,
          }}
        >
          <input
            type="text"
            inputMode="numeric"
            autoComplete="off"
            autoCorrect="off"
            autoCapitalize="off"
            spellCheck={false}
            data-lpignore="true"
            data-1p-ignore="true"
            name="engineer_kiosk_new_pin_code"
            aria-label={isVi ? "Đổi PIN kỹ thuật viên mới" : "Rotate Engineer PIN"}
            placeholder={
              isVi ? "Đổi PIN mới (4-8 chữ số, tùy chọn)" : "New PIN (4-8 digits, optional)"
            }
            value={maskPinDisplay(newPinInput)}
            onChange={(e) =>
              setNewPinInput((prev) =>
                applyMaskedPinInputChange(prev, e.target.value, 8),
              )
            }
            style={{
              padding: "8px 10px",
              borderRadius: 6,
              border: "1px solid #334155",
              background: "#090f1d",
              color: "#f8fafc",
              fontSize: 12,
              minWidth: 210,
            }}
          />

          <label style={{ display: "inline-flex", alignItems: "center", gap: 5, fontSize: 12 }}>
            <input
              type="checkbox"
              checked={persistToDisk}
              onChange={(e) => setPersistToDisk(e.target.checked)}
            />
            {isVi ? "Ghi lưu file hmi_profiles/" : "Persist to hmi_profiles/"}
          </label>

          <button
            type="button"
            disabled={saving || !draftCheck.valid}
            onClick={() => void handleSaveProfile()}
            style={{
              minHeight: 42,
              padding: "0 16px",
              borderRadius: 7,
              border: "none",
              background: draftCheck.valid ? "#0284c7" : "#475569",
              color: "#ffffff",
              fontWeight: 800,
              fontSize: 13,
              cursor: saving || !draftCheck.valid ? "not-allowed" : "pointer",
            }}
          >
            {saving
              ? isVi
                ? "Đang lưu..."
                : "Saving..."
              : isVi
                ? "Lưu Cấu Hình HMI"
                : "Save HMI Config"}
          </button>

          <button
            type="button"
            disabled={saving}
            onClick={() => void handleResetDefault()}
            style={{
              minHeight: 42,
              padding: "0 14px",
              borderRadius: 7,
              border: "1px solid #475569",
              background: "#1e293b",
              color: "#cbd5e1",
              fontWeight: 700,
              fontSize: 12,
              cursor: "pointer",
            }}
          >
            {isVi ? "Khôi Phục Mặc Định" : "Reset Default"}
          </button>
        </div>

        {!draftCheck.valid && (
          <div
            style={{
              padding: "8px 10px",
              borderRadius: 6,
              background: "rgba(127, 29, 29, 0.65)",
              border: "1px solid #ef4444",
              color: "#fecaca",
              fontSize: 11.5,
            }}
          >
            {draftCheck.errors.map((err, i) => (
              <div key={i}>• {err}</div>
            ))}
          </div>
        )}
        {saveError && (
          <div style={{ color: "#f87171", fontSize: 12, fontWeight: 700 }}>
            {saveError}
          </div>
        )}
        {saveMessage && (
          <div style={{ color: "#4ade80", fontSize: 12, fontWeight: 700 }}>
            {saveMessage}
          </div>
        )}
      </section>
    </div>
  );
};
