/**
 * Universal Machine Sim Studio Wire Protocol & Manifest Types (v1.1.0-frozen).
 *
 * Strictly aligned with:
 * - docs/contracts/wire-protocol.v1.1.schema.json
 * - docs/contracts/machine-manifest.v1.1.schema.json
 * - docs/contracts/embed-mode.v1.1.md
 * - docs/contracts/collision-and-safety.v1.1.md
 */

export const WORLD_UP_VALUES = ["+Z", "+Y"] as const;
export type WorldUp = (typeof WORLD_UP_VALUES)[number];

export const MACHINE_CATEGORIES = [
  "grinder",
  "pressbrake",
  "laser_tube",
  "welder_3p2r",
  "painter_3p2r",
  "generic",
] as const;
export type MachineCategory = (typeof MACHINE_CATEGORIES)[number];

export const COLLISION_LEVELS = [
  "CRITICAL",
  "ADVISORY",
  "PROCESS",
  "GUARD_TRIP",
] as const;
export type CollisionLevel = (typeof COLLISION_LEVELS)[number];

export const SHELL_VISIBILITY_MODES = [
  "SOLID",
  "XRAY_GHOST",
  "HIDDEN",
] as const;
export type ShellVisibilityMode = (typeof SHELL_VISIBILITY_MODES)[number];

export const VISIBILITY_GROUPS = [
  "SHELL_FRAME",
  "SHELL_HOOD",
  "SAFETY_GUARD",
  "TOOLING",
  "ACTUATOR",
  "WORKPIECE",
  "SENSOR",
] as const;
export type VisibilityGroup = (typeof VISIBILITY_GROUPS)[number];

export const SHELL_AFFECTED_GROUPS: ReadonlySet<VisibilityGroup> = new Set([
  "SHELL_FRAME",
  "SHELL_HOOD",
  "SAFETY_GUARD",
]);

export const FEATURE_FLAGS = [
  "ALWAYS",
  "LINEAR_SCALE_ENABLED",
  "AOPD_ENABLED",
  "CROWN_MOTORIZED",
] as const;
export type FeatureFlag = (typeof FEATURE_FLAGS)[number];

export const CAMERA_PRESETS = [
  "ISO_FRONT_RIGHT",
  "FRONT_OPERATOR",
  "SIDE_THROAT_CUTAWAY",
  "REAR_BACKGAUGE",
  "TOP_DRIVETRAIN",
] as const;
export type CameraPreset = (typeof CAMERA_PRESETS)[number];

export const HUD_MODES = ["minimal", "none"] as const;
export type HudMode = (typeof HUD_MODES)[number];

export const CYCLE_PHASES = [
  "Idle",
  "Preparing",
  "Positioning",
  "FastApproach",
  "MuteTransition",
  "Bending",
  "Dwell",
  "Decompression",
  "Returning",
  "Completed",
  "StopRequested",
  "Stopped",
  "FaultStopped",
  "Faulted",
  "Homing",
  "Unknown",
] as const;
export type CyclePhase = (typeof CYCLE_PHASES)[number];

export const SUB_PHASES = [
  "None",
  "WaitLoadAndTrigger",
  "FastApproach",
  "MuteTransition",
  "PinchPointClamp",
  "BendingPress",
  "Dwell",
  "AngleCheckReHit",
  "WaitUnloadHold",
  "Decompression",
  "FastReturn",
  "Homing",
  "Jogging",
] as const;
export type SubPhase = (typeof SUB_PHASES)[number];

export const TRIGGER_MODES = ["OperatorPedal", "RobotAutoCell"] as const;
export type TriggerMode = (typeof TRIGGER_MODES)[number];

export const PEDAL_STATES = [
  "Unknown",
  "Released",
  "ReadyMid",
  "DownBend",
  "EmergencyStop",
] as const;
export type PedalState = (typeof PEDAL_STATES)[number];

export const TELEMETRY_AXIS_IDS = [
  "Y1",
  "Y2",
  "X",
  "R",
  "Z1",
  "Z2",
  "CROWN",
  "X2",
  "R2",
  "SF1",
  "SF2",
  "Y3",
  "Y4",
  "AUX1",
  "AUX2",
  "AUX3",
] as const;
export type TelemetryAxisId = (typeof TELEMETRY_AXIS_IDS)[number];

export type RamTopologyKind = "SingleScrewY" | "DualScrewY1Y2";
export type YFeedbackMode = "WithLinearScale" | "WithoutLinearScaleServoOaOb";

export interface PressbrakeEnvelope {
  bendingLengthMm: number;
  maxDaylightMm?: number;
  throatDepthMm?: number;
  floorY?: number;
}

export type JointType =
  | "fixed"
  | "prismatic"
  | "revolute"
  | "dual_gantry_coupled"
  | "linear_stretch";

export type Vec2 = [number, number];
export type Vec3 = [number, number, number];

export const WORKPIECE_MESH_DELTA_MAGIC = 0x01 as const;

export const DEFAULT_XRAY_ALPHA = 0.18;
export const EMBED_CHANNEL = "machine_sim_studio" as const;

export const INBOUND_EMBED_MESSAGE_TYPES = [
  "sim:set_camera",
  "sim:set_visibility",
  "sim:select_machine",
  "sim:push_telemetry",
] as const;
export type InboundEmbedMessageType = (typeof INBOUND_EMBED_MESSAGE_TYPES)[number];

export const OUTBOUND_EMBED_MESSAGE_TYPES = [
  "sim:ready",
  "sim:collision_alert",
  "sim:error",
] as const;
export type OutboundEmbedMessageType = (typeof OUTBOUND_EMBED_MESSAGE_TYPES)[number];

export type EmbedMessageType = InboundEmbedMessageType | OutboundEmbedMessageType;

// ---------------------------------------------------------------------------
// REST API DTOs
// ---------------------------------------------------------------------------

export interface MachineSummary {
  machine_id: string;
  display_name: string;
  world_up: WorldUp;
  machine_category: MachineCategory;
  axes: string[];
}

export interface LinkSpecDTO {
  id: string;
  visibility_group?: VisibilityGroup | null;
  default_visibility?: ShellVisibilityMode;
  xray_alpha?: number;
  feature_flag?: FeatureFlag;
  cad_bounds?: CadBoundsDTO;
  geometry?: {
    type: string;
    color_hex?: string;
    mesh_revision?: number;
    [key: string]: unknown;
  };
  [key: string]: unknown;
}

export interface JointMimicDTO {
  joint: string;
  multiplier?: number;
  offset?: number;
}

export interface JointInfoDTO {
  id: string;
  type: JointType;
  parent?: string;
  child?: string;
  origin_xyz?: Vec3;
  origin_rpy?: Vec3;
  limits: [number, number] | null;
  continuous: boolean;
  home: number;
  axis?: Vec3 | null;
  sign?: -1 | 1;
  mimic?: JointMimicDTO | null;
  pneumatic_2pos?: boolean;
  [key: string]: unknown;
}

export type JointInfo = JointInfoDTO;

export interface RuntimeOptionsDTO {
  y_feedback_mode?: YFeedbackMode | null;
  aopd_laser_guard_installed?: boolean;
  default_camera_preset?: CameraPreset;
  [key: string]: unknown;
}

export interface DefaultCycleSummaryDTO {
  cycle_name: string;
  total_frames: number;
}

export interface CollisionRulesDTO {
  default: string;
  ignore_adjacent?: boolean;
  advisory_threshold_mm?: number;
  watchlist?: [string, string][];
  pairs?: Array<{
    a: string;
    b: string;
    policy: string;
    tolerance_mm?: number;
  }>;
}

export interface MountSpecDTO {
  parent_link: string;
  origin_xyz?: Vec3;
  origin_rpy?: Vec3;
}

export const SENSOR_TYPES = [
  "contact_probe",
  "aopd_laser_curtain",
  "capacitive_height",
  "limit_switch",
] as const;
export type SensorType = (typeof SENSOR_TYPES)[number];

export interface VirtualSensorSpecDTO {
  id: string;
  type: SensorType;
  sensor_link: string;
  target_group: string;
  plc_input: string;
  overtravel_limit_mm?: number;
  [key: string]: unknown;
}

export interface MachineManifestDTO {
  schema_version: "1.0" | "1.1";
  machine_id: string;
  display_name: string;
  machine_category: MachineCategory;
  world_up: WorldUp;
  units?: {
    length: "mm";
    angle: "deg";
  };
  links: LinkSpecDTO[];
  joints: JointInfoDTO[];
  axis_mapping: Record<string, string>;
  mounts?: Record<string, MountSpecDTO>;
  virtual_sensors?: VirtualSensorSpecDTO[];
  runtime_options?: RuntimeOptionsDTO;
  collision_rules?: CollisionRulesDTO;
  has_workpiece: boolean;
  default_cycle_summary?: DefaultCycleSummaryDTO | null;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// M4 Visual Machine Builder & SMC606-IEC SIL/HIL Bridge DTOs (Additive v1.1)
// ---------------------------------------------------------------------------

export const STUDIO_MODES = ["operator", "simulation", "builder"] as const;
export type StudioMode = (typeof STUDIO_MODES)[number];

export const GIZMO_MODES = ["translate", "rotate"] as const;
export type GizmoMode = (typeof GIZMO_MODES)[number];

export const SMC606_BRIDGE_PROTOCOLS = ["modbus_tcp", "raw_tcp"] as const;
export type Smc606BridgeProtocol = (typeof SMC606_BRIDGE_PROTOCOLS)[number];

export interface Smc606VirtualIoDTO {
  IN20_Probe: boolean;
  EL_P: Record<string, boolean>;
  EL_N: Record<string, boolean>;
  group_stop_interlock: boolean;
  [key: string]: unknown;
}

export interface Smc606BridgeStatusDTO {
  connected: boolean;
  protocol: Smc606BridgeProtocol;
  host: string;
  port: number;
  hz: number;
  allow_live_hardware: boolean;
  machine_id: string | null;
  cycle_count: number;
  last_step_ms: number;
  virtual_io: Smc606VirtualIoDTO;
  [key: string]: unknown;
}

export interface Smc606ConnectRequestDTO {
  protocol: Smc606BridgeProtocol;
  host: string;
  port: number;
  hz: number;
  allow_live_hardware: boolean;
  machine_id?: string | null;
}

export interface ManifestMutationResponseDTO {
  machine_id: string;
  persisted: boolean;
  manifest: MachineManifestDTO;
}

// ---------------------------------------------------------------------------
// M7 CAM-Grade CAD Machine Builder & Portable .msim Archive DTOs (Additive)
// ---------------------------------------------------------------------------

export const CAD_SOURCE_UNITS = ["auto", "mm", "cm", "m", "inch"] as const;
export type CadSourceUnit = (typeof CAD_SOURCE_UNITS)[number];

export interface CadBoundsDTO {
  bbox_min_mm: Vec3;
  bbox_max_mm: Vec3;
  bbox_extents_mm: Vec3;
  centroid_mm: Vec3;
  bottom_center_mm: Vec3;
  top_center_mm: Vec3;
  vertex_count: number;
  face_count: number;
  is_watertight: boolean;
}

export interface CadAssetImportResponseDTO {
  machine_id: string;
  persisted: boolean;
  link_id: string;
  joint_id: string | null;
  filename: string;
  detected_unit: string;
  applied_scale_to_mm: number;
  bounds: CadBoundsDTO;
  watertight_warning?: string | null;
  manifest: MachineManifestDTO;
}

export interface CreateMachineRequestDTO {
  machine_id: string;
  display_name: string;
  machine_category: MachineCategory;
  world_up: WorldUp;
  clone_from_id?: string | null;
  persist?: boolean;
}

export type AssemblyOpRequestDTO =
  | {
      op: "add_primitive_link";
      link_id: string;
      geometry: Record<string, unknown>;
      visibility_group?: VisibilityGroup;
      default_visibility?: ShellVisibilityMode;
      parent_link_id: string;
      joint: Record<string, unknown>;
      axis_name?: string;
      persist?: boolean;
    }
  | {
      op: "remove_link";
      link_id: string;
      reparent_children_to_parent?: boolean;
      reference_axes?: Record<string, number>;
      persist?: boolean;
    }
  | {
      op: "reparent_link";
      link_id: string;
      new_parent_link_id: string;
      keep_world_pose?: boolean;
      reference_axes?: Record<string, number>;
      persist?: boolean;
    }
  | {
      op: "update_joint";
      joint_id: string;
      patch: Record<string, unknown>;
      axis_name?: string | null;
      keep_world_pose?: boolean;
      reference_axes?: Record<string, number>;
      persist?: boolean;
    }
  | {
      op: "update_link";
      link_id: string;
      patch: {
        color_hex?: string;
        visibility_group?: VisibilityGroup | null;
        default_visibility?: ShellVisibilityMode;
        xray_alpha?: number;
      };
      persist?: boolean;
    }
  | {
      op: "set_mount";
      mount_name: string;
      parent_link: string;
      origin_xyz: Vec3;
      origin_rpy: Vec3;
      persist?: boolean;
    }
  | {
      op: "remove_mount";
      mount_name: string;
      persist?: boolean;
    }
  | {
      op: "upsert_sensor";
      sensor: VirtualSensorSpecDTO;
      persist?: boolean;
    }
  | {
      op: "remove_sensor";
      sensor_id: string;
      persist?: boolean;
    };

export const BUILDER_PICK_MODES = [
  "none",
  "pick_joint_pivot",
  "pick_tool_mount",
  "pick_workpiece_mount",
  "measure_p1",
  "measure_p2",
] as const;
export type BuilderPickMode = (typeof BUILDER_PICK_MODES)[number];

export type MeasurePoint3D = Vec3;

export interface SurfacePickHitDTO {
  bodyId: string;
  pointWorld: Vec3;
  normalWorld: Vec3;
}

export interface DistanceMeasurement3DDTO {
  p1: Vec3;
  p2: Vec3;
  distanceMm: number;
  deltaXyzMm: Vec3;
}

// ---------------------------------------------------------------------------
// Pressbrake / Wire Protocol v1.1 Telemetry & Program DTOs
// ---------------------------------------------------------------------------

export interface AutomationHandshakeDto {
  readyToLoad: boolean;
  partSeatedOnFingers: boolean;
  atPinchPointClamped: boolean;
  atBdcWaitRobotGrip: boolean;
  robotPermitMotion: boolean;
  [key: string]: unknown;
}

export interface TelemetryAxisSample {
  axisId: TelemetryAxisId;
  commandMm: number | null;
  encoderMm: number | null;
  quality: string;
  [key: string]: unknown;
}

export interface TelemetryFrame {
  bootCounter: number;
  sequence: number;
  sourceMonoMs: number;
  receiveMonoMs?: number | null;
  clockQuality: string;
  cyclePhase: CyclePhase;
  subPhase?: SubPhase | null;
  triggerMode?: TriggerMode;
  stoppedEvidence: boolean;
  pedal?: PedalState | null;
  safetyStoLatched: boolean;
  y1Y2SkewMm?: number | null;
  automationHandshake?: AutomationHandshakeDto | null;
  activeFaultCodes?: string[] | null;
  axes: TelemetryAxisSample[];
  [key: string]: unknown;
}

export interface MachineDriveAxisDto {
  axisId: string;
  enabled: boolean;
  channel: string;
  motorPulsesPerRev: number;
  gearboxNum: number;
  gearboxDenom: number;
  pulleyTeethMotor: number;
  pulleyTeethScrew: number;
  screwLeadUm: number;
  invertPulseDir: boolean;
  [key: string]: unknown;
}

export interface MachineDriveConfigDto {
  schemaId: "MACHINE_DRIVE/1";
  revision: number;
  ramTopology: RamTopologyKind;
  bendingLengthMm: number;
  screwCenterDistanceMm: number;
  scaleCenterDistanceMm: number;
  maxDaylightMm: number;
  maxStrokeMm: number;
  yFeedbackMode: YFeedbackMode;
  yScaleResolutionUm?: number;
  aopdLaserGuardInstalled: boolean;
  forceTier?: string;
  servoRatedRpm?: number;
  servoMaxRpm?: number;
  servoRatedTorqueNm?: number;
  servoMaxPeakTorquePercent?: number;
  axes: MachineDriveAxisDto[];
  [key: string]: unknown;
}

export interface MachineCalibrationLimitsDto {
  schemaId: "MACHINE_CALIB/1";
  revision: number;
  noScaleComplianceMmPerTon: number;
  maxCompensationCapMm: number;
  maxMotorToScaleSlipMm: number;
  fastApproachSpeedMmS: number;
  defaultMuteOffsetMm: number;
  maxWorkingSpeedMmS: number;
  decompressionDistanceMm: number;
  decompressionSpeedMmS: number;
  fastReturnSpeedMmS: number;
  ramAccMmS2: number;
  ramDecMmS2: number;
  eStopDecMmS2: number;
  sCurveJerkMs: number;
  maxMachineTonnageTon: number;
  maxAllowedTiltMm: number;
  dynamicSkewWarningMm: number;
  criticalSkewTripMm: number;
  [key: string]: unknown;
}

export interface BendStepDto {
  bendIndex: number;
  targetAngleDeg: number;
  bendLengthMm: number;
  backgaugeXMm: number;
  backgaugeRMm: number;
  fingerZ1Mm: number;
  fingerZ2Mm: number;
  openingMm: number;
  speedMmPerSec: number;
  dwellMs: number;
  y1IndepCorrMm?: number | null;
  y2IndepCorrMm?: number | null;
  calculation?: {
    status?: string;
    unloadedAngleDeg?: number;
    penetrationDepthMm?: number;
    targetYLeftMm?: number;
    targetYRightMm?: number;
    crowningMm?: number;
    [key: string]: unknown;
  };
  [key: string]: unknown;
}

export interface PartProgramDto {
  partId: string;
  name: string;
  materialId: string;
  thicknessMm: number;
  punchId: string;
  dieId: string;
  bends: BendStepDto[];
  [key: string]: unknown;
}

export interface PunchDto {
  punchId: string;
  heightMm: number;
  radiusMm: number;
  angleDeg: number;
  maxLoadTonPerMeter?: number | null;
  [key: string]: unknown;
}

export interface DieDto {
  dieId: string;
  vOpeningMm: number;
  heightMm: number;
  radiusMm: number;
  angleDeg: number;
  maxLoadTonPerMeter?: number | null;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// WebSocket /ws/sim SimStateFrame v1.1 & Client Commands
// ---------------------------------------------------------------------------

export interface CollisionEventDto {
  a: string;
  b: string;
  level: CollisionLevel;
  severity?: string;
  overlap_volume_mm3?: number;
  point?: Vec3;
  message?: string;
  [key: string]: unknown;
}

export interface ClearanceDTO {
  a: string;
  b: string;
  distance_mm: number;
  point_a?: Vec3;
  point_b?: Vec3;
  [key: string]: unknown;
}

export interface ProbeLatchDTO {
  sensor_id: string;
  plc_input: string;
  latched_axes: Record<string, number>;
  overtravel_mm: number;
  overtravel_exceeded: boolean;
  fault_code?: string;
  [key: string]: unknown;
}

export interface PressbrakeStateDTO {
  pedal?: PedalState | null;
  safety_sto_latched?: boolean;
  y1_y2_skew_mm?: number | null;
  aopd_blocked?: boolean;
  crowning_mm?: number;
  active_fault_codes?: string[] | null;
  sub_phase?: SubPhase | null;
  trigger_mode?: TriggerMode;
  automation_handshake?: AutomationHandshakeDto | null;
  sf1_angle_deg?: number;
  sf2_angle_deg?: number;
  active_bend_index?: number;
  committed_bends?: Array<Record<string, unknown>>;
  hooker_mode?: string;
  motion_source_mode?: string;
  [key: string]: unknown;
}

export interface WorkpieceDeformDTO {
  hinge_angles_deg?: number[];
  bend_radius_mm?: number;
  penetration_depth_mm?: number;
  punch_tip_y_mm?: number;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// M6 Multi-Machine Process Overlay DTOs (Additive v1.1)
// ---------------------------------------------------------------------------

export type M6MachineCategory = "laser_tube" | "welder_3p2r" | "painter_3p2r";

export type CableTwistLevel = "NORMAL" | "ADVISORY" | "CRITICAL";

export interface LaserTubeOverlayDTO {
  beam_active: boolean;
  beam_origin_world: Vec3;
  beam_hit_world: Vec3 | null;
  opposite_wall_hit_world: Vec3 | null;
  opposite_wall_perforation: boolean;
  capacitive_height_mm: number;
  enc5_counts: number;
  freeze_z: boolean;
  tip_crash: boolean;
  chuck_sync_error_deg: number;
  power_pct: number;
  kerf_width_mm: number;
  kerf_points_local: Vec3[];
  [key: string]: unknown;
}

export interface WeldBeadSegmentDTO {
  p0: Vec3;
  p1: Vec3;
  width_mm: number;
  height_mm: number;
}

export interface ArcWeldingOverlayDTO {
  arc_active: boolean;
  torch_tip_world: Vec3;
  torch_axis_world: Vec3;
  torch_tilt_deg: number;
  torch_cone_half_angle_deg: number;
  torch_stickout_mm: number;
  bead_width_mm: number;
  bead_height_mm: number;
  weave_amp_mm: number;
  v_tcp_mm_s: number;
  wrist_r_deg: number;
  cable_twist_level: CableTwistLevel;
  bead_segments_local: WeldBeadSegmentDTO[];
  [key: string]: unknown;
}

export interface SprayHeatmapGridDTO {
  rows: number;
  cols: number;
  origin_local: Vec3;
  u_axis_local: Vec3;
  v_axis_local: Vec3;
  width_mm: number;
  height_mm: number;
  thickness_um: number[];
}

export interface SprayPaintingOverlayDTO {
  spray_active: boolean;
  atomizing_air: boolean;
  booth_fan_ok: boolean;
  gun_tip_world: Vec3;
  gun_axis_world: Vec3;
  fan_major_axis_world: Vec3;
  fan_minor_axis_world: Vec3;
  fan_half_angle_major_deg: number;
  fan_half_angle_minor_deg: number;
  standoff_mm: number;
  min_target_um: number;
  nominal_target_um: number;
  run_sag_um: number;
  min_um: number;
  mean_um: number;
  max_um: number;
  coverage_pct: number;
  under_spray_count: number;
  nominal_count: number;
  run_sag_count: number;
  heatmap_grid: SprayHeatmapGridDTO;
  [key: string]: unknown;
}

export interface ProcessOverlayDTO {
  kind: M6MachineCategory;
  laser_tube?: LaserTubeOverlayDTO | null;
  welder_3p2r?: ArcWeldingOverlayDTO | null;
  painter_3p2r?: SprayPaintingOverlayDTO | null;
  arc_welding?: ArcWeldingOverlayDTO | null;
  spray_painting?: SprayPaintingOverlayDTO | null;
  [key: string]: unknown;
}

export interface SimStateFrame {
  schema_version: "1.1";
  type: "sim_state";
  machine_id: string;
  world_up: WorldUp;
  label: string;
  axes: Record<string, number>;
  spindle_on: boolean;
  has_fatal_crash: boolean;
  events: CollisionEventDto[];
  clearances: ClearanceDTO[];
  probe_latch: ProbeLatchDTO | null;
  total_frames: number;
  frame_index: number;
  link_matrices: Record<string, number[]>;
  link_scales?: Record<string, Vec3>;
  cycle_phase?: CyclePhase;
  pressbrake_state?: PressbrakeStateDTO;
  workpiece_deform?: WorkpieceDeformDTO;
  stock_removed_volume_mm3?: number;
  stock_mesh_version?: number;
  process_overlay?: ProcessOverlayDTO | null;
  gcode_line?: number | null;
  gcode_block?: string | null;
  active_pocket?: string | null;
  active_tool_id?: string | null;
  feed_mode?: FeedMode | null;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// M3 Subtractive Grinding Binary Mesh & 2D Edge Metrology DTOs (Additive v1.1)
// ---------------------------------------------------------------------------

export interface MetrologyFacetDTO {
  kind: "primary" | "secondary" | (string & {});
  angle_deg: number;
  width_mm: number;
  p_start: Vec2;
  p_end: Vec2;
}

export interface MetrologySlicePlaneDTO {
  origin: Vec3;
  normal: Vec3;
  u_axis: Vec3;
  v_axis: Vec3;
}

export const METROLOGY_SLICE_MODES = ["endface", "radial_od"] as const;
export type MetrologySliceMode =
  | (typeof METROLOGY_SLICE_MODES)[number]
  | "ball_meridional"
  | "flute_gullet";

export interface MetrologyReportDTO {
  slice_mode?: MetrologySliceMode;
  nose_kind?: "ball_nose" | "corner_radius" | null;
  meridian_angle_deg?: number | null;
  nominal_nose_radius_mm?: number | null;
  measured_nose_radius_mm?: number | null;
  nose_profile_max_dev_mm?: number | null;
  nose_form_error_mm?: number | null;
  ball_primary_clearance_deg?: number | null;
  ball_secondary_clearance_deg?: number | null;
  ball_land_width_mm?: number | null;
  center_gouge_detected?: boolean;
  center_gouge_reasons?: string[];
  blend_gouge_detected?: boolean;
  blend_gouge_reasons?: string[];
  cutting_edge_3d?: Vec3[];
  meridional_profile_2d?: Vec2[];
  z_slice_mm?: number | null;
  measured_outer_diameter_mm?: number | null;
  flute_edge_diameter_mm?: number | null;
  core_diameter_mm?: number | null;
  measured_radial_rake_deg?: number | null;
  web_thickness_ratio?: number | null;
  gullet_area_mm2?: number | null;
  total_chip_space_area_mm2?: number | null;
  open_core_defect?: boolean;
  rake_hook_overcut?: boolean;
  adjacent_flank_gouged?: boolean;
  rake_profile_2d?: Vec2[];
  od_primary_clearance_deg?: number | null;
  od_secondary_clearance_deg?: number | null;
  od_land_width_mm?: number | null;
  overcut_detected?: boolean;
  overcut_reasons?: string[];
  primary_clearance_deg: number | null;
  secondary_clearance_deg: number | null;
  land_width_mm: number | null;
  undercut_detected: boolean;
  undercut_reasons: string[];
  removed_volume_mm3: number;
  remaining_volume_mm3: number;
  slice_plane: MetrologySlicePlaneDTO;
  profile_2d: Vec2[];
  facets: MetrologyFacetDTO[];
}

export interface MetrologyQueryDTO {
  slice_mode?: MetrologySliceMode;
  z_slice_mm?: number | null;
  nominal_diameter_mm?: number | null;
  nose_radius_mm?: number | null;
  meridian_angle_deg?: number | null;
  helix_angle_deg?: number | null;
  z_ref_mm?: number | null;
  max_od_overcut_mm?: number | null;
  radius_mm?: number;
  flute_angle_deg?: number;
  min_land_width_mm?: number;
  u_max?: number | null;
  trailing_sign?: -1 | 1;
  plane_origin?: Vec3 | null;
  plane_normal?: Vec3 | null;
}

export interface MetrologyWsMessage {
  type: "metrology_report";
  machine_id: string;
  report: MetrologyReportDTO;
}

export type WsServerJsonMessage = SimStateFrame | MetrologyWsMessage;

export interface DecodedWorkpieceMesh {
  frameType: typeof WORKPIECE_MESH_DELTA_MAGIC;
  vertexCount: number;
  indexCount: number;
  positions: Float32Array;
  normals: Float32Array;
  indices: Uint32Array;
}

export interface VisibilityStateCommandPayload {
  frameDisplayMode: ShellVisibilityMode;
  showAopdLaserVolume?: boolean;
  showCollisionHighlights?: boolean;
}

export type WsSimCommand =
  | { cmd: "select_machine"; machine_id: string; axes?: Record<string, number> }
  | { cmd: "jog"; axes: Record<string, number>; spindle_on?: boolean }
  | { cmd: "step_frame"; frame_index: number }
  | { cmd: "home" }
  | { cmd: "play" }
  | { cmd: "pause" }
  | ({ cmd: "set_visibility_state" } & VisibilityStateCommandPayload)
  | { cmd: "inspect_metrology"; query: MetrologyQueryDTO }
  | { cmd: "reset_stock" }
  | {
      cmd: "update_joint_origin";
      joint_id: string;
      origin_xyz: Vec3;
      origin_rpy: Vec3;
    };

// ---------------------------------------------------------------------------
// Embed Mode postMessage Protocol (channel: "machine_sim_studio")
// ---------------------------------------------------------------------------

export interface SimSetCameraPayload {
  preset: CameraPreset;
}

export interface SimSetVisibilityPayload {
  frameDisplayMode?: ShellVisibilityMode;
  showAopdLaserVolume?: boolean;
  showCollisionHighlights?: boolean;
}

export interface SimSelectMachinePayload {
  machine_id: string;
}

export interface SimReadyPayload {
  machine_id: string;
  world_up: WorldUp;
}

export interface SimCollisionAlertPayload {
  has_fatal_crash: boolean;
  events: CollisionEventDto[];
}

export interface SimErrorPayload {
  code: string;
  message: string;
}

export interface SimSetCameraMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:set_camera";
  payload: SimSetCameraPayload;
}

export interface SimSetVisibilityMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:set_visibility";
  payload: SimSetVisibilityPayload;
}

export interface SimSelectMachineMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:select_machine";
  payload: SimSelectMachinePayload;
}

export interface SimPushTelemetryMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:push_telemetry";
  payload: TelemetryFrame;
}

export interface SimReadyMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:ready";
  payload: SimReadyPayload;
}

export interface SimCollisionAlertMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:collision_alert";
  payload: SimCollisionAlertPayload;
}

export interface SimErrorMessage {
  channel: typeof EMBED_CHANNEL;
  type: "sim:error";
  payload: SimErrorPayload;
}

export type InboundEmbedPostMessage =
  | SimSetCameraMessage
  | SimSetVisibilityMessage
  | SimSelectMachineMessage
  | SimPushTelemetryMessage;

export type OutboundEmbedPostMessage =
  | SimReadyMessage
  | SimCollisionAlertMessage
  | SimErrorMessage;

export type EmbedPostMessage = InboundEmbedPostMessage | OutboundEmbedPostMessage;

export interface EmbedQueryConfig {
  embed: boolean;
  machine: string | null;
  camera: CameraPreset;
  cameraSpecified: boolean;
  frameMode: ShellVisibilityMode | null;
  hud: HudMode;
}

// ---------------------------------------------------------------------------
// M8 Multi-Dialect G-Code / MachineSteps & Decoupled ToolSet/Tooling DTOs
// ---------------------------------------------------------------------------

export const GCODE_DIALECTS = [
  "auto",
  "iso_standard",
  "grinder_4axis",
  "smc606_iec",
] as const;
export type GcodeDialect = (typeof GCODE_DIALECTS)[number];

export const FEED_MODES = ["G93", "G94", "G95"] as const;
export type FeedMode = (typeof FEED_MODES)[number];

export interface WorkspaceGcodeSampleDTO {
  filename: string;
  size_bytes: number;
  line_count: number;
}

export interface WorkspaceGcodeSampleContentDTO {
  filename: string;
  gcode_text: string;
}

export interface SoftLimitWarningDTO {
  line_number: number;
  axis: string;
  value: number;
  limit_min: number;
  limit_max: number;
  message: string;
}

export interface GcodeLineMapDTO {
  line_number: number;
  text: string;
  first_frame_index: number | null;
  last_frame_index: number | null;
  is_motion: boolean;
}

export interface GcodeProgramBboxDTO {
  min_axes: Record<string, number>;
  max_axes: Record<string, number>;
}

export interface GcodeCompileRequestDTO {
  gcode_text: string;
  program_name?: string;
  dialect?: GcodeDialect;
  wcs_offsets?: Record<string, Record<string, number>>;
  axis_alias_map?: Record<string, string>;
  auto_fit_wcs?: boolean;
  touch_off_workpiece_tip?: boolean;
  max_steps_per_block?: number;
  load_into_player?: boolean;
}

export interface GcodeCompileResponseDTO {
  machine_id: string;
  program_name: string;
  resolved_dialect: string;
  applied_axis_aliases: Record<string, string>;
  applied_wcs_offsets: Record<string, Record<string, number>>;
  suggested_auto_fit_g54: Record<string, number>;
  suggested_touch_off_g54?: Record<string, number>;
  program_bbox: GcodeProgramBboxDTO;
  total_lines: number;
  total_steps: number;
  total_frames: number;
  estimated_duration_s: number;
  soft_limit_warnings: SoftLimitWarningDTO[];
  lines: GcodeLineMapDTO[];
  msteps_doc: Record<string, unknown>;
  [key: string]: unknown;
}

export const TOOL_KINDS = [
  "grinding_wheel_1a1",
  "cup_wheel_12v9",
  "flaring_cup_11v9",
  "flat_endmill",
  "ball_endmill",
  "pointed_chamfer",
  "disk_cutter",
  "drill",
] as const;
export type ToolKind = (typeof TOOL_KINDS)[number];

export interface ToolDefinitionDTO {
  tool_id: string;
  name: string;
  kind: ToolKind;
  diameter_mm: number;
  length_mm: number;
  flute_or_rim_length_mm: number;
  shank_diameter_mm: number;
  bore_or_hub_diameter_mm: number;
  tip_angle_deg?: number;
  color_hex?: string;
  [key: string]: unknown;
}

export interface MachineToolingDTO {
  machine_id: string;
  target_tool_link_id?: string | null;
  pockets: Record<string, string>;
  active_pocket?: string | null;
  [key: string]: unknown;
}

export interface UpdateToolingRequestDTO {
  pockets: Record<string, string>;
  active_pocket?: string | null;
  target_tool_link_id?: string | null;
}

export interface UpdateToolingResponseDTO {
  machine_id: string;
  tooling: MachineToolingDTO;
  manifest: MachineManifestDTO;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// M9 Declarative PLC Variable Mapper (ConfigEditor) & ConnectionTester DTOs
// ---------------------------------------------------------------------------

export const PLC_DATA_TYPES = [
  "COIL",
  "HOLDING_INT16",
  "HOLDING_UINT16",
  "HOLDING_INT32_BE",
  "HOLDING_FLOAT32_BE",
  "HOLDING_FLOAT32_CDAB",
  "HOLDING_BITMASK",
] as const;
export type PlcDataType = (typeof PLC_DATA_TYPES)[number];

export const PLC_BINDING_KINDS = [
  "axis_position",
  "two_pos_link",
  "process_io",
  "sim_feedback",
] as const;
export type PlcBindingKind = (typeof PLC_BINDING_KINDS)[number];

export interface PlcBindingRuleDTO {
  rule_id: string;
  enabled: boolean;
  kind: PlcBindingKind;
  target_id: string;
  data_type: PlcDataType;
  address: number;
  bit_index: number;
  scale: number;
  offset: number;
  pos_when_false: number;
  pos_when_true: number;
  description?: string;
  [key: string]: unknown;
}

export interface PlcMappingConfigDTO {
  machine_id: string;
  protocol: "modbus_tcp";
  unit_id: number;
  poll_hz: number;
  rules: PlcBindingRuleDTO[];
  [key: string]: unknown;
}

export interface PlcSandboxStatusDTO {
  running: boolean;
  host: string;
  port: number | null;
  machine_id?: string | null;
  [key: string]: unknown;
}

export interface PlcTestReadResponseDTO {
  ok: boolean;
  latency_ms: number;
  decoded_axes: Record<string, number>;
  decoded_io: Record<string, boolean | number>;
  rule_values: Record<string, number | boolean | null>;
  error?: string | null;
  [key: string]: unknown;
}

export interface PlcLiveSyncStatusDTO {
  running: boolean;
  connected?: boolean;
  active?: boolean;
  machine_id: string | null;
  host: string;
  port: number;
  hz: number;
  allow_live_hardware: boolean;
  cycle_count?: number;
  last_step_ms?: number;
  last_error?: string | null;
  [key: string]: unknown;
}

// ---------------------------------------------------------------------------
// M10 Closed-Loop Grinder CAM Certification Gate & Workspace Catalog DTOs
// ---------------------------------------------------------------------------

export const CERTIFICATION_DATUM_MODES = [
  "auto_probe_and_touch_off",
  "touch_off_only",
  "raw_wcs",
] as const;
export type CertificationDatumMode = (typeof CERTIFICATION_DATUM_MODES)[number];

export const PITCH_MODES = ["equal", "unequal"] as const;
export type PitchMode = (typeof PITCH_MODES)[number];

export const CERTIFICATION_VERDICTS = ["PASS", "FAIL"] as const;
export type CertificationVerdict = (typeof CERTIFICATION_VERDICTS)[number];

export const CERTIFICATION_ARTIFACT_KINDS = [
  "json",
  "markdown",
  "stl",
] as const;
export type CertificationArtifactKind =
  (typeof CERTIFICATION_ARTIFACT_KINDS)[number];

export interface GrinderToolRecipeDTO {
  recipe_id: string;
  name: string;
  diameter_mm: number;
  num_flutes: number;
  flute_length_mm: number;
  overall_length_mm: number;
  shank_diameter_mm: number;
  stickout_mm?: number | null;
  helix_angle_deg: number;
  primary_clearance_deg: number;
  secondary_clearance_deg: number | null;
  primary_land_width_mm: number;
  measured_diameter_mm?: number | null;
  measured_length_mm?: number | null;
  c0_datum_deg: number;
  flute_c_angles_deg: number[];
  pitch_mode: PitchMode;
  effective_diameter_mm?: number;
  effective_length_mm?: number;
  effective_stickout_mm?: number;
  commanded_flute_c_angles_deg?: number[];
  [key: string]: unknown;
}

export interface GrinderWheelRecipeDTO {
  recipe_id: string;
  name: string;
  wheel_type: string;
  diameter_mm: number;
  width_mm: number;
  bore_diameter_mm: number;
  wheel_angle_deg: number;
  edge_radius_mm: number;
  rim_width_mm: number;
  rim_depth_mm: number;
  cup_height_mm: number;
  cup_wall_thickness_mm: number;
  abrasive_type: string;
  grit_size: number;
  concentration: number;
  bond_type: string;
  max_rpm: number;
  recommended_rpm: number;
  peripheral_speed_m_s: number;
  current_wear_mm: number;
  spindle_direction: "CW" | "CCW";
  effective_diameter_mm?: number;
  synced_tool_id?: string;
  [key: string]: unknown;
}

export interface WorkspaceGrinderLibraryDTO {
  tools: GrinderToolRecipeDTO[];
  wheels: GrinderWheelRecipeDTO[];
  synced_wheel_tool_ids: string[];
}

export interface CertificationTargetsDTO {
  target_primary_clearance_deg: number;
  primary_tol_deg: number;
  target_secondary_clearance_deg: number | null;
  secondary_tol_deg: number;
  target_land_width_mm: number;
  land_tol_mm: number;
  min_land_width_mm: number;
  max_apex_drop_mm: number;
  slice_radius_mm?: number | null;
  check_endface_metrology?: boolean;
  check_radial_metrology?: boolean;
  radial_z_slices_mm?: number[];
  target_outer_diameter_mm?: number | null;
  od_tol_mm?: number;
  outer_diameter_tol_mm?: number;
  target_core_diameter_mm?: number | null;
  core_diameter_tol_mm?: number;
  target_od_primary_clearance_deg?: number | null;
  od_primary_tol_deg?: number;
  target_od_secondary_clearance_deg?: number | null;
  od_secondary_tol_deg?: number;
  target_od_land_width_mm?: number | null;
  od_land_tol_mm?: number;
  min_od_land_width_mm?: number;
  check_ball_nose_metrology?: boolean;
  nose_kind?: "ball_nose" | "corner_radius";
  target_nose_radius_mm?: number | null;
  nose_radius_tol_mm?: number;
  nose_profile_tol_mm?: number;
  ball_meridian_angle_deg?: number;
  target_ball_primary_clearance_deg?: number | null;
  ball_primary_tol_deg?: number;
  target_ball_secondary_clearance_deg?: number | null;
  ball_secondary_tol_deg?: number;
  target_ball_land_width_mm?: number | null;
  ball_land_tol_mm?: number;
  min_ball_land_width_mm?: number;
  check_flute_gullet_metrology?: boolean;
  check_od_relief_on_radial_slice?: boolean;
  target_radial_rake_deg?: number | null;
  radial_rake_tol_deg?: number;
  core_diameter_start_mm?: number | null;
  core_diameter_end_mm?: number | null;
  z_core_start_mm?: number | null;
  z_core_end_mm?: number | null;
  target_core_taper_deg?: number | null;
  core_taper_tol_deg?: number;
  min_gullet_area_mm2?: number | null;
  min_web_thickness_ratio?: number;
  max_web_thickness_ratio?: number;
  max_rake_hook_deg?: number;
  endface_u_max_mm?: number | null;
  trailing_relief_sign?: -1 | 1;
}

export interface DatumCertificationSummaryDTO {
  datum_mode: CertificationDatumMode;
  applied_g54: Record<string, number>;
  probe_latched: boolean;
  probe_overtravel_ok: boolean;
  probe_events: Array<Record<string, unknown>>;
}

export interface TrajectorySafetySummaryDTO {
  total_lines: number;
  total_steps: number;
  total_frames: number;
  soft_limit_warning_count: number;
  soft_limit_warnings: SoftLimitWarningDTO[];
  hard_limit_violation_count: number;
  critical_crash_count: number;
  guard_trip_count: number;
  advisory_count: number;
  min_clearance_mm: number | null;
  index_retract_safe: boolean;
  violations: Array<Record<string, unknown>>;
}

export interface SubtractiveSummaryDTO {
  initial_volume_mm3: number;
  removed_volume_mm3: number;
  remaining_volume_mm3: number;
  is_watertight_stl: boolean;
}

export interface FluteCertificationResultDTO {
  flute_index: number;
  commanded_c_deg: number;
  slice_azimuth_deg: number;
  measured_primary_deg: number | null;
  primary_error_deg: number | null;
  primary_pass: boolean;
  measured_secondary_deg: number | null;
  secondary_error_deg: number | null;
  secondary_pass: boolean;
  measured_land_width_mm: number;
  land_error_mm: number | null;
  land_pass: boolean;
  undercut_detected: boolean;
  undercut_reasons: string[];
  facets: MetrologyFacetDTO[];
  profile_2d: Vec2[];
  slice_plane: MetrologySlicePlaneDTO;
  flute_pass: boolean;
}

export interface RadialFluteSliceResultDTO {
  flute_index: number;
  z_slice_mm: number;
  commanded_c_at_slice_deg?: number;
  slice_azimuth_deg: number;
  expected_azimuth_deg?: number;
  measured_outer_diameter_mm: number;
  od_error_mm?: number | null;
  od_pass?: boolean;
  outer_diameter_error_mm?: number | null;
  outer_diameter_pass?: boolean;
  measured_core_diameter_mm: number;
  expected_core_diameter_mm?: number | null;
  core_error_mm?: number | null;
  core_pass?: boolean;
  core_diameter_error_mm?: number | null;
  core_diameter_pass?: boolean;
  measured_radial_rake_deg?: number | null;
  radial_rake_error_deg?: number | null;
  radial_rake_pass?: boolean;
  web_thickness_ratio?: number | null;
  web_ratio_pass?: boolean;
  gullet_area_mm2?: number | null;
  gullet_area_pass?: boolean;
  open_core_defect?: boolean;
  rake_hook_overcut?: boolean;
  adjacent_flank_gouged?: boolean;
  rake_profile_2d?: Vec2[];
  measured_od_primary_deg: number | null;
  od_primary_error_deg: number | null;
  od_primary_pass: boolean;
  measured_od_secondary_deg: number | null;
  od_secondary_error_deg: number | null;
  od_secondary_pass: boolean;
  measured_od_land_width_mm: number;
  od_land_error_mm: number | null;
  od_land_pass: boolean;
  undercut_detected: boolean;
  undercut_reasons: string[];
  overcut_detected: boolean;
  overcut_reasons: string[];
  facets: MetrologyFacetDTO[];
  profile_2d: Vec2[];
  slice_plane: MetrologySlicePlaneDTO;
  flute_pass: boolean;
}

export interface RadialSliceCertificationSummaryDTO {
  z_slice_mm: number;
  slice_pass: boolean;
  od_pass?: boolean;
  core_pass?: boolean;
  expected_core_diameter_mm?: number | null;
  measured_outer_diameter_mm: number;
  measured_core_diameter_mm: number;
  web_thickness_ratio?: number | null;
  total_chip_space_area_mm2?: number | null;
  flute_results: RadialFluteSliceResultDTO[];
}

export interface BallNoseFluteCertificationResultDTO {
  flute_index: number;
  nose_kind: "ball_nose" | "corner_radius";
  meridian_angle_deg: number;
  commanded_c_at_blend_deg: number;
  slice_azimuth_deg: number;
  nominal_nose_radius_mm: number;
  measured_nose_radius_mm: number;
  nose_radius_error_mm: number | null;
  nose_radius_pass: boolean;
  nose_profile_max_dev_mm: number;
  nose_profile_pass: boolean;
  measured_ball_primary_deg: number | null;
  ball_primary_error_deg: number | null;
  ball_primary_pass: boolean;
  measured_ball_secondary_deg: number | null;
  ball_secondary_error_deg: number | null;
  ball_secondary_pass: boolean;
  measured_ball_land_width_mm: number;
  ball_land_error_mm: number | null;
  ball_land_pass: boolean;
  center_gouge_detected: boolean;
  center_gouge_reasons: string[];
  blend_gouge_detected: boolean;
  blend_gouge_reasons: string[];
  undercut_detected: boolean;
  undercut_reasons: string[];
  cutting_edge_3d: Vec3[];
  meridional_profile_2d: Vec2[];
  facets: MetrologyFacetDTO[];
  profile_2d: Vec2[];
  slice_plane: MetrologySlicePlaneDTO;
  flute_pass: boolean;
}

export interface Smc600PvtBenchSilSummaryDTO {
  qualification_status: "SIL_SIMULATED_PASS" | "SIL_SIMULATED_FAIL";
  controller_family: "SMC604-BAS" | "SMC606-BAS";
  hardware_connected: false;
  allow_live_hardware: false;
  review_only: 1;
  executed_pvt_tables: number;
  executed_total_steps: number;
  max_active_pvt_axes: number;
  passed_cases: number;
  total_cases: number;
}

export interface GrinderCertificationReportDTO {
  verdict: CertificationVerdict;
  smc604_606_release_authorized: boolean;
  allow_live_hardware: false;
  machine_id: string;
  program_name: string;
  nc_sha256: string;
  stl_sha256: string;
  tool_recipe: GrinderToolRecipeDTO;
  wheel_recipe_id: string | null;
  active_wheel_tool_id: string | null;
  wheel_pockets_used?: Record<string, string>;
  tool_change_count?: number;
  tool_change_retract_safe?: boolean;
  measured_core_taper_deg?: number | null;
  core_taper_error_deg?: number | null;
  core_taper_pass?: boolean;
  targets: CertificationTargetsDTO;
  datum_summary: DatumCertificationSummaryDTO;
  trajectory_safety: TrajectorySafetySummaryDTO;
  subtractive_summary: SubtractiveSummaryDTO;
  flute_results: FluteCertificationResultDTO[];
  radial_slice_results?: RadialSliceCertificationSummaryDTO[];
  ball_nose_results?: BallNoseFluteCertificationResultDTO[];
  gate_checks: Record<string, boolean>;
  failure_reasons: string[];
  elapsed_wall_s: number;
  compile_result?: GcodeCompileResponseDTO;
  smc600_package?: Smc600PackageSummaryDTO | null;
  pvt_package?: Smc600PvtPackageSummaryDTO | null;
  pvt_bench_sil?: Smc600PvtBenchSilSummaryDTO | null;
  probing_summary?: MrAe20ProbingSummaryDTO | null;
  dualwheel_summary?: MrAe20DualWheelSummaryDTO | null;
}

export interface GrinderCertificationRunRequestDTO {
  workspace_sample_filename?: string | null;
  gcode_text?: string | null;
  program_name?: string | null;
  tool_recipe_id?: string | null;
  tool_recipe?: Record<string, unknown> | null;
  flute_c_angles_deg?: number[] | null;
  c0_datum_deg?: number | null;
  wheel_recipe_id?: string | null;
  targets?: Partial<CertificationTargetsDTO> | null;
  datum_mode?: CertificationDatumMode;
  wcs_offsets?: Record<string, Record<string, number>> | null;
  max_steps_per_block?: number;
  sync_to_session?: boolean;
  allow_live_hardware?: false;
}

// ---------------------------------------------------------------------------
// M11 Parametric End-Face Grinder CAM Synthesizer & SMC604/606 DTOs
// ---------------------------------------------------------------------------

export const CAM_SYNTHESIS_ARTIFACT_KINDS = [
  "nc",
  "smc606",
  "json",
  "markdown",
  "stl",
] as const;
export type CamSynthesisArtifactKind =
  (typeof CAM_SYNTHESIS_ARTIFACT_KINDS)[number];

export const SMC600_PACKAGE_ARTIFACT_KINDS = [
  "bas",
  "hmi_recipe",
  "bench_sil_json",
  "bench_sil_md",
] as const;
export type Smc600PackageArtifactKind =
  (typeof SMC600_PACKAGE_ARTIFACT_KINDS)[number];

export const SMC600_PVT_ARTIFACT_KINDS = ["pvt", "bas"] as const;
export type Smc600PvtArtifactKind = (typeof SMC600_PVT_ARTIFACT_KINDS)[number];

export const HELICAL_CYCLE_MODES = [
  "helical_od_gash",
  "complete_regrind",
] as const;
export type HelicalCycleMode = (typeof HELICAL_CYCLE_MODES)[number];

export const BALL_NOSE_CYCLE_MODES = [
  "ball_nose",
  "corner_radius",
  "corner_chamfer",
] as const;
export type BallNoseCycleMode = (typeof BALL_NOSE_CYCLE_MODES)[number];

export const FLUTING_FROM_SOLID_CYCLE_MODES = [
  "fluting_from_solid",
  "complete_tool_multiwheel",
] as const;
export type FlutingFromSolidCycleMode =
  (typeof FLUTING_FROM_SOLID_CYCLE_MODES)[number];

export const FLUTING_END_GEOMETRY_MODES = [
  "flat_end",
  "corner_radius",
  "ball_nose",
  "corner_chamfer",
] as const;
export type FlutingEndGeometryMode =
  (typeof FLUTING_END_GEOMETRY_MODES)[number];

export const MR_AE20_DUALWHEEL_CYCLE_MODES = [
  "mr_ae20_dualwheel_m16",
] as const;
export type MrAe20DualWheelCycleMode =
  (typeof MR_AE20_DUALWHEEL_CYCLE_MODES)[number];

export const MR_AE20_REGRIND_SUBMODES = [
  "endface_only",
  "helical_od_only",
  "complete_single_setup_regrind",
] as const;
export type MrAe20RegrindSubMode = (typeof MR_AE20_REGRIND_SUBMODES)[number];

export type CamSynthesisMode =
  | "endface_m11"
  | HelicalCycleMode
  | BallNoseCycleMode
  | FlutingFromSolidCycleMode
  | MrAe20DualWheelCycleMode;

export type Smc600LatchFamily = "channel_20170308" | "legacy_axis";

export interface MrAe20ProbingSummaryDTO {
  latched_x0_mm: number;
  raw_latched_x0_mm?: number;
  latched_x0_squared_mm?: number;
  raw_measured_stickout_mm?: number;
  faceoff_stock_removed_mm?: number;
  measured_stickout_mm: number;
  nominal_stickout_mm: number;
  stickout_offset_measured_mm?: number;
  stickout_error_um: number;
  c0_datum_deg: number;
  c0_error_deg: number;
  symmetry_period_deg?: number;
  latched_c_raw_deg: number[];
  flute_c_angles_deg: number[];
  recovered_commanded_c_deg: number[];
  helix_twist_comp_deg: number;
  elevation_comp_deg: number;
  axial_overtravel_mm: number;
  rotary_overtravel_mm: number;
  max_peripheral_sweep_mm?: number;
  safe_z_lift_verified: boolean;
  all_flutes_integrity_verified?: boolean;
  detected_flute_count?: number;
  radial_runout_est_mm?: number;
  max_flute_pitch_residual_deg?: number;
}

export interface MrAe20DualWheelSummaryDTO {
  cycle_mode?: MrAe20RegrindSubMode;
  wheel1_wear_mm: number;
  wheel2_wear_mm: number;
  wheel1_effective_radius_mm: number;
  wheel2_effective_radius_mm: number;
  wheel2_width_mm: number;
  wheel1_spacer_clearance_mm?: number;
  z_wheel_primary_world_mm: number;
  z_wheel_secondary_world_mm: number;
  z_axis_primary_mm: number;
  z_axis_secondary_mm: number;
  x_axis_primary_finish_mm: number;
  x_axis_secondary_finish_mm: number;
  min_y_inner_edge_mm: number;
  used_y_step_traverse: boolean;
  faceoff_removed_volume_mm3?: number;
  gash_removed_volume_mm3: number;
  od_removed_volume_mm3?: number;
  chamfer_removed_volume_mm3?: number;
  secondary_land_span_mm: number;
}

export interface Smc600PvtPackageSummaryDTO {
  controller_family: "SMC604-BAS" | "SMC606-BAS";
  review_only: 1;
  allow_live_hardware: false;
  dual_station_latch?: boolean;
  total_pvt_tables: number;
  total_pvt_knots: number;
  tool_change_count?: number;
  tool_change_retract_safe?: boolean;
  static_audit_pass: boolean;
  sdk_export_count: number;
  kinematic_audit_pass: boolean;
  feed_metric_invariant: boolean;
  max_overshoot: number;
  max_helical_sync_error_deg: number;
  basic_sha256: string;
  pvt_json_sha256: string;
}

export interface Smc600PackageSummaryDTO {
  controller_family: "SMC604-BAS" | "SMC606-BAS";
  review_only: 1;
  allow_live_hardware: false;
  hardware_connected: false;
  latch_family: Smc600LatchFamily;
  dual_station_latch?: boolean;
  basic_sha256: string;
  static_audit_pass: boolean;
  sdk_export_count: number;
  verified_smc_symbol_count: number;
  hmi_total_steps: number;
  bench_sil_status: "SIL_SIMULATED_PASS" | "SIL_SIMULATED_FAIL";
  bench_sil_passed_cases: number;
  bench_sil_total_cases: number;
}

export interface EndfaceCamParamsDTO {
  rough_stock_mm: number;
  rough_passes: number;
  finish_passes: number;
  spark_out_passes: number;
  cut_feed_mm_min: number;
  plunge_feed_mm_min: number;
  safe_retract_mm: number;
  include_setter_probe: boolean;
  [key: string]: unknown;
}

export interface HelicalRegrindParamsDTO extends EndfaceCamParamsDTO {
  cycle_mode: HelicalCycleMode;
  include_end_gash: boolean;
  include_gullet_pass?: boolean;
  helix_angle_deg?: number | null;
}

export interface BallNoseCamParamsDTO extends EndfaceCamParamsDTO {
  cycle_mode: BallNoseCycleMode;
  corner_radius_mm: number | null;
  chamfer_width_mm?: number;
  chamfer_angle_deg?: number;
  include_ball_gash: boolean;
  helix_angle_deg?: number | null;
}

export interface FlutingFromSolidParamsDTO extends EndfaceCamParamsDTO {
  cycle_mode: FlutingFromSolidCycleMode;
  end_geometry_mode: FlutingEndGeometryMode;
  target_radial_rake_deg: number;
  core_diameter_start_mm: number | null;
  core_diameter_end_mm: number | null;
  core_taper_deg: number;
  corner_radius_mm: number | null;
  chamfer_width_mm?: number;
  chamfer_angle_deg?: number;
  relief_wheel_recipe_id?: string | null;
  allow_4axis_manual_swivel_setup?: boolean;
  helix_angle_deg?: number | null;
}

export interface MrAe20DualWheelParamsDTO extends EndfaceCamParamsDTO {
  cycle_mode: MrAe20RegrindSubMode;
  verify_all_flutes_integrity: boolean;
  include_corner_chamfer: boolean;
  chamfer_width_mm?: number;
  chamfer_angle_deg?: number;
  stickout_offset_mm: number;
  actual_c0_deg: number;
  wheel1_wear_mm: number;
  wheel2_wear_mm: number;
  wheel2_width_mm: number;
  helix_angle_deg?: number | null;
}

export interface Smc606MotionSegmentDTO {
  segment_index: number;
  phase: string;
  motion_domain:
    | "stationary"
    | "xyz_linear_mm"
    | "rotary_deg"
    | "xyz_c_helical"
    | "xyz_b_c_swept";
  flute_index?: number | null;
  facet_kind?: "primary" | "secondary" | "gullet" | "gash" | "rake_flute" | null;
  pass_index?: number | null;
  active_pocket?: string | null;
  active_wheel_id?: string | null;
  start_axes: Record<string, number>;
  target_axes: Record<string, number>;
  delta_axes: Record<string, number>;
  distance_mm: number;
  rotary_span_deg: number;
  segment_time_s: number;
  spindle_on: boolean;
  is_rapid: boolean;
  arm_probe: boolean;
  latch_mode?: "single_shot_in20" | "single_shot_in21" | null;
  gcode_line?: number | null;
  [key: string]: unknown;
}

export interface Smc606MotionPlanDTO {
  schema_version: string;
  controller_family: "SMC604-BAS" | "SMC606-BAS";
  machine_id: string;
  program_name: string;
  allow_live_hardware: false;
  latch_mode: "single_shot_in20" | "dual_station_in20_in21";
  feed_metric_policy:
    | "per_domain_no_mixed_mm_deg"
    | "helical_contact_arc_mm_pvt"
    | "swept_5axis_contact_arc_mm_pvt";
  c0_datum_deg: number;
  unwrapped_flute_c_deg: number[];
  total_segments: number;
  total_cycle_time_s: number;
  segments: Smc606MotionSegmentDTO[];
  [key: string]: unknown;
}

export interface GrinderCamSynthesizeRequestDTO {
  program_name?: string | null;
  tool_recipe_id?: string | null;
  tool_recipe?: Record<string, unknown> | null;
  flute_c_angles_deg?: number[] | null;
  c0_datum_deg?: number | null;
  helix_angle_deg?: number | null;
  stickout_offset_mm?: number;
  actual_c0_deg?: number;
  wheel1_wear_mm?: number;
  wheel2_wear_mm?: number;
  wheel2_width_mm?: number;
  wheel_recipe_id?: string | null;
  wheel_wear_mm?: number | null;
  relief_wheel_recipe_id?: string | null;
  relief_wheel_wear_mm?: number | null;
  cycle_mode?:
    | HelicalCycleMode
    | BallNoseCycleMode
    | FlutingFromSolidCycleMode
    | MrAe20RegrindSubMode;
  verify_all_flutes_integrity?: boolean;
  include_corner_chamfer?: boolean;
  end_geometry_mode?: FlutingEndGeometryMode;
  target_radial_rake_deg?: number;
  core_diameter_start_mm?: number | null;
  core_diameter_end_mm?: number | null;
  core_taper_deg?: number;
  allow_4axis_manual_swivel_setup?: boolean;
  manual_wheelhead_swivel_deg?: number | null;
  corner_radius_mm?: number | null;
  chamfer_width_mm?: number;
  chamfer_angle_deg?: number;
  include_ball_gash?: boolean;
  include_end_gash?: boolean;
  include_gullet_pass?: boolean;
  faceoff_stock_mm?: number;
  setter_offset_xyz_mm?: [number, number, number];
  pocket_x_approach_clearance_mm?: number;
  max_search_distance_mm?: number;
  probe_fast_feed_mm_min?: number;
  probe_latch_feed_mm_min?: number;
  rough_stock_mm?: number;
  rough_passes?: number;
  finish_passes?: number;
  spark_out_passes?: number;
  cut_feed_mm_min?: number;
  plunge_feed_mm_min?: number | null;
  safe_retract_mm?: number;
  include_setter_probe?: boolean;
  targets?: Partial<CertificationTargetsDTO> | null;
  max_steps_per_block?: number;
  sync_to_session?: boolean;
  run_sil_verification?: boolean;
  dressing_calibration?: {
    wheel1_nominal_diameter_mm?: number;
    wheel2_nominal_diameter_mm?: number;
    wheel1_radial_dress_mm?: number;
    wheel2_radial_dress_mm?: number;
    wheel2_width_mm?: number;
    wheel1_bevel_angle_deg?: number;
    spacer_width_mm?: number;
    min_collet_clearance_mm?: number;
  } | null;
  include_smc600_package?: boolean;
  include_pvt_package?: boolean;
  latch_family?: Smc600LatchFamily;
  allow_live_hardware?: false;
}

export interface GrinderCamSynthesizeResponseDTO
  extends GrinderCertificationReportDTO {
  gcode_text: string;
  smc606_plan: Smc606MotionPlanDTO;
  synthesis_params:
    | EndfaceCamParamsDTO
    | HelicalRegrindParamsDTO
    | BallNoseCamParamsDTO
    | FlutingFromSolidParamsDTO
    | MrAe20DualWheelParamsDTO;
  smc600_package?: Smc600PackageSummaryDTO | null;
  pvt_package?: Smc600PvtPackageSummaryDTO | null;
  pvt_bench_sil?: Smc600PvtBenchSilSummaryDTO | null;
  probing_summary?: MrAe20ProbingSummaryDTO | null;
  dualwheel_summary?: MrAe20DualWheelSummaryDTO | null;
  sil_report?: Record<string, unknown>;
}

// ---------------------------------------------------------------------------
// M18 Shop-Floor Operator Touch HMI, Register Map & Commissioning DTOs
// ---------------------------------------------------------------------------

export const OPERATOR_HMI_LANGUAGES = ["vi", "en"] as const;
export type OperatorHmiLanguage = (typeof OPERATOR_HMI_LANGUAGES)[number];

export const OPERATOR_HMI_TABS = [
  "recipe",
  "jog",
  "calibration",
  "commissioning",
] as const;
export type OperatorHmiTabId = (typeof OPERATOR_HMI_TABS)[number];

export type OperatorLayoutMode = "landscape_split" | "portrait_stack";

export const HMI_MODBUS_REGISTER_TYPES = [
  "IEEE_FLOAT32",
  "INT32",
  "COIL",
] as const;
export type HmiModbusRegisterType = (typeof HMI_MODBUS_REGISTER_TYPES)[number];

export type HmiFieldType = "number" | "select" | "boolean";
export type HmiScalarValue = boolean | number | string;

export interface LocalizedLabelDTO {
  label_vi: string;
  label_en: string;
}

export interface HmiModbusRegisterBindingDTO {
  register_type: HmiModbusRegisterType;
  address: number;
  description?: string;
}

export interface HmiSelectOptionDTO {
  value: string;
  label: LocalizedLabelDTO;
}

export interface HmiParameterFieldDTO {
  field_id: string;
  label: LocalizedLabelDTO;
  field_type: HmiFieldType;
  default_value: HmiScalarValue;
  min_value?: number | null;
  max_value?: number | null;
  step?: number | null;
  unit: string;
  options: HmiSelectOptionDTO[];
  requires_pin: boolean;
  visible: boolean;
  modbus_register?: HmiModbusRegisterBindingDTO | null;
  cam_param_key?: string | null;
}

export interface HmiParameterGroupDTO {
  group_id: string;
  label: LocalizedLabelDTO;
  tab_target: "recipe" | "calibration";
  fields: HmiParameterFieldDTO[];
}

export interface HmiQuickPresetDTO {
  preset_id: string;
  label: LocalizedLabelDTO;
  badge: string;
  visible: boolean;
  tool_recipe_id?: string | null;
  parameter_overrides: Record<string, HmiScalarValue>;
}

export interface HmiTouchJogConfigDTO {
  jog_steps_mm: number[];
  jog_steps_deg: number[];
  slow_feed_mm_min: number;
  fast_feed_mm_min: number;
  rotary_slow_deg_min: number;
  rotary_fast_deg_min: number;
}

export interface OperatorHmiProfileDTO {
  schema_version: "operator_hmi.v1";
  machine_id: string;
  machine_category: MachineCategory;
  controller_dialect: "SMC604-BAS" | "SMC606-BAS" | "SMC606-IEC";
  default_language: OperatorHmiLanguage;
  lite_2d_default: boolean;
  title: LocalizedLabelDTO;
  subtitle: LocalizedLabelDTO;
  engineer_pin_sha256: string;
  default_air_cut_z_offset_mm: number;
  default_air_cut_x_retract_mm: number;
  quick_presets: HmiQuickPresetDTO[];
  parameter_groups: HmiParameterGroupDTO[];
  jog_config: HmiTouchJogConfigDTO;
}

export type OperatorRegisterMapFormat = "json" | "csv" | "markdown";
export type CommissioningArtifactKind =
  | "bas"
  | "checklist_md"
  | "checklist_json"
  | "air_cut_nc"
  | "air_cut_bas"
  | "air_cut_pvt";

export interface DualWheelMicrometerCalibrationResponseDTO {
  wheel1_nominal_diameter_mm: number;
  wheel2_nominal_diameter_mm: number;
  wheel1_measured_diameter_mm: number;
  wheel2_measured_diameter_mm: number;
  wheel1_radial_dress_mm: number;
  wheel2_radial_dress_mm: number;
  wheel1_effective_radius_mm: number;
  wheel2_effective_radius_mm: number;
  wheel2_width_mm: number;
  spacer_width_mm: number;
  wheel1_bevel_angle_deg: number;
  min_measured_collet_clearance_mm: number;
  collet_clearance_pass: boolean;
}

export interface CommissioningPackSummaryDTO {
  machine_id: string;
  controller_family: "SMC604-BAS" | "SMC606-BAS";
  program_name: string;
  review_only: 1;
  allow_live_hardware: false;
  hardware_connected: false;
  tested_sensor_pins: string[];
  tested_axes: string[];
  static_audit_pass: boolean;
  sdk_export_count: number;
  basic_sha256: string;
  sil_qualification_status: "SIL_SIMULATED_PASS" | "SIL_SIMULATED_FAIL";
  sensor_idle_and_tap_pass: boolean;
  stuck_and_inverted_polarity_detected: boolean;
  axis_jog_and_return_pass: boolean;
  max_return_position_residual: number;
}

export interface AirCutSummaryDTO {
  machine_id: string;
  program_name: string;
  review_only: 1;
  allow_live_hardware: false;
  air_cut_z_offset_mm: number;
  air_cut_x_retract_mm: number;
  force_spindle_off: boolean;
  soft_limits_pass: boolean;
  critical_collision_count: number;
  workpiece_contact_count: number;
  collet_collision_count: number;
  setter_collision_count: number;
  min_clearance_mm: number;
  total_frames: number;
  has_basic_package: boolean;
  has_pvt_package: boolean;
}

export interface GenerateCommissioningResponseDTO {
  machine_id: string;
  review_only: 1;
  allow_live_hardware: false;
  commissioning_pack: CommissioningPackSummaryDTO;
  air_cut_summary: AirCutSummaryDTO | null;
}
