export interface GeoPoint {
  lat: number;
  lon: number;
}

export interface NoFlyZone {
  nfz_id: string;
  name: string;
  polygon: GeoPoint[];
  min_alt_m: number;
  max_alt_m: number;
  buffer_m: number;
  reason: string;
}

export interface AirframeProfile {
  model_name: string;
  cruise_speed_mps: number;
  max_airspeed_mps: number;
  hover_drain_pct_per_min: number;
  cruise_drain_pct_per_min: number;
  climb_drain_pct_per_10m: number;
  sensor_width_mm: number;
  focal_length_mm: number;
  image_width_px: number;
  has_thermal: boolean;
}

export interface SafetyEnvelope {
  max_wind_kmh: number;
  max_gust_spread_kmh: number;
  min_launch_battery_pct: number;
  reserve_landing_battery_pct: number;
  min_safe_alt_m: number;
  max_inspection_alt_m: number;
  max_gsd_cm_px: number;
  min_gps_sats: number;
  min_gps_fix_type?: number;
  max_hdop: number;
  max_vdop?: number;
  max_ekf_variance?: number;
  max_vibration_rms?: number;
  min_cell_voltage_v?: number;
  min_battery_temp_c?: number;
  max_battery_temp_c?: number;
  min_link_quality_pct: number;
  min_visibility_score: number;
  max_glare_ratio: number;
}

export interface ScenarioDef {
  scenario_id: string;
  title: string;
  challenge: string;
  expected: string;
  alarm: Record<string, unknown>;
  defaults: Record<string, unknown>;
}

export interface SiteProfile {
  site_id: string;
  name: string;
  region: string;
  industry: string;
  description: string;
  dock_id: string;
  drone_id: string;
  dock_home: GeoPoint;
  perimeter: GeoPoint[];
  no_fly_zones: NoFlyZone[];
  airframe: AirframeProfile;
  safety: SafetyEnvelope;
  scenarios: ScenarioDef[];
  zone_frames: Record<string, string>;
}

export interface Waypoint {
  seq: number;
  lat: number;
  lon: number;
  alt_m: number;
  speed_mps: number;
  action: "TAKEOFF" | "WAYPOINT" | "INSPECT" | "REPOSITION" | "RTH" | "LAND";
  gimbal_pitch_deg: number;
  heading_deg: number;
}

export interface FlightPlan {
  waypoints: Waypoint[];
  rth_waypoints: Waypoint[];
  direct_distance_m: number;
  routed_distance_m: number;
  total_roundtrip_m: number;
  detour_applied: boolean;
  avoided_nfz_ids: string[];
  min_nfz_clearance_m: number;
  valid: boolean;
  reason: string;
}

export interface EnergyBudget {
  estimated_flight_time_s: number;
  outbound_drain_pct: number;
  hover_drain_pct: number;
  rth_drain_pct: number;
  total_drain_pct: number;
  start_battery_pct: number;
  projected_landing_battery_pct: number;
  reserve_required_pct: number;
  safe: boolean;
  wind_triangle_feasible?: boolean;
  min_groundspeed_mps?: number;
  max_crab_angle_deg?: number;
}

export interface DynamicObstacleTrack {
  track_id: string;
  label: string;
  category: "crane" | "vessel_mast" | "uav" | "manned_aircraft" | "bird_flock" | "unknown";
  sensor_sources: string[];
  lat: number;
  lon: number;
  alt_m: number;
  vx_mps: number;
  vy_mps: number;
  vz_mps: number;
  radius_m: number;
  distance_m: number;
  inside_envelope: boolean;
  t_cpa_s: number | null;
  d_cpa_m: number | null;
  ttc_s: number | null;
  threat_level: "NONE" | "MONITOR" | "WARNING" | "CRITICAL";
  predicted_lat: number | null;
  predicted_lon: number | null;
  predicted_alt_m: number | null;
}

export interface AvoidanceDecision {
  action:
    | "NONE"
    | "LATERAL_DETOUR_RIGHT"
    | "LATERAL_DETOUR_LEFT"
    | "VERTICAL_CLIMB"
    | "HOLD_YIELD";
  triggered_by_track_id: string | null;
  offset_east_m: number;
  offset_north_m: number;
  offset_alt_m: number;
  geofence_safe: boolean;
  battery_safe: boolean;
  extra_battery_pct: number;
  reason: string;
}

export interface PerceptionEnvelope {
  half_width_m: number;
  half_height_m: number;
  heading_deg: number;
  corners: GeoPoint[];
  active_sensors: string[];
  status: "CLEAR" | "TRACKING" | "AVOIDING";
  tracks: DynamicObstacleTrack[];
  avoidance: AvoidanceDecision;
}

export interface TelemetrySnapshot {
  dock_id: string;
  drone_id: string;
  state: string;
  telemetry_source?: "SIMULATED" | "MAVLINK_LIVE" | "ROS2_LIVE" | "COMPANION_LIVE";
  altitude_datum?: "AGL_RELATIVE" | "WGS84_AMSL";
  dock_online: boolean;
  battery_pct: number;
  voltage_v: number;
  min_cell_voltage_v?: number | null;
  battery_current_a?: number;
  battery_temp_c?: number | null;
  wind_kmh: number;
  wind_gust_spread_kmh: number;
  altitude_m: number;
  groundspeed_mps: number;
  lat: number;
  lon: number;
  heading_deg: number;
  roll_deg?: number;
  pitch_deg?: number;
  gps_sats: number;
  gps_fix_type?: number;
  hdop: number;
  vdop?: number;
  ekf_healthy?: boolean;
  ekf_pos_horiz_ratio?: number;
  ekf_mag_ratio?: number;
  vibration_rms?: number;
  accel_clipping?: number;
  sensor_health_ok?: boolean;
  link_quality_pct: number;
  rssi_dbm?: number | null;
  noise_dbm?: number | null;
  snr_db?: number | null;
  rc_rssi_pct?: number | null;
  gimbal_pitch_deg: number;
  camera_mode: "eo" | "thermal";
  armed: boolean;
  estop_active: boolean;
  landed_state?: string;
  perception_envelope?: PerceptionEnvelope | null;
  timestamp: string;
}

export interface PerceptionQuality {
  brightness: number;
  glare_ratio: number;
  dark_ratio: number;
  sharpness: number;
  laplacian_var: number;
  visibility_score: number;
  altitude_m: number;
  gsd_cm_px: number;
  passed: boolean;
  recoverable: boolean;
  hold_reason: string | null;
  recommended_action: string | null;
}

export interface RecoveryAttempt {
  attempt: number;
  trigger_reason: string;
  action_taken: string;
  new_altitude_m: number;
  new_camera_mode: "eo" | "thermal";
  new_gimbal_pitch_deg: number;
  battery_after_pct: number;
  new_quality: PerceptionQuality;
  succeeded: boolean;
}

export interface VisionResult {
  provider: string;
  detected: boolean;
  label: string;
  confidence: number;
  summary: string;
  bbox: number[] | null;
  detections: Array<{ label: string; confidence: number; bbox?: number[] | null }>;
  camera_mode: "eo" | "thermal";
  quality: PerceptionQuality;
  frame_name: string;
  frame_source?: "simulator" | "live_http" | "live_rtsp" | "operator_upload";
}

export interface MemoryEntry {
  memory_id: string;
  site_id: string;
  zone_id: string;
  lat: number;
  lon: number;
  object_label: string;
  operator_note: string;
  ttl_hours: number | null;
  expires_at: string | null;
  hit_count: number;
  allow_suppress_critical: boolean;
  created_at: string;
}

export interface MemoryMatch {
  memory_id: string;
  site_id: string;
  zone_id: string;
  lat: number;
  lon: number;
  object_label: string;
  operator_note: string;
  distance_m: number;
  similarity: number;
}

export interface TraceStep {
  step_index: number;
  agent: string;
  action: string;
  status: string;
  latency_ms: number;
  inputs: Record<string, unknown>;
  outputs: Record<string, unknown>;
  timestamp: string;
}

export interface FlinkDelivery {
  delivery_id: string;
  mission_id: string;
  target_url: string;
  event_type: string;
  status_code: number;
  success: boolean;
  latency_ms: number;
  signature_sha256: string;
  payload: Record<string, unknown>;
  error: string | null;
  timestamp: string;
}

export interface DispatchDecision {
  go: boolean;
  reason_code: string;
  summary: string;
  checks: Array<{ rule: string; passed: boolean; observed: unknown; limit: unknown }>;
}

export interface MissionRecord {
  mission_id: string;
  site_id: string;
  created_at: string;
  adapter_used: string;
  autonomy_mode: string;
  approval_status: "AUTO" | "PENDING" | "APPROVED" | "REJECTED";
  alarm: {
    alarm_id: string;
    site_id?: string | null;
    source: string;
    zone_id: string;
    lat: number;
    lon: number;
    rule: string;
    severity: string;
    scenario?: string | null;
  };
  telemetry: TelemetrySnapshot;
  telemetry_history: TelemetrySnapshot[];
  flight_plan: FlightPlan | null;
  energy_budget: EnergyBudget | null;
  dispatch: DispatchDecision;
  initial_vision: VisionResult | null;
  recovery_attempts: RecoveryAttempt[];
  vision: VisionResult | null;
  memory_match: MemoryMatch | null;
  final_verdict: string;
  summary: string;
  prev_audit_sha256: string;
  audit_sha256: string;
  total_latency_ms: number;
  traces: TraceStep[];
  flink_delivery: FlinkDelivery | null;
}

export interface FleetConfig {
  active_site_id: string;
  drone_adapter: "digital_twin" | "mavlink" | "ros2_bridge" | "http_companion";
  autonomy_mode: "AUTONOMOUS" | "SUPERVISED" | "MANUAL_STANDBY";
  mavlink_uri: string;
  mavlink_signing_secret?: string;
  ros2_bridge_url: string;
  companion_url: string;
  camera_snapshot_url: string;
  live_video_url?: string;
  estop_active: boolean;
  estop_reason: string | null;
}

export interface FleetStatus {
  config: FleetConfig;
  adapter_status: Record<string, unknown>;
  active_site: SiteProfile;
  vlm_provider: string;
  stats: Record<string, number>;
}

export interface AuditVerification {
  valid: boolean;
  checked_missions: number;
  head_hash: string;
  broken_at_mission_id: string | null;
  details: string;
  checked_ledger_entries?: number;
  ledger_head_hash?: string;
}

export interface LedgerEntry {
  seq: number;
  entry_id: string;
  entry_type: string;
  mission_id: string | null;
  site_id: string | null;
  actor: string;
  prev_hash: string;
  entry_hash: string;
  payload: Record<string, unknown>;
  created_at: string;
}

export interface SystemFsmStatus {
  fsm: {
    state: string;
    estop_active: boolean;
    active_mission_id: string | null;
    transition_count: number;
    recent_transitions: Array<{
      seq: number;
      from_state: string;
      to_state: string;
      mission_id: string | null;
      reason: string;
      timestamp: string;
    }>;
  };
  event_bus: {
    total_published: number;
    topics: Record<string, number>;
    subscribers: Record<string, number>;
  };
}

export interface DebugAnswer {
  answer: string;
  cited_missions: string[];
  evidence: Array<Record<string, unknown>>;
  provider: string;
  latency_ms: number;
}
