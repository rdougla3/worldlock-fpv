export type BackendMode = 'sitl' | 'hardware';

export type WorkflowStageId =
  | 'setup'
  | 'fleet'
  | 'scan'
  | 'editor'
  | 'race';

export interface AcroRates {
  center_sensitivity_deg_s: number;
  max_rate_deg_s: number;
  expo: number;
  stick_deadband: number;
}

export type WfbTransportMode = 'usb_wfb_direct' | 'mast_bridge_udp';

export interface StationSettings {
  backend_mode: BackendMode;
  wfb_config: {
    transport_mode?: WfbTransportMode;
    interfaces: string[];
    channel_5ghz: number;
    bandwidth_mhz: number;
    fec_k: number;
    fec_n: number;
    tx_power_dbm: number;
    mast_bind_host?: string;
    mast_video_udp_port?: number;
    mast_telemetry_udp_port?: number;
    mast_control_endpoint?: string;
  };
  rtk_base_config: {
    serial_port: string;
    baud_rate: number;
    mode: string;
    survey_min_duration_s: number;
    survey_acc_limit_m: number;
    fixed_lat_deg: number;
    fixed_lon_deg: number;
    fixed_alt_ellipsoid_m: number;
  };
  drm_outputs: {
    dri_card_path: string;
    primary_goggle_connector: string;
    preferred_refresh_hz: number;
    enable_spectator_window: boolean;
  };
  tile_providers: {
    active_provider: string;
    offline_cache_enabled: boolean;
    custom_xyz_url: string;
  };
  updated_at_ms: number;
}

export interface StationReadiness {
  backend_mode: BackendMode;
  host_os?: string;
  overall_ready: boolean;
  drm_goggle_audit: {
    presenter_backend?: string;
    dri_card_path: string;
    preferred_connector: string;
    device_opened: boolean;
    async_page_flip_supported: boolean;
    has_eligible_direct_goggle: boolean;
    spectator_window_fallback_ready: boolean;
    connectors: Array<{
      connector_id: number;
      name: string;
      connected: boolean;
      busy_desktop: boolean;
      max_refresh_hz: number;
      eligible_direct_lease_90_120hz: boolean;
    }>;
  };
  wfb_rf_audit: {
    ready: boolean;
    mode: string;
    transport_mode?: WfbTransportMode;
    channel_5ghz: number;
    fec_k: number;
    fec_n: number;
    mast_bridge?: {
      socket_listening: boolean;
      video_udp_port: number;
      telemetry_udp_port: number;
      control_endpoint: string;
      heartbeat_fresh: boolean;
      heartbeats_received: number;
      peer_poses_received: number;
      rssi_dbm: number;
      mast_node_id: string;
    };
    detected_wireless_nics: Array<{
      interface: string;
      driver: string;
      wfb_injection_capable: boolean;
    }>;
  };
  rtk_base_audit: {
    ready: boolean;
    configured_port: string;
    port_detected: boolean;
    detected_serial_ports: string[];
    fix_status: string;
    satellites_tracked: number;
    survey_accuracy_m: number;
    datum_wgs84: {
      lat_deg: number;
      lon_deg: number;
      alt_ellipsoid_m: number;
    };
  };
  pad_ritual_audit: {
    ready: boolean;
    tag_family: string;
    survey_baseline_m: number;
    board_center_enu_m: [number, number, number];
    azimuth_lock_budget_deg: number;
    position_lock_budget_cm: number;
  };
  usb_hid_radios: Array<{
    evdev_path: string;
    device_name: string;
    num_abs_axes: number;
    matches_elrs_edgetx: boolean;
  }>;
}

export interface PilotProfile {
  pilot_id: string;
  callsign: string;
  display_name: string;
  accent_color_hex: string;
  channel_map: 'AETR' | 'TAER' | 'RETA';
  roll_rates: AcroRates;
  pitch_rates: AcroRates;
  yaw_rates: AcroRates;
  created_at_ms?: number;
  is_archived?: boolean;
}

export interface RadioProfile {
  radio_id: string;
  friendly_name: string;
  elrs_uid_hex: string;
  elrs_model_id: number;
  usb_hid_fingerprint: string;
  default_pilot_id: string;
  last_seen_at_ms?: number;
}

export interface RecommendedPilotMatch {
  drone_id: string;
  pilot_id: string;
  radio_id: string;
  match_reason: 'bound_radio' | 'last_assigned_pilot' | 'unassigned';
}

export interface LiveDroneState {
  drone_id: string;
  callsign: string;
  online: boolean;
  armed: boolean;
  airborne: boolean;
  flight_mode: string;
  elrs_bind_state: 'UNBOUND' | 'LISTENING_BIND' | 'BOUND_IDLE' | 'LINK_ACTIVE';
  bind_window_remaining_s: number;
  bound_radio_id: string;
  recommended_pilot_id: string;
  recommended_match_reason: string;
  elrs_rssi_dbm: number;
  elrs_lq_pct: number;
  sticks_rpyt: [number, number, number, number];
  battery_voltage_v: number;
  battery_remaining_pct: number;
  rtk_fixed: boolean;
  pad_origin_locked: boolean;
  wfb_rssi_dbm: number;
  wfb_fec_recovered: number;
  wfb_lost_packets: number;
  pos_enu_m: [number, number, number];
  vel_enu_mps: [number, number, number];
  quat_enu_xyzw: [number, number, number, number];
}

export interface DroneEntry {
  drone_id: string;
  callsign: string;
  hardware_serial: string;
  som_profile: string;
  wfb_link_id: number;
  mavlink_sysid: number;
  bound_radio_id: string;
  last_pilot_id: string;
  cumulative_flight_s: number;
  recommended_match?: RecommendedPilotMatch;
  live?: LiveDroneState;
}

export interface ArenaEntry {
  arena_id: string;
  name: string;
  pad_lat_deg: number;
  pad_lon_deg: number;
  pad_alt_ellipsoid_m: number;
  geofence_geojson: string;
  min_alt_enu_m: number;
  max_alt_enu_m: number;
  safety_inset_m: number;
  scanned_glb_path: string;
  mesh_quality: Record<string, unknown>;
  created_at_ms?: number;
}

export interface ScanJobStatus {
  running: boolean;
  arena_id: string;
  drone_id: string;
  stage: string;
  progress_pct: number;
  captured_keyframes: number;
  total_keyframes: number;
  message: string;
  out_glb_path: string;
  mesh_stats: Record<string, unknown>;
}

export type AnimationMode =
  | 'none'
  | 'floating_bob_and_breathe'
  | 'grounded_breathe'
  | 'spin_and_bob';

export interface EntityAnimationSpec {
  mode: AnimationMode;
  bob_amp_m: number;
  bob_freq_hz: number;
  scale_amp_ratio: number;
  scale_freq_hz: number;
  corner_pulse_m: number;
  emissive_pulse_ratio: number;
  spin_deg_s: number;
  phase_offset_rad: number;
}

export interface EntityDefinition {
  def_id: string;
  category: 'gate' | 'pickup' | 'enemy' | 'hazard' | 'prop';
  display_name: string;
  mesh_source: {
    shape_kind: 'rect_gate' | 'dive_ring' | 'start_arch' | 'octahedron';
    half_width_m: number;
    half_height_m: number;
    bar_thickness_m: number;
    rgba: [number, number, number, number];
  };
  collider: Record<string, unknown>;
  default_animation: EntityAnimationSpec;
  behaviors_schema: Record<string, unknown>;
  v1_enabled: boolean;
}

export interface ScenarioEntity {
  instance_id: string;
  scenario_id?: string;
  def_id: string;
  label: string;
  sequence_index: number | null;
  pos_enu_m: [number, number, number];
  quat_enu_xyzw: [number, number, number, number];
  scale_xyz: [number, number, number];
  placement_mode: 'ground_snap' | 'free_3d';
  animation_override: Partial<EntityAnimationSpec>;
  behaviors_override: Record<string, unknown>;
}

export interface ScenarioEntry {
  scenario_id: string;
  arena_id: string;
  name: string;
  scenario_type: string;
  rules: {
    lap_count: number;
    require_ordered_gates: boolean;
    countdown_seconds: number;
    time_limit_s?: number;
  };
  entities: ScenarioEntity[];
  created_at_ms?: number;
  updated_at_ms?: number;
}

export interface RaceGateSplit {
  split_id: number;
  session_id: string;
  participant_id: string;
  pilot_id: string;
  drone_id: string;
  lap_number: number;
  from_gate_seq: number;
  to_gate_seq: number;
  t_cross_steady_us: number;
  t_exp_mid_us: number;
  split_duration_us: number;
  crossing_speed_mps: number;
  portal_offset_y_m: number;
  portal_offset_z_m: number;
}

export interface RaceLap {
  lap_id: number;
  session_id: string;
  participant_id: string;
  pilot_id: string;
  drone_id: string;
  lap_number: number;
  lap_duration_us: number;
  is_clean_lap: boolean;
  mean_speed_mps: number;
  peak_omega_deg_s: number;
  peak_accel_g: number;
}

export interface LiveRacerStanding {
  participant_id: string;
  drone_id: string;
  drone_callsign: string;
  pilot_id: string;
  pilot_callsign: string;
  pilot_color_hex: string;
  status: string;
  rank: number;
  current_lap: number;
  laps_completed: number;
  target_laps: number;
  next_gate_seq: number;
  last_cleared_gate_seq: number;
  last_split_ms: number;
  current_lap_elapsed_ms: number;
  best_lap_ms: number;
  total_race_time_ms: number;
  speed_mps: number;
  pos_enu_m: [number, number, number];
}

export interface LiveRaceSnapshot {
  active: boolean;
  session_id: string;
  scenario_id: string;
  arena_id: string;
  state: 'idle' | 'staging' | 'countdown' | 'active' | 'completed' | 'aborted';
  countdown_remaining_s: number;
  target_laps: number;
  total_gates: number;
  blackbox_dir: string;
  standings: LiveRacerStanding[];
  recent_splits: RaceGateSplit[];
  laps: RaceLap[];
}

export interface BlackboxArtifact {
  artifact_id: string;
  session_id: string;
  participant_id: string;
  drone_id: string;
  pilot_id: string;
  video_sei_h265_path: string;
  telemetry_jsonl_path: string;
  fc_rc_jsonl_path: string;
  events_jsonl_path: string;
  perf_report_json_path: string;
  recorded_frames: number;
  coasted_frames: number;
  wfb_fec_recovered_pkts: number;
  wfb_lost_pkts: number;
  total_bytes: number;
  perf_report?: Record<string, unknown>;
}

export interface EventSessionSummary {
  session_id: string;
  scenario_id: string;
  arena_id: string;
  backend_mode: string;
  state: string;
  started_at_us: number;
  ended_at_us: number;
  blackbox_dir: string;
  participants: Array<{
    participant_id: string;
    drone_id: string;
    pilot_id: string;
    radio_id: string;
    drm_connector: string;
    status: string;
    laps_completed: number;
    total_race_time_us: number;
    best_lap_time_us: number;
    finish_rank: number;
  }>;
}
