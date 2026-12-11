// Filled from the server's single JSON before the camera/control buttons unlock.
export const GESTURE = {};
export const TRANSPORT = {};
const requiredGesture=["binding_ms", "binding_score_min", "identity_score_min", "mode_confirm_ms", "motion_score_min", "close_score_min", "open_score_min", "recovery_ms", "recovery_samples", "maximum_age_ms", "wrist_dead_zone", "motion_gain", "max_step_m", "frame_gap_ms", "binding_wrist_drift", "recovery_wrist_jump", "speed_scale_min", "speed_scale_max", "speed_scale_default", "frame_edge_margin", "minimum_palm_px", "minimum_world_palm_m", "wrist_still_ms", "wrist_motion_threshold", "aperture_takeover_tolerance_m", "palm_score_min", "extended_angle_deg", "flexed_angle_deg", "extended_straightness", "flexed_straightness", "tip_mcp_ratio_min", "min_bone_px", "thumb_angle_deg", "thumb_straightness", "aperture_frame_gap_ms", "aperture_sample_spread", "aperture_binding_ms", "aperture_min_samples", "aperture_close_ratio_max", "aperture_open_ratio_min", "aperture_span_min", "shape_extended_straightness_min", "shape_extended_reach_min", "shape_flexed_straightness_max", "shape_flexed_reach_max", "shape_thumb_spread_min", "shape_thumb_tucked_max", "shape_fist_thumb_clearance_max", "shape_like_thumb_clearance_min", "shape_like_thumb_straightness_min", "rock_confirm_ms", "rock_max_gap_ms"];
const requiredTransport=["request_timeout_ms", "upload_timeout_ms", "clock_sync_refresh_ms", "transit_window_ms", "transit_reserve_min_ms", "transit_slack_ms", "transit_samples", "pending_frames", "poll_interval_ms", "scene_interval_ms", "mode_confirmation_s", "bridge_request_timeout_s", "bridge_start_timeout_s", "status_stale_ms", "history_items", "recognition_drain_ms", "recognition_drain_poll_ms", "sdk_wallclock_tolerance_s", "sdk_clock_jump_s", "journal_flush_ms", "journal_capacity", "journal_batch_size", "journal_batch_max", "measurement_id_max_chars", "transport_max_bytes", "client_id_max_chars", "hand_video_bps", "hand_video_chunk_ms", "hand_video_pending_bytes", "http_max_bytes", "bridge_outgoing_capacity", "mode_poll_s", "bridge_start_poll_s"];
export function configureControls(gesture,transport) {
  for(const [source,keys] of [[gesture,requiredGesture],[transport,requiredTransport]]) {
    if(!source||keys.some(key=>!Object.hasOwn(source,key)))throw Error('控制配置不完整，请刷新或核对服务版本');
  }
  for (const [target,source] of [[GESTURE,gesture],[TRANSPORT,transport]]) {
    if(!source||typeof source!=='object'||!Object.keys(source).length)throw Error('控制配置尚未加载');
    for(const value of Object.values(source))if(!Number.isFinite(value)||value<0)throw Error('控制配置包含无效数值');
    for(const key of Object.keys(target))delete target[key];
    Object.assign(target,source);
  }
}
