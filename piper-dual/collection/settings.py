"""Single source of operator-adjustable limits; no numeric policy defaults."""
import copy
import os
import json
from functools import lru_cache
from pathlib import Path

CONFIG_DIR=Path(os.environ.get('PIPER_DUAL_CONFIG',Path(__file__).resolve().parents[1]/'config'))
SETTINGS_PATH=CONFIG_DIR/'control.json'

@lru_cache(maxsize=1)
def _load():
    with SETTINGS_PATH.open(encoding='utf8') as source:
        return validate_settings(normalize(json.load(source)))

def settings(section=None):
    value=_load()
    return copy.deepcopy(value if section is None else value[section])

def parameter(values,key):
    return values[key] if key in values else _load()[key]

REQUIRED={'commissioning': ['enable_speed_policy',
                   'feedback_timeout_s',
                   'poll_s',
                   'stationary_s',
                   'stationary_deg',
                   'external_control_quiet_s',
                   'external_motion_quiet_s',
                   'enable_observe_s',
                   'enable_max_delta_deg',
                   'enable_timeout_s',
                   'inspect_speed_limit_mrad_s',
                   'reset_speed_limit_mrad_s',
                   'reset_stationary_deg',
                   'reset_stationary_s',
                   'reset_timeout_s'],
 'control_policy': ['target_lead_m',
                    'command_accel_m_s2',
                    'command_jerk_m_s3',
                    'stall_timeout_s',
                    'progress_m',
                    'speed_soft_mrad_s',
                    'speed_hard_mrad_s',
                    'speed_confirm_s',
                    'scene_camera_required_for_control',
                    'speed_feedback_max_age_s',
                    'stall_lead_fraction'],
 'data_quality': ['camera_max_age_s', 'recording_frame_gap_s',
                  'scene_camera_startup_retries', 'scene_camera_retry_delay_s'],
 'gesture_parameters': ['binding_ms',
                        'binding_score_min',
                        'identity_score_min',
                        'mode_confirm_ms',
                        'motion_score_min',
                        'close_score_min',
                        'open_score_min',
                        'recovery_ms',
                        'recovery_samples',
                        'maximum_age_ms',
                        'wrist_dead_zone',
                        'motion_gain',
                        'max_step_m',
                        'frame_gap_ms',
                        'binding_wrist_drift',
                        'recovery_wrist_jump',
                        'speed_scale_min',
                        'speed_scale_max',
                        'speed_scale_default',
                        'frame_edge_margin',
                        'minimum_palm_px',
                        'minimum_world_palm_m',
                        'wrist_still_ms',
                        'wrist_motion_threshold',
                        'aperture_takeover_tolerance_m',
                        'palm_score_min',
                        'extended_angle_deg',
                        'flexed_angle_deg',
                        'extended_straightness',
                        'flexed_straightness',
                        'tip_mcp_ratio_min',
                        'min_bone_px',
                        'thumb_angle_deg',
                        'thumb_straightness',
                        'aperture_frame_gap_ms',
                        'aperture_sample_spread',
                        'aperture_binding_ms',
                        'aperture_min_samples',
                        'aperture_close_ratio_max',
                        'aperture_open_ratio_min',
                        'aperture_span_min',
                        'shape_extended_straightness_min',
                        'shape_extended_reach_min',
                        'shape_flexed_straightness_max',
                        'shape_flexed_reach_max',
                        'shape_thumb_spread_min',
                        'shape_thumb_tucked_max',
                        'shape_fist_thumb_clearance_max',
                        'shape_like_thumb_clearance_min',
                        'shape_like_thumb_straightness_min',
                        'rock_confirm_ms',
                        'rock_max_gap_ms'],
 'gripper_check': ['effort_max_raw',
                   'start_extra_mm',
                   'target_min_mm',
                   'end_margin_mm',
                   'start_tolerance_mm',
                   'joint_drift_deg',
                   'joint_speed_mrad_s',
                   'path_margin_mm',
                   'external_control_quiet_s',
                   'settle_timeout_s',
                   'enable_timeout_s',
                   'arrival_tolerance_mm',
                   'stable_drift_mm',
                   'stable_s',
                   'poll_s',
                   'feedback_timeout_s',
                   'preflight_s',
                   'tracking_error_mm',
                   'step_mm',
                   'step_period_s',
                   'hold_s',
                   'hold_drift_mm',
                   'query_timeout_s'],
 'initialization': ['kind',
                    'can',
                    'firmware',
                    'park_bounds_deg',
                    'waypoints_q23_deg',
                    'joint_limits_deg',
                    'step_deg',
                    'intermediate_hold_s',
                    'final_hold_s',
                    'motion_speed_policy',
                    'note',
                    'sdk_speed_percent',
                    'ready_tolerance_deg',
                    'preflight_s',
                    'joint_still_deg',
                    'gripper_still_m',
                    'preflight_timeout_s',
                    'poll_s',
                    'max_first_step_deg',
                    'max_later_step_deg',
                    'initial_delta_tolerance_deg',
                    'max_endpoint_displacement_mm',
                    'path_margin_deg',
                    'arrival_tolerance_deg',
                    'arrival_still_s',
                    'arrival_timeout_s',
                    'hold_drift_deg',
                    'external_control_quiet_s',
                    'external_motion_quiet_s',
                    'preflight_speed_limit_mrad_s',
                    'step_speed_limit_mrad_s',
                    'post_reset_wait_s',
                    'path_tolerance_deg',
                    'max_later_endpoint_displacement_mm',
                    'joint_mode_timeout_s',
                    'joint_mode_poll_s',
                    'joint_mode_drift_deg',
                    'hold_observation_min_s',
                    'hold_observation_max_s'],
 'mock': ['commissioned',
          'workspace_mode',
          'workspace_min_m',
          'workspace_max_m',
          'table_z_m',
          'tool_drop_below_flange_m',
          'table_clearance_m',
          'speed_m_s',
          'max_step_m',
          'gripper_motion_enabled',
          'gripper_min_m',
          'gripper_command_max_m',
          'gripper_max_m',
          'gripper_effort_raw',
          'gripper_sdk_units_per_m',
          'cartesian_move_mode'],
 'reference_capture': ['observation_wait_s',
                       'joint_still_deg',
                       'xyz_still_m',
                       'onsite_clearance_lower_bound_m',
                       'additional_clearance_allowance_m',
                       'retained_clearance_m',
                       'box_half_span_m'],
 'root': ['command_send_hz',
          'commissioned',
          'workspace_min_m',
          'workspace_max_m',
          'table_z_m',
          'tool_drop_below_flange_m',
          'table_clearance_m',
          'axis_map',
          'speed_m_s',
          'max_step_m',
          'gripper_speed_m_s',
          'gripper_max_m',
          'gripper_sdk_units_per_m',
          'gripper_effort_raw',
          'sdk_speed_percent',
          'max_feedback_age_s',
          'watchdog_s',
          'max_command_age_s',
          'max_tracking_error_m',
          'kind',
          'can',
          'firmware',
          'onsite_confirmed',
          'reference',
          'joint_limits_rad',
          'tool_id',
          'camera_mount',
          'cartesian_move_mode',
          'control_policy',
          'workspace_mode',
          'schema_version',
          'gripper_motion_enabled',
          'gripper_min_m',
          'gripper_command_max_m',
          'max_orientation_error_rad',
          'max_joint_delta_rad',
          'fixed_gripper_tolerance_m',
          'max_control_dt_s',
          'gesture_parameters',
          'transport',
          'initialization',
          'commissioning',
          'start_tolerance',
          'mock',
          'data_quality',
          'gripper_check',
          'speed_presets',
          'reference_capture'],
 'start_tolerance': ['joint_rad',
                     'xyz_m',
                     'rpy_rad',
                     'width_m',
                     'still_time_s',
                     'still_joint_rad',
                     'still_xyz_m',
                     'still_width_m'],
 'transport': ['request_timeout_ms',
               'upload_timeout_ms',
               'clock_sync_refresh_ms',
               'transit_window_ms',
               'transit_reserve_min_ms',
               'transit_slack_ms',
               'transit_samples',
               'pending_frames',
               'poll_interval_ms',
               'scene_interval_ms',
               'mode_confirmation_s',
               'bridge_request_timeout_s',
               'bridge_start_timeout_s',
               'status_stale_ms',
               'history_items',
               'recognition_drain_ms',
               'recognition_drain_poll_ms',
               'sdk_wallclock_tolerance_s',
               'sdk_clock_jump_s',
               'journal_flush_ms',
               'journal_capacity',
               'journal_batch_size',
               'journal_batch_max',
               'measurement_id_max_chars',
               'transport_max_bytes',
               'client_id_max_chars',
               'hand_video_bps',
               'hand_video_chunk_ms',
               'hand_video_pending_bytes',
               'http_max_bytes',
               'bridge_outgoing_capacity',
               'mode_poll_s',
               'bridge_start_poll_s']}


def validate_settings(value):
    """Check types and consistency, never impose a second numerical policy ceiling."""
    import math
    def finite(node, path):
        if isinstance(node, dict):
            for key,item in node.items(): finite(item,path+'.'+key)
        elif isinstance(node,list):
            for i,item in enumerate(node):finite(item,path+'['+str(i)+']')
        elif isinstance(node,(int,float)) and not isinstance(node,bool) and not math.isfinite(node):
            raise ValueError('非有限数值：'+path)
    finite(value,'config')
    from .gripper_control import validate_gripper_policy
    validate_gripper_policy(value)
    if type(value.get('command_send_hz')) is not int or value['command_send_hz']<=0:
        raise ValueError('command_send_hz 必须是正整数')
    if 1./value['command_send_hz']>min(value['max_control_dt_s'],value['max_command_age_s'],value['watchdog_s']):
        raise ValueError('命令周期不得超过控制步长时间或输入有效期')
    jerk=value.get('control_policy',{}).get('command_jerk_m_s3')
    if type(jerk) not in (int,float) or not math.isfinite(jerk) or jerk<=0:
        raise ValueError('command_jerk_m_s3 必须为有限正数')
    for group,keys in REQUIRED.items():
        data=value if group=='root' else value.get(group)
        if not isinstance(data,dict):raise ValueError('缺少配置段：'+group)
        missing=set(keys)-set(data)
        if missing:raise ValueError('配置缺少 '+group+'：'+', '.join(sorted(missing)))
    for group in ('gesture_parameters','transport','data_quality'):
        for key,item in value[group].items():
            if type(item) not in (int,float) or item<0:raise ValueError('配置数值无效：'+group+'.'+key)
    if type(value['data_quality']['scene_camera_startup_retries']) is not int:
        raise ValueError('相机首帧重试次数必须为非负整数')
    for key in ('pending_frames','transit_samples','history_items','journal_capacity','journal_batch_size','journal_batch_max'):
        if type(value['transport'][key]) is not int or value['transport'][key]<=0:raise ValueError('传输计数必须为正整数：'+key)
    for key,item in value['transport'].items():
        if item<=0:raise ValueError('传输参数必须大于零：'+key)
    if value['transport']['journal_batch_size']>value['transport']['journal_batch_max']:
        raise ValueError('journal_batch_size 不得大于 journal_batch_max')
    for group in ('initialization','commissioning','gripper_check','reference_capture','control_policy'):
        for key,item in value[group].items():
            if type(item) in (int,float) and item<=0:
                raise ValueError('参数必须大于零：'+group+'.'+key)
    for group,key in [('initialization','motion_speed_policy'),('commissioning','enable_speed_policy')]:
        policy=value[group][key]
        for name in ('speed_soft_mrad_s','speed_hard_mrad_s','speed_confirm_s','speed_feedback_max_age_s'):
            if type(policy.get(name)) not in (int,float) or policy[name]<=0:
                raise ValueError('阶段速度参数无效：'+group+'.'+key+'.'+name)
        if policy['speed_soft_mrad_s']>=policy['speed_hard_mrad_s']:
            raise ValueError('阶段速度软限必须小于硬限：'+group)
    init=value['initialization']
    if type(init['sdk_speed_percent']) is not int or not 1<=init['sdk_speed_percent']<=100:
        raise ValueError('初始化SDK比例超出协议值域')
    if not init['hold_observation_min_s']<=init['intermediate_hold_s']<=init['hold_observation_max_s'] or not init['hold_observation_min_s']<=init['final_hold_s']<=init['hold_observation_max_s']:
        raise ValueError('初始化保持时间不在配置的观察范围内')
    p=value['gesture_parameters']
    if not 0<p['speed_scale_min']<=p['speed_scale_default']<=p['speed_scale_max']:
        raise ValueError('手势速度倍率范围无效')
    if not 0<=p['frame_edge_margin']<.5:raise ValueError('边缘留白不能占满图像')
    for key in ('binding_score_min','identity_score_min','motion_score_min','close_score_min','open_score_min','palm_score_min'):
        if not 0<=p[key]<=1:raise ValueError('置信度必须为0到1：'+key)
    for key in ('binding_ms','maximum_age_ms','frame_gap_ms','max_step_m','recovery_samples','rock_confirm_ms'):
        if p[key]<=0:raise ValueError('手势参数必须大于零：'+key)
    # Hand-shape thresholds keep a gap between "extended" and "flexed" (and
    # between tucked and spread thumbs) so borderline frames stay Unknown/HOLD.
    for low,high in (('shape_flexed_straightness_max','shape_extended_straightness_min'),
                     ('shape_flexed_reach_max','shape_extended_reach_min'),
                     ('shape_thumb_tucked_max','shape_thumb_spread_min'),
                     ('shape_fist_thumb_clearance_max','shape_like_thumb_clearance_min')):
        if not p[low]<p[high]:raise ValueError('手形阈值必须满足 '+low+' < '+high)
    for key in ('shape_extended_straightness_min','shape_like_thumb_straightness_min'):
        if not 0<p[key]<=1:raise ValueError('手形直度阈值必须在0到1之间：'+key)
    if p['rock_max_gap_ms']<p['rock_confirm_ms']:raise ValueError('rock 采样间隔上限不能小于确认时间')
    if not value['speed_presets']:raise ValueError('速度选项为空')
    for preset in value['speed_presets']:
        if not preset.get('label') or not p['speed_scale_min']<=preset['scale']<=p['speed_scale_max']:
            raise ValueError('速度选项超出手势倍率范围')
    return value


def apply_trial(station,safety,profile):
    from .timeline import vector
    from .workspace import validate_workspace,minimum_z,validate_trial_workspace,validate_trial_joints,validate_trial_table
    from .following import validate_policy
    station=copy.deepcopy(station)
    safety=copy.deepcopy(dict(safety,**profile))
    if profile.get('can')!=station['can'] or profile.get('firmware')!=station['expected_firmware']:
        raise ValueError('配置与设备不符')
    if profile.get('onsite_confirmed') is not True:raise ValueError('现场范围尚未确认')
    reference={k:vector(profile['reference'][k],n) for k,n in
               (('xyz_m',3),('rpy_rad',3),('joint_rad',6))}
    reference['width_m']=vector([profile['reference']['width_m']],1)[0]
    if not safety['gripper_min_m']<=reference['width_m']<=safety['gripper_max_m']:
        raise ValueError('参考爪宽不在配置范围内')
    following=profile['kind']=='following_trial_v3'
    lo,hi=validate_workspace(safety,allow_floor_only=following)
    if lo is not None:validate_trial_workspace(profile['kind'],reference['xyz_m'],lo,hi)
    validate_trial_joints(reference['joint_rad'],safety['joint_limits_rad'])
    validate_trial_table(safety,profile['kind'])
    if (lo[2] if lo is not None else reference['xyz_m'][2])<minimum_z(safety):
        raise ValueError('工程参考或工作区低于桌面下限')
    if following:validate_policy(safety['control_policy'],safety)
    else:safety.pop('control_policy',None)
    safety.update(workspace_min_m=lo,workspace_max_m=hi,
        trial=dict(kind=profile['kind'],reference=reference,joint_limits_rad=safety['joint_limits_rad'],
                   max_joint_delta_rad=safety['max_joint_delta_rad'],
                   max_orientation_error_rad=safety['max_orientation_error_rad'],
                   max_motor_speed_mrad_s=(safety['control_policy']['speed_hard_mrad_s'] if following else safety['max_motor_speed_mrad_s']),onsite_confirmed=True))
    station['tool_id']=profile['tool_id']
    for camera in station['cameras']:
        if camera['name']=='policy_rgb':camera['mount']=profile['camera_mount']
    if not station['tool_id'] or not profile['camera_mount']:raise ValueError('需登记工具和相机安装位置')
    from .motion_guard import validate_limits
    validate_limits(safety)
    return station,safety



def normalize(document):
    """One disk configuration, normalized for the field-tested control modules."""
    if document.get('schema_version') != 2: raise ValueError('control.json schema_version must be 2')
    result={}
    for group in GROUP_FIELDS:
        values=document[group]
        if set(values)!=set(GROUP_FIELDS[group]):raise ValueError('配置字段缺失或未知：'+group)
        result.update(values)
    result.update(schema_version=2,gesture_parameters=document['gesture'],
                  transport=document['transport'],mock=document['mock'],startup=document['startup'])
    return result

GROUP_FIELDS = {'motion': ['command_send_hz', 'axis_map', 'speed_m_s', 'max_step_m', 'sdk_speed_percent', 'max_tracking_error_m', 'cartesian_move_mode', 'control_policy', 'max_control_dt_s', 'speed_presets'], 'workspace': ['workspace_mode', 'workspace_min_m', 'workspace_max_m', 'table_z_m', 'tool_drop_below_flange_m', 'table_clearance_m'], 'joints': ['joint_limits_rad', 'max_joint_delta_rad', 'max_orientation_error_rad'], 'gripper': ['gripper_policy', 'gripper_motion_enabled', 'gripper_speed_m_s', 'gripper_min_m', 'gripper_max_m', 'gripper_command_max_m', 'gripper_sdk_units_per_m', 'gripper_effort_raw', 'fixed_gripper_tolerance_m'], 'stop': ['max_feedback_age_s', 'watchdog_s', 'max_command_age_s'], 'recording': ['commissioned', 'start_tolerance', 'data_quality'], 'metadata': ['kind', 'can', 'firmware', 'onsite_confirmed', 'tool_id', 'camera_mount'], 'diagnostics': ['initialization', 'commissioning', 'gripper_check', 'reference_capture', 'reference']}
