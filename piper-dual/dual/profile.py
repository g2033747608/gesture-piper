"""Generate one complete, isolated station profile per physical arm."""
import json
import math
import re
from pathlib import Path

from collection.following import validate_policy
from collection.motion_guard import validate_limits
from collection.settings import normalize, validate_settings
from collection.startup import validate_startup
from collection.timeline import ROOT, vector
from collection.workspace import minimum_z, validate_trial_joints, validate_trial_table, validate_workspace

SIDES = ('left', 'right')


def read(path):
    return json.loads(Path(path).read_text(encoding='utf8'))


def device_id(value, key):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', value):
        raise ValueError('请填写有效的 ' + key)
    return value


def camera_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'usb-[A-Za-z0-9_.:+-]+-video-index0', value):
        raise ValueError('camera_id 应填写 discover 列出的 USB 相机 by-id 文件名')
    return value


def adapter_serial(can):
    dev = (Path('/sys/class/net') / can / 'device').resolve()
    for parent in (dev, *dev.parents):
        if (parent / 'idVendor').is_file():
            serial = parent / 'serial'
            return serial.read_text().strip() if serial.is_file() else None
    return None


def configure_devices(side, arm, station, doc):
    can = device_id(arm.get('can'), side + '.can')
    device_id(arm.get('adapter_serial'), side + '.adapter_serial')
    station['can'] = doc['metadata']['can'] = can
    station['cameras'] = ([dict(station['cameras'][0], mount='wrist',
                               path='/dev/v4l/by-id/' + camera_id(arm['camera_id']))]
                          if arm.get('camera_id') is not None else [])


def configure_arm(side, arm, station, doc):
    configure_devices(side, arm, station, doc)
    try:
        home = vector(arm['home_deg'], 6)
        axes = vector(arm['axis_map'], 3)
        workspace = {key:arm[key] for key in ('workspace_min_m','workspace_max_m','table_z_m',
                                               'tool_drop_below_flange_m','table_clearance_m')}
    except (ValueError, KeyError) as exc:
        raise ValueError(side + ' 需要完整的初态、映射、工作区和工具净空数值') from exc
    workspace['workspace_mode'] = arm.get('workspace_mode','bounded')
    try:
        low, _ = validate_workspace(workspace,allow_floor_only=doc['metadata']['kind']=='following_trial_v3')
        validate_trial_table(workspace,doc['metadata']['kind'])
    except ValueError as exc:
        raise ValueError(side+' 工作区或桌面净空无效：'+str(exc)) from exc
    validate_trial_joints([math.radians(q) for q in home], doc['joints']['joint_limits_rad'])
    if any(type(i) is not int for i in axes) or sorted(map(abs, axes)) != [1, 2, 3] or abs(axes[2]) != 3:
        raise ValueError(side + ' 的 axis_map 必须保持 XY 平面，第三项为 ±3')
    if low is not None and low[2] < minimum_z(workspace):
        raise ValueError(side + ' 工作区边界或桌面净空无效')
    doc['startup'].update(target_joint_deg=home, target_source='config/dual.json/' + side)
    doc['motion']['axis_map'] = axes
    doc['workspace'].update(workspace)
    if 'gripper_approach' in arm:
        doc['gripper']['gripper_policy']['approach'] = arm['gripper_approach']


def build(manifest, mode):
    arms = manifest.get('arms', {})
    if set(arms) != set(SIDES) or {arm.get('hand_label') for arm in arms.values()} != set(SIDES):
        raise ValueError('需要 left、right 两臂，各绑定不同的一只手')
    outputs = {}
    for side in SIDES:
        station = read(ROOT / 'config/station.json')
        doc = read(ROOT / 'config/control.json')
        doc['startup']['auto_initialize'] = False
        if mode == 'mock':
            axes = vector(arms[side].get('axis_map'), 3)
            doc['motion']['axis_map'] = axes
            for key in ('speed_m_s', 'max_step_m'):
                doc['mock'][key] = doc['motion'][key]
        elif mode == 'read-only':
            configure_devices(side, arms[side], station, doc)
            if arms[side].get('home_deg') is not None:
                doc['startup']['target_joint_deg'] = vector(arms[side]['home_deg'], 6)
        else:
            configure_arm(side, arms[side], station, doc)
            if manifest.get('home_gripper_width_m') is not None:
                width = vector([manifest['home_gripper_width_m']], 1)[0]
                jaws = doc['gripper']
                if not jaws['gripper_motion_enabled'] or not jaws['gripper_min_m'] <= width <= jaws['gripper_command_max_m']:
                    raise ValueError('双臂初态夹爪开度超出允许的指令范围')
                doc['startup']['home_gripper_width_m'] = width
        normalized = validate_settings(normalize(doc))
        validate_startup(normalized['startup'], normalized)
        if mode == 'mock':
            mock = dict(normalized, **normalized['mock'])
            mock.pop('control_policy', None)
            validate_limits(mock)
        else:
            validate_policy(normalized['control_policy'], normalized)
        outputs[side] = station, doc
    if mode != 'mock':
        for key in ('can', 'adapter_serial', 'camera_id'):
            value = arms['left'].get(key)
            if value is not None and value == arms['right'].get(key):
                raise ValueError('两臂重复使用 ' + key)
        if mode != 'read-only' and manifest.get('separate_work_zones_confirmed') is not True:
            raise ValueError('请现场确认两臂及负载的活动范围分开，再设置 separate_work_zones_confirmed')
    return outputs


def save_profiles(outputs, folder):
    for side, (station, control) in outputs.items():
        base = folder / side
        (base / 'device').mkdir(parents=True)
        for name, data in [('station', station), ('control', control)]:
            (base / (name+'.json')).write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
