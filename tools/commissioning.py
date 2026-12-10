"""Supported-position probes. Recovery is explicit and removes torque; no homing."""
import argparse
import json
import math
import time

from collection.robot_bridge import PiperRobot
from collection.timeline import ROOT, config, now, vector
from collection.following import SpeedMonitor
from collection.settings import settings

CHECKS=settings('commissioning')


ENABLE_SPEED_POLICY = CHECKS['enable_speed_policy']


def motor_flags(fb):
    codes = fb['device']['motor_status_codes']
    if len(codes) != 6:
        raise ValueError('六电机反馈不完整')
    return [bool(code & 0x40) for code in codes]


def healthy(fb, tick, safety, speed_limit_mrad_s=CHECKS['inspect_speed_limit_mrad_s']):
    if (not fb['valid'] or fb['fault'] or
            not 0 <= tick-fb['source_s'] <= safety['max_feedback_age_s'] or
            fb['device'].get('firmware_matches') is not True or
            fb['device']['ctrl_mode'] not in (0, 1)):
        raise ValueError('反馈过期、固件/控制模式不符或设备故障')
    vector(fb['joint_rad'], 6)
    vector(fb['xyz_m'], 3)
    drives = fb['device']['drives']
    if len(drives) != 6 or not all(d['high_fresh'] and d['low_fresh'] for d in drives):
        raise ValueError('电机状态或速度反馈过期')
    speeds=vector([d['speed_mrad_s'] for d in drives],6)
    if speed_limit_mrad_s is not None and any(abs(v)>speed_limit_mrad_s for v in speeds):
        raise ValueError('电机速度超过本阶段 %d mrad/s 检查阈值' % speed_limit_mrad_s)


def probe(robot, safety, action, record, clock=now, sleep=time.sleep):
    """Only enable after one second of stationary feedback and a quiet bus.

    The emergency fallback is manufacturer damped stopping, not holding.
    This probe must only run with physical support and an onsite operator.
    """
    if action not in ('inspect', 'enable-only'):
        raise ValueError('unknown commissioning action')
    attempted = False
    fb = None
    try:
        deadline = clock()+CHECKS['feedback_timeout_s']
        while True:
            fb = robot.read()
            try:
                healthy(fb, clock(), safety)
                break
            except ValueError:
                if clock() >= deadline:
                    raise
                sleep(CHECKS['poll_s'])
        baseline = list(fb['joint_rad'])
        stationary_start = clock()
        while clock()-stationary_start < CHECKS['stationary_s']:
            fb = robot.read()
            tick = clock()
            healthy(fb, tick, safety)
            if max(abs(a-b) for a, b in zip(fb['joint_rad'], baseline)) > math.radians(CHECKS['stationary_deg']):
                raise ValueError('机械臂尚未静止')
            controls = [*range(0x150, 0x160), 0x471]
            if any(tick-robot.raw.last.get(ident, -100) < CHECKS['external_control_quiet_s'] for ident in controls):
                raise ValueError('CAN 上检测到其他控制指令')
            record(dict(event='preflight', t=tick, feedback=fb))
            sleep(CHECKS['poll_s'])
        if action == 'inspect':
            return dict(result='inspection_passed', motor_enabled=motor_flags(fb), feedback=fb)
        if any(motor_flags(fb)):
            raise ValueError('部分或全部关节已经使能；拒绝重复初次使能测试')
        # Flushing this event is required before any physical control write.
        record(dict(event='enable_requested', t=clock(), joint_rad=baseline))
        attempted = True
        robot.arm.EnableArm(7)  # Exactly one 0x471 / 07 02 frame. No target.
        started = clock()
        speed_monitor = SpeedMonitor(ENABLE_SPEED_POLICY)
        max_delta = 0.
        became_enabled = False
        while clock()-started < CHECKS['enable_observe_s']:
            fb = robot.read()
            tick = clock()
            healthy(fb, tick, safety, speed_limit_mrad_s=None)
            warnings = speed_monitor.update(fb, tick)
            if any(tick-robot.raw.last.get(i, -100) < CHECKS['external_motion_quiet_s'] for i in range(0x150, 0x160)):
                raise ValueError('测试期间出现其他运动指令')
            delta = max(abs(a-b) for a, b in zip(fb['joint_rad'], baseline))
            max_delta = max(delta, max_delta)
            if delta > math.radians(CHECKS['enable_max_delta_deg']):
                raise ValueError('使能后关节偏移超过配置阈值')
            flags = motor_flags(fb)
            if became_enabled and not all(flags):
                raise ValueError('已使能电机丢失使能状态')
            became_enabled = became_enabled or all(flags)
            if tick-started > CHECKS['enable_timeout_s'] and not became_enabled:
                raise ValueError('三秒内未确认六关节全部使能')
            record(dict(event='observe', t=tick, motor_enabled=flags, feedback=fb, warnings=warnings))
            sleep(CHECKS['poll_s'])
        return dict(result='enabled_observed', motor_enabled=motor_flags(fb),
                    max_joint_change_deg=math.degrees(max_delta), feedback=fb,
                    physical_holding_verified=False, position_target_sent=False)
    except BaseException as exc:
        result = dict(result='aborted', reason=str(exc), enable_attempted=attempted, feedback=fb)
        if attempted:
            try:
                robot.stop(fb, safety)
                result['fallback'] = 'damped_stop_requested'
            except BaseException as stop_error:
                result.update(fallback='stop_unconfirmed', stop_error=str(stop_error))
        # A failed disk write must not prevent the fallback above.
        try:
            record(result)
        except Exception:
            pass
        return result


def reset_supported_stop(robot, safety, record, clock=now, sleep=time.sleep):
    """Explicit onsite recovery only. Reset removes torque; never auto-enable."""
    attempted = False
    fb = None
    try:
        start = clock()
        baseline = None
        stable = None
        while True:
            fb = robot.read()
            d = fb['device']
            ready = (fb['valid'] and 0 <= clock()-fb['source_s'] <= safety['max_feedback_age_s']
                     and d.get('firmware_matches') is True)
            if not ready:
                if clock()-start > CHECKS['feedback_timeout_s']: raise ValueError('等待新鲜反馈超时')
                sleep(CHECKS['poll_s'])
                continue
            if (d['arm_status'] != 1 or d['ctrl_mode'] != 0 or d['err_code']
                    or any(c & 0xbf for c in d['motor_status_codes'])
                    or d['gripper_status_code'] & 0x3f):
                raise ValueError('本恢复仅适用于已确认的停止状态，无其他驱动故障')
            drives=d['drives']
            if len(drives)!=6 or not all(x['low_fresh'] and x['high_fresh'] for x in drives):
                raise ValueError('驱动反馈不完整')
            if any(abs(x['speed_mrad_s']) > CHECKS['reset_speed_limit_mrad_s'] for x in drives):
                raise ValueError('机械臂尚未停稳，不能恢复')
            q=vector(fb['joint_rad'],6)
            if baseline is None: baseline=q;stable=clock()
            if max(abs(a-b) for a,b in zip(q,baseline)) > math.radians(CHECKS['reset_stationary_deg']):
                raise ValueError('恢复前位置不稳定')
            if any(clock()-robot.raw.last.get(i,-100)<CHECKS['external_control_quiet_s'] for i in [*range(0x150,0x160),0x471]):
                raise ValueError('检测到其他控制来源')
            if clock()-stable >= CHECKS['reset_stationary_s']: break
            sleep(CHECKS['poll_s'])
        record(dict(event='supported_reset_requested',t=clock(),feedback=fb,
                    warning='Reset removes motor torque; no automatic enable or motion'))
        attempted=True
        robot.arm.MotionCtrl_1(2,0,0)
        sent=clock()
        while clock()-sent < CHECKS['reset_timeout_s']:
            fb=robot.read()
            if fb['source_s']>sent:
                record(dict(event='reset_observe',t=clock(),feedback=fb))
                if (fb['valid'] and not fb['fault'] and fb['device']['arm_status']==0
                        and not any(motor_flags(fb))):
                    return dict(result='stop_reset_observed',feedback=fb,enable_sent=False)
            sleep(CHECKS['poll_s'])
        raise ValueError('未确认停止状态恢复并全部失能；不继续使能或运动')
    except BaseException as exc:
        result=dict(result='aborted',reason=str(exc),reset_attempted=attempted,feedback=fb)
        try: record(result)
        except Exception: pass
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--action', choices=('inspect', 'enable-only','reset-stop-only'), default='inspect')
    parser.add_argument('--supported-position-confirmed', action='store_true')
    args = parser.parse_args()
    if args.action != 'inspect' and not args.supported_position_confirmed:
        parser.error('执行前必须由现场人员确认固定支撑、空爪、主臂断电、人员退出和断电手段')
    station, safety, _ = config()
    folder = ROOT/'.local/checks/commissioning'/time.strftime('%Y%m%d-%H%M%S')
    folder.mkdir(parents=True, exist_ok=False)
    robot = None
    with (folder/'events.jsonl').open('x', encoding='utf8') as log:
        def record(event):
            log.write(json.dumps(event, ensure_ascii=False, allow_nan=False)+'\n')
            log.flush()
        try:
            robot = PiperRobot(station, safety, folder)
            if args.action=='reset-stop-only':
                result=reset_supported_stop(robot,safety,record)
            else:
                result = probe(robot, safety, args.action, record)
        finally:
            if robot is not None:
                robot.close()  # Close sockets only; no reset or disable.
        (folder/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf8')
    print(json.dumps(dict(result, evidence=str(folder)), ensure_ascii=False), flush=True)
    return 0 if result['result'] != 'aborted' else 1


if __name__ == '__main__':
    raise SystemExit(main())
