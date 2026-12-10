"""Commissioning only: a reviewed, <=3 degree step beside the folded support."""
import argparse
import json
import math
import signal
import time
from pathlib import Path

from .commissioning import healthy, motor_flags
from collection.robot_bridge import PiperRobot
from collection.timeline import ROOT, config, now, vector
from collection.following import SpeedMonitor
from collection.settings import settings

CHECKS=settings('initialization')


def degrees(fb):
    return [math.degrees(x) for x in vector(fb['joint_rad'], 6)]


def in_limits(joints, limits):
    return all(lo <= q <= hi for q, (lo, hi) in zip(joints, limits))


def validate_plan(plan, fb, station):
    if plan['can'] != station['can'] or plan['firmware'] != station['expected_firmware']:
        raise ValueError('计划不属于当前 CAN/固件')
    baseline = vector(plan['baseline_deg'], 6)
    target = vector(plan['target_deg'], 6)
    limits = plan['limits_deg']
    if len(limits) != 6 or any(len(vector(pair, 2)) != 2 or pair[0] >= pair[1] for pair in limits):
        raise ValueError('无效关节边界')
    if not in_limits(target, limits):
        raise ValueError('目标超出已查询关节边界')
    if max(abs(a-b) for a, b in zip(target, baseline)) > CHECKS['max_first_step_deg']:
        raise ValueError('调整角度超过 initialization.max_first_step_deg')
    if any(target[i] != baseline[i] for i in (0, 3, 4, 5)):
        raise ValueError('本检查只允许调整二、三关节')
    if max(abs(a-b) for a, b in zip(degrees(fb), baseline)) > CHECKS['initial_delta_tolerance_deg']:
        raise ValueError('实测位置已改变，需要重新制定计划')
    start_mode = plan.get('start_mode', 'standby')
    device = fb['device']
    if start_mode not in ('standby', 'joint_hold'):
        raise ValueError('未知起始控制状态')
    if not all(motor_flags(fb)):
        raise ValueError('必须为六关节已使能状态')
    if start_mode == 'standby' and device['ctrl_mode'] != 0:
        raise ValueError('计划要求已使能待机状态')
    if start_mode == 'joint_hold':
        if device['ctrl_mode'] != 1 or device['mode_feed'] != 1 or not in_limits(baseline, limits):
            raise ValueError('计划要求关节范围内的 CAN 关节保持状态')
    maximum_mm = float(plan.get('max_endpoint_displacement_mm', CHECKS['max_endpoint_displacement_mm']))
    if not math.isfinite(maximum_mm) or not 0 < maximum_mm <= CHECKS['max_endpoint_displacement_mm']:
        raise ValueError('末端位移上限超出 initialization 配置')


def send_joints(robot, values):
    robot.arm.JointCtrl(*[round(q*1000) for q in values])


def enter_joint_mode(robot, safety, clock, sleep, speed_monitor=None):
    before = degrees(robot.read())
    started = clock()
    robot.arm.MotionCtrl_2(1, 1, CHECKS['sdk_speed_percent'], 0)  # 1% Joint position-speed control.
    while True:
        fb = robot.read()
        healthy(fb, clock(), safety, speed_limit_mrad_s=None if speed_monitor else CHECKS['step_speed_limit_mrad_s'])
        if speed_monitor: speed_monitor.update(fb, clock())
        if not all(motor_flags(fb)) or max(abs(a-b) for a,b in zip(degrees(fb),before)) > CHECKS['joint_mode_drift_deg']:
            raise ValueError('切换控制模式时使能或位置出现异常')
        if (fb['device'].get('status_source_s', 0.) > started and fb['device']['ctrl_mode'] == 1
                and fb['device']['mode_feed'] == 1):
            return
        if clock()-started > CHECKS['joint_mode_timeout_s']:
            raise ValueError('未收到新鲜的 CAN 关节模式确认')
        sleep(CHECKS['joint_mode_poll_s'])


def execute(robot, station, safety, plan, record, clock=now, sleep=time.sleep,
            speed_policy=None, hold_seconds=CHECKS['final_hold_s']):
    attempted = False
    fb = None
    try:
        if not math.isfinite(hold_seconds) or not CHECKS['hold_observation_min_s'] <= hold_seconds <= CHECKS['hold_observation_max_s']:
            raise ValueError('保持观察时间不在 initialization 配置范围内')
        monitor = SpeedMonitor(speed_policy) if speed_policy else None
        def check(value, limit):
            healthy(value, clock(), safety, speed_limit_mrad_s=None if monitor else limit)
            return monitor.update(value, clock()) if monitor else []
        start = clock()
        preflight_speed_limit = CHECKS['step_speed_limit_mrad_s'] if plan.get('start_mode') == 'joint_hold' else CHECKS['preflight_speed_limit_mrad_s']
        while True:
            fb = robot.read()
            try:
                check(fb, preflight_speed_limit)
                break
            except ValueError:
                if clock()-start > CHECKS['preflight_timeout_s']: raise
                sleep(CHECKS['poll_s'])
        validate_plan(plan, fb, station)
        baseline = list(plan['baseline_deg'])
        target = list(plan['target_deg'])
        limits = plan['limits_deg']
        stable = clock()
        while clock()-stable < settings('commissioning')['stationary_s']:
            fb = robot.read()
            check(fb, preflight_speed_limit)
            validate_plan(plan, fb, station)
            if any(clock()-robot.raw.last.get(i, -100) < CHECKS['external_control_quiet_s'] for i in [*range(0x150, 0x160), 0x471]):
                raise ValueError('检测到其他控制来源')
            sleep(CHECKS['poll_s'])
        origin = list(fb['xyz_m'])
        record(dict(event='reviewed_plan', t=clock(), plan=plan, feedback=fb))
        attempted = True
        enter_joint_mode(robot, safety, clock, sleep, monitor)
        record(dict(event='joint_mode_confirmed', t=clock(), feedback=robot.read()))
        send_joints(robot, target)
        moved = clock()
        settled_since = None
        holding_since = None
        hold_target = None
        max_hold_drift = 0.
        while True:
            fb = robot.read()
            tick = clock()
            warnings = check(fb, CHECKS['step_speed_limit_mrad_s'])
            if not all(motor_flags(fb)):
                raise ValueError('关节失去使能')
            if fb['device']['ctrl_mode'] != 1 or fb['device']['mode_feed'] != 1:
                raise ValueError('CAN 关节模式丢失')
            if any(tick-robot.raw.last.get(i, -100) < CHECKS['external_motion_quiet_s'] for i in range(0x150, 0x160)):
                raise ValueError('出现其他运动指令')
            current = degrees(fb)
            if any(q < min(a,b)-CHECKS['path_margin_deg'] or q > max(a,b)+CHECKS['path_margin_deg'] for q,a,b in zip(current,baseline,target)):
                raise ValueError('关节超出本次小幅调整范围')
            maximum_mm = float(plan.get('max_endpoint_displacement_mm', CHECKS['max_endpoint_displacement_mm']))
            if math.dist(fb['xyz_m'], origin) > maximum_mm*.001:
                raise ValueError('末端位移超过本次计划 %.1f 毫米' % maximum_mm)
            record(dict(event='observe', t=tick, feedback=fb, warnings=warnings,
                        phase='hold' if holding_since else 'approach'))
            if holding_since is None:
                arrived = (fb['device']['ctrl_mode'] == 1 and in_limits(current, limits)
                           and max(abs(a-b) for a,b in zip(current,target)) <= CHECKS['arrival_tolerance_deg'])
                settled_since = (settled_since if settled_since is not None else tick) if arrived else None
                if settled_since is not None and tick-settled_since >= CHECKS['arrival_still_s']:
                    # Freeze one newly measured position; do not follow later drift.
                    hold_target = current
                    record(dict(event='hold_requested', t=tick, target_deg=hold_target))
                    send_joints(robot, hold_target)
                    holding_since = clock()
                elif tick-moved > CHECKS['arrival_timeout_s']:
                    raise ValueError('未在配置的到位时限内进入目标附近')
            else:
                drift = max(abs(a-b) for a,b in zip(current,hold_target))
                max_hold_drift = max(max_hold_drift, drift)
                if drift > CHECKS['hold_drift_deg']:
                    raise ValueError('保持期间关节漂移超过配置阈值')
                if tick-holding_since >= hold_seconds:
                    return dict(result='joint_hold_observed', hold_target_deg=hold_target,
                                max_hold_drift_deg=max_hold_drift, feedback=fb,
                                gripper_tested=False, emergency_stop_certified=False)
            sleep(CHECKS['poll_s'])
    except BaseException as exc:
        result = dict(result='aborted', reason=str(exc), motion_attempted=attempted, feedback=fb)
        if attempted:
            try:
                fb = robot.read()
                # An overspeed rejection must still allow a fresh, valid joint
                # hold. The motion ceiling is not a condition for requesting stop.
                healthy(fb, clock(), safety, speed_limit_mrad_s=None)
                current = degrees(fb)
                if (not all(motor_flags(fb)) or fb['device']['ctrl_mode'] != 1
                        or fb['device']['mode_feed'] != 1 or not in_limits(current, plan['limits_deg'])):
                    raise ValueError('当前反馈不能形成有效保持目标')
                send_joints(robot, current)
                result.update(fallback='hold_requested', fallback_target_deg=current)
            except BaseException as hold_error:
                result['hold_error'] = str(hold_error)
                try:
                    robot.stop(fb, safety)
                    result['fallback'] = 'damped_stop_requested'
                except BaseException as stop_error:
                    result.update(fallback='stop_unconfirmed', stop_error=str(stop_error))
        try: record(result)
        except Exception: pass
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--execute-supported-step', action='store_true')
    args = parser.parse_args()
    plan = json.loads(args.plan.read_text(encoding='utf8'))
    if not args.execute_supported_step:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    def interrupted(signum, frame): raise KeyboardInterrupt('signal %d' % signum)
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupted)
    station, safety, _ = config()
    folder = ROOT/'.local/checks/commissioning'/('hold-'+time.strftime('%Y%m%d-%H%M%S'))
    folder.mkdir(parents=True, exist_ok=False)
    robot = None
    with (folder/'events.jsonl').open('x', encoding='utf8') as log:
        def record(event):
            log.write(json.dumps(event, ensure_ascii=False, allow_nan=False)+'\n')
            log.flush()
        try:
            robot = PiperRobot(station, safety, folder)
            bus = robot.arm.GetCanBus()
            original_send = bus.SendCanMessage
            def send_and_record(ident, data):
                # Host send evidence; this is not a controller acknowledgement.
                result = original_send(ident, data)
                try: record(dict(event='can_tx_returned', t=now(), ident=ident, data=bytes(data).hex()))
                except Exception: pass
                return result
            bus.SendCanMessage = send_and_record
            result = execute(robot, station, safety, plan, record)
        finally:
            if robot is not None: robot.close()
        (folder/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf8')
    print(json.dumps(dict(result, evidence=str(folder)), ensure_ascii=False), flush=True)
    return 0 if result['result'] != 'aborted' else 1


if __name__ == '__main__': raise SystemExit(main())
