"""One normal hold policy; fault fallback remains explicit and observable."""
from .timeline import now
from .motion_guard import usable_arm

def feedback_rejection(fb, tick, safety):
    if not fb or not fb.get('valid'):return 'feedback_invalid',False
    if fb.get('fault'):return 'driver_fault',True
    if not 0<=tick-fb['source_s']<=safety['max_feedback_age_s']:return 'feedback_expired',False
    if not fb.get('enabled'):
        return ('motor_disabled' if not fb.get('motor_enabled',False) else 'control_mode_not_ready'),False
    return None,False

def request_stop(robot, safety, reason, hard=False, clock=now, *, damped_fallback=True):
    result=dict(action='stop_unconfirmed',reason=reason,requested_s=clock())
    fb=None
    try:
        fb=robot.read()
        d=fb.get('device',{})
        isolated_gripper_fault=(reason=='driver_fault' and d.get('arm_fault') is False and d.get('gripper_fault') is True)
        if hard and not isolated_gripper_fault:raise ValueError('驱动故障或运动发送结果不确定，不能推断安全保持目标')
        arm_fb=robot.arm_hold_feedback(fb) if hasattr(robot,'arm_hold_feedback') else fb
        usable_arm(arm_fb,clock(),safety)
        if not fb.get('motor_enabled',fb.get('enabled',False)):raise ValueError('电机未使能，无法请求保持')
        held=robot.hold(fb)
        if held is not None:fb=held
        latched=fb.get('device',{}).get('gripper_hold_target_m')
        result.update(action='hold_requested',target_joint_rad=list(fb['joint_rad']),
                      target_width_m=fb.get('hold_gripper_target_m',fb.get('width_m') if latched is None else latched))
        if fb.get('hold_gripper_error'):
            result['gripper_hold_error']=fb['hold_gripper_error']
    except Exception as exc:
        result['hold_error']=str(exc)
        if damped_fallback:
            try:
                robot.stop(fb,safety);result['action']='damped_stop_requested'
            except Exception as fallback:result['stop_error']=str(fallback)
    return result,fb
