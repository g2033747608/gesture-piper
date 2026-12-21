"""Bounded, rate-limited jaw motion with a probable-contact latch.

Width and torque can identify a plausible obstruction, not prove a secure grasp.
Only an explicit open gesture releases a confirmed contact target.
"""
import math
from .settings import parameter

POLICY_KEYS=('object_width_m','object_tolerance_m','contact_effort_raw',
             'contact_confirm_s','contact_still_m','contact_gap_m',
             'max_target_lead_m','close_timeout_s','enable_timeout_s')

def contact_window(policy):
    tolerance = policy['object_tolerance_m']
    return (policy['object_width_m'] - tolerance,
            policy['object_width_m'] + policy.get('object_upper_tolerance_m', tolerance))


def validate_gripper_policy(s):
    p=s.get('gripper_policy')
    optional = {'release_confirm_s', 'object_upper_tolerance_m', 'approach'}
    if not isinstance(p, dict) or not set(POLICY_KEYS) <= set(p) <= set(POLICY_KEYS) | optional:
        raise ValueError('夹持参数不完整')
    for key in p.keys() - {'approach'}:
        if type(p[key]) not in (int,float) or not math.isfinite(p[key]) or p[key]<=0:
            raise ValueError('夹持参数无效：'+key)
    low, high = contact_window(p)
    if (not s['gripper_min_m'] < low < high < s['gripper_command_max_m']
            or not p['contact_still_m']<p['contact_gap_m']<p['max_target_lead_m']
            or not 0<p['contact_effort_raw']<=s['gripper_effort_raw']
            or p['contact_confirm_s']>=p['close_timeout_s']):
        raise ValueError('夹持尺寸、力矩或时间参数不匹配')
    if 'approach' in p:
        approach = p['approach']
        if (not isinstance(approach, dict) or set(approach) != {'max_width_m', 'effort_raw'}
                or type(approach['max_width_m']) not in (int, float)
                or not high < approach['max_width_m'] <= s['gripper_command_max_m']
                or type(approach['effort_raw']) is not int
                or not s['gripper_effort_raw'] <= approach['effort_raw'] <= 5000):
            raise ValueError('夹爪接近阶段的开度或力矩无效')

class GripperControl:
    def __init__(self,safety):
        self.s=safety;self.p=parameter(safety,'gripper_policy')
        self.width=0.;self.state='idle';self.mode='HOLD';self.write=False
        self.pending_stop=False;self.started=None;self.contact_since=None
        self.contact_width=None;self.last_sample=None

        self.open_since = None
        self.last_open_capture = None

    def blocks_arm_motion(self):
        if not self.s['gripper_motion_enabled']:
            return False
        if self.mode == 'Z_CLOSE':
            return self.state != 'contact_hold'
        if self.mode == 'Z_OPEN':
            return self.state != 'open'
        return False

    def reset_contact(self):
        self.contact_since=None;self.contact_width=None;self.last_sample=None

    def arm(self,fb,t):
        self.width=fb['width_m'];self.state='idle';self.mode='HOLD';self.write=False
        self.pending_stop=False;self.started=None;self.reset_contact()
        latched=fb.get('device',{}).get('gripper_hold_target_m')
        if latched is not None and self.s['gripper_min_m']<=latched<=self.s['gripper_max_m']:
            self.width=latched;self.state='contact_hold'

    def hold(self,fb,t):
        # An open request can be interrupted before the hardware received it.
        latched = fb.get('device', {}).get('gripper_hold_target_m')
        if latched is not None:
            self.state = 'contact_hold'
            self.width = latched
        if self.state!='contact_hold':
            self.width=fb['width_m'];self.state='idle'
        self.mode='HOLD';self.started=None;self.write=False;self.pending_stop=False;self.reset_contact()

    def select(self,mode,fb,t,capture_s=None):
        if mode == 'Z_OPEN' and self.state == 'contact_hold':
            capture = t if capture_s is None else capture_s
            if (self.mode != mode or self.last_open_capture is None
                    or capture - self.last_open_capture > self.s['max_command_age_s']):
                self.open_since = capture
            self.last_open_capture = capture
            self.mode = mode
            if capture - self.open_since < self.p.get('release_confirm_s', 0.5):
                return
        elif mode==self.mode:
            return
        self.mode=mode;self.reset_contact();self.started=None
        self.open_since = self.last_open_capture = None
        self.pending_stop = False
        if mode=='Z_OPEN':
            self.state='opening';self.width=fb['width_m'];self.write=True
        elif mode=='Z_CLOSE' and self.state!='contact_hold':
            self.state='closing';self.width=fb['width_m'];self.started=t;self.write=True
        elif self.state!='contact_hold':
            self.pending_stop=self.state in ('closing','opening')
            self.width=fb['width_m'];self.state='idle';self.write=False

    def step(self,fb,t,dt):
        self.write=False
        if not self.s['gripper_motion_enabled']:return fb['width_m']
        if self.state=='contact_hold':self.write=True;return self.width
        if self.pending_stop:self.pending_stop=False;self.write=True;return self.width
        measured=fb['width_m'];increment=self.s['gripper_speed_m_s']*dt
        if not math.isfinite(measured) or not 0<=measured<=self.s['gripper_max_m']:
            raise ValueError('夹爪开度反馈越界')
        if self.state in ('opening', 'open'):
            self.write=True
            if self.width<self.s['gripper_command_max_m']:
                candidate=min(self.s['gripper_command_max_m'],self.width+increment)
                if candidate<=measured+self.p['max_target_lead_m']:self.width=candidate
            if (self.width >= self.s['gripper_command_max_m']
                    and measured >= self.s['gripper_command_max_m'] - self.p['max_target_lead_m']):
                self.state = 'open'
            return self.width
        if self.state!='closing':return self.width
        self.write=True;d=fb.get('device',{});stamp=d.get('gripper_source_s',fb['source_s'])
        if not 0<=t-stamp<=self.s['max_feedback_age_s']:raise ValueError('夹爪反馈过期')
        torque=abs(d.get('gripper_effort_raw',0))
        if not math.isfinite(torque):raise ValueError('夹爪力矩反馈无效')
        # Cached packets never extend the contact-confirmation duration.
        if self.last_sample is None or stamp>self.last_sample:
            self.last_sample=stamp
            pressing=measured-self.width>=self.p['contact_gap_m'] and torque>=self.p['contact_effort_raw']
            if not pressing:self.contact_since=None;self.contact_width=None
            elif self.contact_since is None or abs(measured-self.contact_width)>self.p['contact_still_m']:
                self.contact_since=stamp;self.contact_width=measured
            elif stamp-self.contact_since>=self.p['contact_confirm_s']:
                low, high = contact_window(self.p)
                if not low <= measured <= high:
                    raise ValueError('夹爪在设定物体尺寸之外受阻，已请求保持')
                self.state='contact_hold'
                # Retain the bounded closing target and its torque limit; do
                # not retarget measured width and remove the gripping preload.
                return self.width
        if self.started is not None and t-self.started>self.p['close_timeout_s']:
            raise ValueError('夹爪闭合超时，尚未确认接触')
        candidate=min(self.width,max(self.s['gripper_min_m'],self.width-increment))
        if candidate>=measured-self.p['max_target_lead_m']:
            self.width=candidate
        if self.width<=self.s['gripper_min_m']+1e-9 and abs(measured-self.width)<=self.p['contact_still_m']:
            self.state='empty_limit'
        return self.width

    def fields(self):
        return dict(gripper_write=bool(self.s['gripper_motion_enabled'] and self.write),
                    gripper_hold=self.state=='contact_hold',gripper_state=self.state)
