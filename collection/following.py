"""Bound target lead without accumulating rejected wrist displacement."""
import math
from .timeline import vector
from .workspace import clip_target
from .settings import settings


def validate_policy(p, safety):
    if not isinstance(p,dict):raise ValueError('invalid control_policy')
    for key in ('target_lead_m','command_accel_m_s2','stall_timeout_s','progress_m',
                'speed_soft_mrad_s','speed_hard_mrad_s','speed_confirm_s'):
        value=vector([p.get(key)],1)[0]
        if value<=0:raise ValueError(key)
    if not (p['progress_m']<p['target_lead_m']<safety['max_tracking_error_m']
            and p['speed_soft_mrad_s']<p['speed_hard_mrad_s']
            and p['speed_confirm_s']<=safety['max_feedback_age_s']
            and type(p.get('scene_camera_required_for_control')) is bool):
        raise ValueError('invalid following policy bounds')


class SpeedMonitor:
    def __init__(self,p):
        self.p=dict(settings('control_policy'),**p);self.since=[None]*6;self.seen=[None]*6

    def update(self,fb,t):
        warnings=[]
        drives=fb.get('device',{}).get('drives',[])
        if len(drives)!=6:raise ValueError('六个关节速度反馈不完整')
        for i,d in enumerate(drives):
            speed=abs(vector([d.get('speed_mrad_s')],1)[0])
            stamp=vector([d.get('high_receipt_s')],1)[0]
            if not d.get('high_fresh') or not d.get('low_fresh') or not 0<=t-stamp<=self.p['speed_feedback_max_age_s']:
                raise ValueError('第%d关节速度反馈过期'%(i+1))
            if speed>self.p['speed_hard_mrad_s']:
                raise ValueError('第%d关节速度超过硬上限 %.3f rad/s'%(i+1,self.p['speed_hard_mrad_s']/1000))
            if self.seen[i] is not None and stamp<self.seen[i]:
                raise ValueError('关节速度反馈时间倒退')
            if speed>self.p['speed_soft_mrad_s']:warnings.append('joint_speed_transient')
            if stamp==self.seen[i]:continue  # Cached reads cannot extend evidence duration.
            self.seen[i]=stamp
            if speed<=self.p['speed_soft_mrad_s']:self.since[i]=None;continue
            if self.since[i] is None:self.since[i]=stamp
            if stamp-self.since[i]>=self.p['speed_confirm_s']-1e-9:
                raise ValueError('第%d关节持续超速 %.3f rad/s，持续至少 %.0f ms'%
                                 (i+1,self.p['speed_soft_mrad_s']/1000,self.p['speed_confirm_s']*1000))
        return sorted(set(warnings))


def limit_lead(previous,candidate,actual,lead):
    """Clip this segment at the lead sphere; never accumulate rejected travel."""
    offset=[x-a for x,a in zip(previous,actual)]
    step=[y-x for y,x in zip(candidate,previous)]
    old=math.hypot(*offset);new=math.dist(candidate,actual)
    if new<=lead:return candidate,False
    if old<=lead+1e-12:
        aa=sum(x*x for x in step);bb=2*sum(a*b for a,b in zip(offset,step));cc=sum(x*x for x in offset)-lead*lead
        ratio=max(0.,min(1.,(-bb+math.sqrt(max(0.,bb*bb-4*aa*cc)))/(2*aa))) if aa>1e-24 else 0.
        candidate=[x+d*ratio for x,d in zip(previous,step)]
    elif new>=old:
        candidate=list(previous)
    return candidate,True


class TargetFollower:
    def __init__(self,p):
        self.p=dict(settings('control_policy'),**p);self.velocity=[0.,0.,0.];self.wait_since=None;self.progress_origin=None

    def reset(self):
        self.velocity=[0.,0.,0.];self.wait_since=None;self.progress_origin=None

    def check_progress(self,actual,target,t):
        if math.dist(actual,target)<self.p['target_lead_m']*self.p['stall_lead_fraction']:
            self.wait_since=None;self.progress_origin=None;return
        if self.wait_since is None or math.dist(actual,self.progress_origin)>=self.p['progress_m']:
            self.wait_since=t;self.progress_origin=list(actual)
        elif t-self.wait_since>=self.p['stall_timeout_s']:
            raise ValueError('机械臂跟随停滞，已停止继续积累目标')

    def step(self,previous,actual,delta,dt,lo,hi,floor=None):
        reasons=[]
        if dt<=0 or not any(delta):
            self.velocity=[0.,0.,0.]
            return list(previous),reasons
        desired=[x/dt for x in delta]
        # A release or axis/mode change must never extrapolate old wrist motion.
        base=[v if d and v*d>=0 else 0. for v,d in zip(self.velocity,desired)]
        change=[d-v for d,v in zip(desired,base)];mag=math.hypot(*change)
        scale=min(1.,self.p['command_accel_m_s2']*dt/max(mag,1e-12))
        velocity=[v+c*scale for v,c in zip(base,change)]
        velocity=[math.copysign(min(abs(v),abs(d)),d) for v,d in zip(velocity,desired)]
        if scale<1:reasons.append('acceleration_limited')
        candidate,limited=clip_target([x+v*dt for x,v in zip(previous,velocity)],lo,hi,floor)
        reasons+=limited
        candidate,limited=limit_lead(previous,candidate,actual,self.p['target_lead_m'])
        if limited:
            reasons.append('tracking_limited')
        self.velocity=[(y-x)/dt for y,x in zip(candidate,previous)]
        return candidate,reasons
