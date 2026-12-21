"""Fresh hand input updates one bounded goal; a separate clock advances output.

Zero displacement adds no travel and does not erase the interpolator velocity.
HOLD, cancellation and expiry discard unfinished travel. No trajectory queue or
velocity extrapolation is retained beyond the latest accepted position goal.
"""
import math
from .following import limit_lead
from .jerk_planner import JerkPlanner
from .gripper_control import GripperControl
from .motion_guard import Guard,InputDropped
from .settings import parameter,settings
from .workspace import clip_target,minimum_z,within


class PeriodicClock:
    def __init__(self,hz,t):
        self.period=1./hz
        self.next=t+self.period

    def take(self,t):
        if t<self.next:return None
        skipped=max(0,math.floor((t-self.next)/self.period))
        deadline=self.next+skipped*self.period
        self.next=deadline+self.period
        return dict(scheduled_s=deadline,skipped_ticks=skipped)


    def after_send(self, returned):
        # A late SDK return must not compress the next two writes into a burst.
        # Normal short writes retain the original 50 Hz time grid.
        if self.next - returned < self.period / 2:
            self.next = returned + self.period


class CommandStream(Guard):
    def __init__(self,safety):
        super().__init__(safety)
        # The same interpolation also runs in the hardware-free mock path.
        self.follower=JerkPlanner(self.policy or settings('control_policy'),safety)
        self.period=1./safety['command_send_hz']
        self.latest=None
        self.mode='HOLD'
        self.goal_regulation=[]
        self.resume_after=None
        self.gripper=GripperControl(safety)
        self.motion_unlocked_s = None

    def arm(self,fb,t,lease):
        super().arm(fb,t,lease)
        self.gripper.arm(fb,t);self.width=self.gripper.width
        self.goal=list(self.xyz);self.goal_width=self.width
        self.output_last=t;self.latest=None;self.mode='HOLD'
        self.goal_regulation=[]
        self.resume_after=None

    def target(self):
        return dict(xyz_m=list(self.xyz),rpy_rad=list(self.rpy),width_m=self.width,**self.gripper.fields())

    def desired(self):
        return dict(xyz_m=list(self.goal),rpy_rad=list(self.rpy),width_m=self.goal_width,**self.gripper.fields())

    def discard_pending(self):
        self.goal=list(self.xyz);self.goal_width=self.width
        self.latest=None;self.mode='HOLD';self.follower.reset()

    def hold_arm_at(self, fb):
        self.xyz = list(fb['xyz_m'])
        self.rpy = list(fb['rpy_rad'])
        self.goal = list(self.xyz)
        self.follower.reset()

    def freeze(self,fb,t):
        self.hold_arm_at(fb)
        self.gripper.hold(fb,t);self.width=self.gripper.width
        self.goal=list(self.xyz);self.goal_width=self.width
        self.output_last=t;self.mode='HOLD'

    def input_expiry(self,t):
        # Output ticks must never renew either input timer.
        if t-self.last>self.s['watchdog_s']:return 'input_timeout'
        if self.mode!='HOLD' and self.latest is not None and not 0<=t-self.latest['capture_s']<=self.s['max_command_age_s']:
            return 'input_expired'
        return None

    def suspend_input(self,fb,t):
        self.freeze(fb,t)
        self.resume_after=t

    def accept(self,cmd,fb,t):
        delta,mode,dt=self.validate_input(cmd,fb,t)
        if self.latest is not None and cmd['capture_s']<self.latest['capture_s']:
            raise ValueError('输入采集时间倒退')
        if mode!='HOLD' and self.resume_after is not None and cmd['capture_s']<=self.resume_after:
            raise InputDropped('input_before_hold_dropped')
        reasons=list(self.regulation)
        if mode=='HOLD':
            self.freeze(fb,t)
        else:
            if mode!=self.mode:
                # An explicit gesture-mode change cannot spend an old axis goal.
                self.goal=list(self.xyz);self.goal_width=self.width;self.follower.reset()
            self.gripper.select(mode, fb, t, cmd['capture_s'])
            # Drop wrist movement during closure/release, including delayed
            # samples that span the first feedback confirming contact/opening.
            if self.gripper.blocks_arm_motion():
                delta = [0., 0., 0.]
            elif self.motion_unlocked_s is not None:
                if self.latest is None or self.latest['capture_s'] <= self.motion_unlocked_s:
                    delta = [0., 0., 0.]
                else:
                    self.motion_unlocked_s = None
            cap=min(self.s['max_step_m'],self.s['speed_m_s']*dt)
            gain=min(1.,cap/max(math.hypot(*delta),1e-12))
            mapped=[math.copysign(1,i)*delta[abs(i)-1]*gain for i in self.s['axis_map']]
            # A small sideways correction must not cancel that axis's entire
            # pending travel while the overall hand direction is still forward.
            if sum(d*(g-x) for d,g,x in zip(mapped,self.goal,self.xyz))<0:
                self.goal=list(self.xyz)
            candidate,limited=clip_target([x+d for x,d in zip(self.goal,mapped)],
                self.s['workspace_min_m'],self.s['workspace_max_m'],floor=minimum_z(self.s))
            reasons+=limited
            candidate,limited=limit_lead(self.goal,candidate,fb['xyz_m'],self.follower.p['target_lead_m'])
            if limited:reasons.append('tracking_limited')
            self.goal=candidate
            self.width=self.gripper.width;self.goal_width=self.width
        self.mode=mode;self.sequence=cmd['sequence'];self.last=t
        if mode!='HOLD':self.resume_after=None
        self.latest={k:cmd[k] for k in ('capture_s','measurement_id','sequence','lease')}
        self.goal_regulation=sorted(set(reasons))
        self.regulation=list(self.goal_regulation)
        return self.desired()

    def advance(self,fb,t):
        if not self.armed or self.latest is None or self.mode=='HOLD':
            raise ValueError('没有可发送的遥操目标')
        reason=self.input_expiry(t)
        if reason:raise ValueError(reason)
        self.regulation=self.check_feedback(fb,t)
        if not fb['enabled'] or not within(fb['xyz_m'],self.s):
            raise ValueError('驱动未使能或当前位置越界')
        # A late loop skips missed ticks, never spends missed wall time in a jump.
        dt=max(0.,min(t-self.output_last,self.period,parameter(self.s,'max_control_dt_s')))
        blocked = self.gripper.blocks_arm_motion()
        if blocked:
            candidate, limited = list(self.xyz), []
        else:
            candidate,limited=self.follower.advance(self.xyz,fb['xyz_m'],self.goal,dt,
                (0,1) if self.mode=='XY_HOLD' else (2,))
        self.regulation+=limited
        if not within(candidate,self.s) or math.dist(candidate,fb['xyz_m'])>self.s['max_tracking_error_m']:
            raise ValueError('定时目标越过工作区或跟踪误差上限')
        self.width=self.gripper.step(fb,t,dt);self.goal_width=self.width
        if blocked and not self.gripper.blocks_arm_motion():
            self.motion_unlocked_s = t
        self.xyz=candidate;self.output_last=t
        return self.target()
