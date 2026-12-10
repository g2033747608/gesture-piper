"""Teaching and checking are read-only with respect to the robot."""
import math
from collections import deque
from .motion_guard import usable

def difference(a,b,angular=False):
    return [math.atan2(math.sin(x-y),math.cos(x-y)) if angular else x-y for x,y in zip(a,b)]

class StartPose:
    def __init__(self,tolerances,safety):
        self.tol=tolerances
        self.safety=safety
        self.samples=deque()
        self.target=None

    def observe(self,fb):
        t=fb['source_s']
        if self.samples and t==self.samples[-1]['source_s']:
            return
        if self.samples and not 0<t-self.samples[-1]['source_s']<=self.safety['max_feedback_age_s']:
            self.samples.clear()
        self.samples.append(fb)
        while len(self.samples)>1 and self.samples[1]['source_s']<=t-self.tol['still_time_s']:
            self.samples.popleft()

    def check(self,t,teaching=False):
        try:
            last=self.samples[-1] if self.samples else None
            usable(last,t,self.safety)
            if last['source_s']-self.samples[0]['source_s']<self.tol['still_time_s']:
                raise ValueError("等待连续反馈")
            for fb in self.samples:
                if not fb['valid'] or fb['fault'] or any(
                    max(map(abs,difference(fb[k],last[k],k=='joint_rad')))>self.tol[limit]
                    for k,limit in [('joint_rad','still_joint_rad'),('xyz_m','still_xyz_m')]
                ) or abs(fb['width_m']-last['width_m'])>self.tol['still_width_m']:
                    raise ValueError("请等待机械臂和夹爪停稳")
            if teaching:
                return {'ready':True}
            if not self.target:
                raise ValueError("尚未示教任务起点")
            ref=self.target['feedback']
            errors={k:difference(last[k],ref[k],k=='rpy_rad') for k in ('joint_rad','xyz_m','rpy_rad')}
            errors['width_m']=[last['width_m']-ref['width_m']]
            match=all(max(map(abs,v))<=self.tol[k] for k,v in errors.items())
            return {'ready':match,'reason':'到位并停稳' if match else '请人工回位','errors':errors}
        except ValueError as exc:
            return {'ready':False,'reason':str(exc)}
