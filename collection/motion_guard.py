"""All units at this boundary are metres, radians and monotonic seconds."""
import math
from .timeline import vector
from .workspace import validate_trial_workspace,validate_trial_joints,validate_trial_table
from .settings import parameter
from .following import TargetFollower,SpeedMonitor,validate_policy
from .workspace import validate_workspace,minimum_z,within

class InputDropped(ValueError):
    """A stale frame is discarded without renewing the watchdog or motion lease."""

class JointLimitReached(ValueError):
    """A software joint limit requires enabled holding and explicit recovery."""


def check_joint5_upper_limit(fb, safety):
    angle = vector(fb['joint_rad'], 6)[4]
    upper = safety['joint_limits_rad'][4][1]
    if angle >= upper - 1e-12:
        raise JointLimitReached(
            '第5关节达到软件上限 %.3f°（实测 %.3f°），请求使能保持并锁定遥操'
            % (math.degrees(upper), math.degrees(angle)))

def validate_limits(s):
    trial=s.get('trial')
    if s['commissioned'] is not True and not trial:
        raise ValueError("现场工作区、工具、夹爪和停止行为尚未确认")
    lo,hi=validate_workspace(s,allow_floor_only=bool(trial and trial.get('kind')=='following_trial_v3'))
    for k in ('table_z_m','tool_drop_below_flange_m','table_clearance_m','speed_m_s',
              'max_step_m','max_control_dt_s','fixed_gripper_tolerance_m','gripper_speed_m_s','gripper_max_m','max_tracking_error_m',
              'watchdog_s','max_feedback_age_s','max_command_age_s','gripper_sdk_units_per_m'):
        vector([s[k]],1)
        if k != 'table_z_m' and s[k] <= 0:
            raise ValueError(k)
    if not (type(s['gripper_effort_raw']) is int and 0 < s['gripper_effort_raw'] <= 5000
            and type(s['sdk_speed_percent']) is int and 1 <= s['sdk_speed_percent'] <= 100):
        raise ValueError("invalid SDK limits")
    if type(parameter(s,'cartesian_move_mode')) is not int or parameter(s,'cartesian_move_mode') not in (0,2):
        raise ValueError('invalid Cartesian control mode')
    if s.get('control_policy'):validate_policy(s['control_policy'],s)
    axes=vector(s['axis_map'],3)
    if any(type(i) is not int for i in axes) or sorted(map(abs,axes)) != [1,2,3] or abs(axes[2])!=3:
        raise ValueError("axis_map must preserve the XY plane")
    lower=vector([parameter(s,'gripper_min_m')],1)[0]
    upper=vector([parameter(s,'gripper_command_max_m')],1)[0]
    if not 0<=lower<upper<=s['gripper_max_m'] or type(parameter(s,'gripper_motion_enabled')) is not bool:
        raise ValueError('invalid gripper trial limits')
    if trial:
        reference=vector(trial['reference']['xyz_m'],3)
        if lo is not None:validate_trial_workspace(trial['kind'],reference,lo,hi)
        validate_trial_table(s,trial['kind'])
        if (lo[2] if lo is not None else reference[2])<minimum_z(s):
            raise ValueError('工程参考或工作区低于桌面下限')
        validate_trial_joints(trial['reference']['joint_rad'],trial['joint_limits_rad'])
        if trial.get('onsite_confirmed') is not True:raise ValueError('现场范围尚未确认')
        for key in ('max_orientation_error_rad','max_motor_speed_mrad_s'):
            if vector([trial[key]],1)[0]<=0:raise ValueError(key)
        if trial['max_joint_delta_rad'] is not None and vector([trial['max_joint_delta_rad']],1)[0]<=0:
            raise ValueError('max_joint_delta_rad')



def trial_feedback(fb,s):
    check_joint5_upper_limit(fb, s)
    trial=s.get('trial')
    if not trial:return
    ref=trial['reference'];d=fb['device']
    joints=vector(fb['joint_rad'],6)
    if (d.get('firmware_matches') is not True or d.get('ctrl_mode')!=1
        or d.get('mode_feed') not in (1,parameter(s,'cartesian_move_mode'))):
        raise ValueError('试控需要已核实的CAN关节/末端控制状态')
    if any(not lo<=q<=hi or (trial['max_joint_delta_rad'] is not None and abs(q-r)>trial['max_joint_delta_rad'])
           for q,r,(lo,hi) in zip(joints,ref['joint_rad'],trial['joint_limits_rad'])):
        raise ValueError('关节达到自身限位或超出本档关节范围')
    # Fixed RPY is well away from pitch singularities in this reviewed profile.
    if any(abs(math.atan2(math.sin(a-b),math.cos(a-b)))>trial['max_orientation_error_rad']
           for a,b in zip(fb['rpy_rad'],ref['rpy_rad'])):
        raise ValueError('末端朝向偏离试控范围')
    if not s['gripper_motion_enabled'] and abs(fb['width_m']-ref['width_m'])>parameter(s,'fixed_gripper_tolerance_m'):
        raise ValueError('固定夹爪的开度发生变化')
    drives=d.get('drives',[])
    if len(drives)!=6:raise ValueError('六个关节反馈不完整')
    for i,drive in enumerate(drives,1):
        if not drive['high_fresh'] or not drive['low_fresh']:
            raise ValueError('第%d关节反馈过期'%i)
        speed=vector([drive.get('speed_mrad_s')],1)[0]
        if abs(speed)>trial['max_motor_speed_mrad_s']:
            raise ValueError('第%d关节速度反馈%.3f rad/s超过试控上限%.3f rad/s'%
                             (i,drive['speed_mrad_s']/1000,trial['max_motor_speed_mrad_s']/1000))

def valid_gripper_width(width, safety):
    return type(width) in (int, float) and math.isfinite(width) and 0 <= width <= safety['gripper_max_m']


def require_gripper_width(fb, safety):
    width = fb.get('width_m')
    if not valid_gripper_width(width, safety):
        reading = '无有效数值'
        if type(width) in (int, float) and math.isfinite(width):
            reading = '%.1f mm' % (width * 1000)
        raise ValueError('夹爪开度异常（%s），请检查夹爪零点和开度反馈' % reading)


def usable_arm(fb, t, settings):
    if not fb or fb.get('fault') or not fb.get('valid') or not 0<=t-fb['source_s']<=settings['max_feedback_age_s']:
        raise ValueError("反馈缺失、过期或真机故障")
    for name, size in [('xyz_m',3),('rpy_rad',3),('joint_rad',6)]:
        vector(fb[name], size)


def usable(fb, t, settings):
    usable_arm(fb, t, settings)
    if settings.get('gripper_motion_enabled', True):
        require_gripper_width(fb, settings)
    else:
        vector([fb['width_m']], 1)


class Guard:
    def __init__(self, settings):
        self.s=settings
        self.armed=False
        self.sequence=0
        self.lease=None
        self.policy=settings.get('control_policy')
        self.follower=TargetFollower(self.policy) if self.policy else None
        self.speed_monitor=None
        self.regulation=[]

    def check_feedback(self,fb,t):
        usable(fb,t,self.s)
        trial_feedback(fb,self.s)
        warnings=self.speed_monitor.update(fb,t) if self.speed_monitor else []
        if self.armed and self.follower:
            error=math.dist(fb['xyz_m'],self.xyz)
            if error>self.s['max_tracking_error_m']:
                raise ValueError('末端跟踪误差超过硬上限：%.3f mm'% (error*1000))
            self.follower.check_progress(fb['xyz_m'],self.xyz,t)
        return warnings

    def arm(self, fb, t, lease):
        validate_limits(self.s)
        usable(fb,t,self.s)
        trial_feedback(fb,self.s)
        if not fb['enabled'] or not within(fb['xyz_m'],self.s) or not 0<=fb['width_m']<=self.s['gripper_max_m']:
            raise ValueError("请核对使能、当前工作区和实测爪宽")
        self.lease=lease
        self.sequence=0
        self.last=t
        self.xyz=list(fb['xyz_m'])
        self.rpy=list(fb['rpy_rad'])
        self.width=fb['width_m']
        if self.follower:self.follower.reset()
        self.speed_monitor=SpeedMonitor(self.policy) if self.policy else None
        if self.speed_monitor:self.speed_monitor.update(fb,t)
        self.regulation=[]
        self.armed=True

    def validate_input(self, cmd, fb, t):
        if not self.armed or self.lease!=cmd.get('lease'):
            raise ValueError("遥操未启用或需要重新启用")
        usable(fb,t,self.s)
        self.regulation=self.check_feedback(fb,t)
        if not fb['enabled'] or not within(fb['xyz_m'],self.s):
            raise ValueError("驱动未使能或当前位置越界")
        age=t-vector([cmd.get('capture_s')],1)[0]
        if age<0 or t-self.last>self.s['watchdog_s']:
            raise ValueError("输入过期")
        seq=cmd['sequence']
        if type(seq) is not int or seq<=self.sequence or not cmd.get('measurement_id'):
            raise ValueError("输入顺序无效")
        delta=vector(cmd.get('delta'),3)
        mode=cmd.get('mode')
        if mode not in ('XY_HOLD','Z_CLOSE','Z_OPEN','HOLD') or (
                mode=='XY_HOLD' and delta[2] or mode.startswith('Z_') and any(delta[:2])
                or mode=='HOLD' and any(delta)):
            raise ValueError("手势模式与位移不符")
        if age>self.s['max_command_age_s']:
            if self.policy:
                self.sequence=seq
                raise InputDropped('input_expired_dropped')
            raise ValueError('输入过期')
        dt=max(0,min(t-self.last,parameter(self.s,'max_control_dt_s')))
        return delta,mode,dt

    def plan(self, cmd, fb, t):
        """Synchronous single-step planner; the live bridge uses CommandStream."""
        delta,mode,dt=self.validate_input(cmd,fb,t)
        seq=cmd['sequence']
        cap=min(self.s['max_step_m'], self.s['speed_m_s']*dt)
        gain=min(1.,cap/max(math.hypot(*delta),1e-12))
        mapped=[math.copysign(1,i)*delta[abs(i)-1]*gain for i in self.s['axis_map']]
        xyz=[x+d for x,d in zip(self.xyz,mapped)]
        if self.follower:
            if mode=='HOLD':
                self.follower.reset();xyz=list(fb['xyz_m'])
            else:
                xyz,limited=self.follower.step(self.xyz,fb['xyz_m'],mapped,dt,
                    self.s['workspace_min_m'],self.s['workspace_max_m'],floor=minimum_z(self.s))
                self.regulation+=limited
        tracking_error=math.dist(fb['xyz_m'],xyz)
        if tracking_error>self.s['max_tracking_error_m']:
            raise ValueError("末端跟踪误差过大：%.3f mm > %.3f mm"%
                             (tracking_error*1000,self.s['max_tracking_error_m']*1000))
        if not within(xyz,self.s):
            raise ValueError("目标越过工作区或桌面净空")
        step=self.s['gripper_speed_m_s']*dt
        width=self.width
        if parameter(self.s,'gripper_motion_enabled'):
            width=min(parameter(self.s,'gripper_command_max_m'),self.width+step) if mode=='Z_OPEN' else (
                max(parameter(self.s,'gripper_min_m'),self.width-step) if mode=='Z_CLOSE' else self.width)
        self.xyz,self.width,self.last,self.sequence=xyz,width,t,seq
        return {'xyz_m':xyz,'rpy_rad':self.rpy,'width_m':width}
