"""Stateful Cartesian trajectory generation, separate from safety overrides.

Ruckig replans from commanded position/velocity/acceleration when goals change;
unchanged trajectories are sampled without recalculating their axis timing.
Stops and mode changes explicitly reset this state; ordinary camera frames do
not. Bounds are on the vector norm, using conservative per-axis constraints.
This constrains software targets, not the robot's measured joint jerk.
"""
import math
try:
    from ruckig import Ruckig, InputParameter, Trajectory, Result, Synchronization
except ImportError as exc:
    raise ImportError('缺少平滑轨迹依赖：请在项目Python环境安装 requirements-motion.txt') from exc

from .following import TargetFollower
from .workspace import within


class JerkPlanner(TargetFollower):
    def __init__(self, policy, safety):
        super().__init__(policy)
        self.safety = safety
        self.acceleration = [0., 0., 0.]
        self.jerk = [0., 0., 0.]
        self.engine = Ruckig(3)
        self.trajectory = None
        self.trajectory_time = 0.
        self.trajectory_key = None
        self.position = None

    def reset(self):
        super().reset()
        self.acceleration = [0., 0., 0.]
        self.jerk = [0., 0., 0.]
        self.trajectory = None
        self.trajectory_time = 0.
        self.trajectory_key = None
        self.position = None

    def state(self):
        return dict(planner='ruckig_0.12.2',synchronization='phase_if_possible',velocity_m_s=list(self.velocity),
                    acceleration_m_s2=list(self.acceleration),
                    average_jerk_m_s3=list(self.jerk))

    def advance(self, previous, actual, goal, dt, active_axes=(0,1,2)):
        if dt <= 0:
            return list(previous), []
        request = InputParameter(3)
        # Keep axes on one path when current state and goal allow it. Ruckig
        # falls back to time synchronization on turns; never reset v/a to fit.
        request.synchronization = Synchronization.Phase
        request.current_position = list(previous)
        request.current_velocity = list(self.velocity)
        request.current_acceleration = list(self.acceleration)
        request.target_position = list(goal)
        request.target_velocity = [0., 0., 0.]
        request.target_acceleration = [0., 0., 0.]
        # XY distributes vector limits over two axes; Z has one active axis.
        # Inactive axes must be stationary; mode changes explicitly reset them.
        for axis in set(range(3))-set(active_axes):
            if abs(goal[axis]-previous[axis])+abs(self.velocity[axis])+abs(self.acceleration[axis])>1e-12:
                raise ValueError('运动模式与轨迹轴不符')
        divisor=math.sqrt(len(active_axes))
        request.max_velocity = [self.safety['speed_m_s']/divisor]*3
        request.max_acceleration = [self.p['command_accel_m_s2']/divisor]*3
        request.max_jerk = [self.p['command_jerk_m_s3']/divisor]*3
        key=(tuple(goal),tuple(active_axes),tuple(request.max_velocity),
             tuple(request.max_acceleration),tuple(request.max_jerk))
        if self.trajectory is not None and self.trajectory_key==key and self.position==list(previous):
            trajectory=self.trajectory;sample_time=self.trajectory_time+dt
        else:
            trajectory = Trajectory(3)
            result = self.engine.calculate(request, trajectory)
            if result not in (Result.Working, Result.Finished):
                raise ValueError('jerk轨迹生成失败：'+str(result))
            sample_time=dt
        position, velocity, acceleration = trajectory.at_time(sample_time)
        if trajectory.duration<=sample_time:
            position,velocity,acceleration=list(goal),[0.,0.,0.],[0.,0.,0.]
        if not all(math.isfinite(x) for values in (position, velocity, acceleration) for x in values):
            raise ValueError('jerk轨迹包含无效数值')
        # Never silently clip a planned point: clipping would invalidate its
        # velocity/acceleration state. Safety boundaries instead request HOLD.
        if not within(position, self.safety):
            raise ValueError('平滑轨迹到达工作区或桌面边界')
        lead = self.p['target_lead_m']
        old_distance = math.dist(previous, actual)
        new_distance = math.dist(position, actual)
        if new_distance > lead+1e-9 and new_distance >= old_distance-1e-12:
            raise ValueError('平滑轨迹到达跟随距离边界')
        if math.dist(position, previous) > min(self.safety['max_step_m'],self.safety['speed_m_s']*dt)+1e-9:
            raise ValueError('平滑轨迹超过输出步长上限')
        jerk = [(a-b)/dt for a,b in zip(acceleration,self.acceleration)]
        if (math.hypot(*velocity) > self.safety['speed_m_s']+1e-8 or
                math.hypot(*acceleration) > self.p['command_accel_m_s2']+1e-8 or
                math.hypot(*jerk) > self.p['command_jerk_m_s3']+1e-7):
            raise ValueError('平滑轨迹超过速度、加速度或jerk约束')
        self.velocity = list(velocity)
        self.acceleration = list(acceleration)
        self.jerk = jerk
        self.trajectory=trajectory;self.trajectory_time=sample_time
        self.trajectory_key=key;self.position=list(position)
        return list(position), []
