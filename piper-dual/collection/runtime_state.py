"""Independent motor, controller and startup states for the operator UI."""
LABELS = {'connecting':'连接设备', 'waiting':'等待启动', 'checking':'检查当前位置',
          'enabling':'使能电机', 'position_mode':'进入关节控制', 'initializing':'移动到初态',
          'settling':'确认到位', 'aligning_gripper':'夹爪正在回初态', 'ready':'就绪，等待遥操', 'teleop':'遥操中',
          'paused':'已暂停并请求保持', 'input_hold':'输入暂时过期，保持等待新输入',
          'limit_hold':'关节限位，已请求保持，需回初态',
          'failed':'启动未完成', 'fault':'设备异常',
          'read-only':'只读观察', 'offline':'控制进程已断开'}

class RuntimeState:
    def __init__(self, phase='connecting'):
        self.phase=phase;self.detail='';self.initialized=False;self.progress=None

    def update(self, phase, detail='', initialized=None, progress=None):
        if phase not in LABELS:raise ValueError('未知运行阶段：'+phase)
        self.phase=phase;self.detail=detail;self.progress=progress
        if initialized is not None:self.initialized=initialized

    def snapshot(self, fb=None):
        fb=fb or {};d=fb.get('device',{})
        motors=fb.get('motor_enabled',bool(fb.get('enabled')))
        control=fb.get('control_mode_ready',bool(fb.get('enabled')))
        return dict(phase=self.phase,label=LABELS[self.phase],detail=self.detail,
                    initialized=self.initialized,progress=self.progress,
                    motor_enabled=motors,control_mode_ready=control,
                    teleop_ready=self.initialized and self.phase in ('ready','paused','teleop','input_hold')
                    and bool(fb.get('enabled')) and not fb.get('fault'),
                    ctrl_mode=d.get('ctrl_mode'),mode_feed=d.get('mode_feed'),
                    arm_status=d.get('arm_status'),teach_status=d.get('teach_status'),firmware=d.get('firmware'))
