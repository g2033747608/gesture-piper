from .timeline import now
from .piper_robot import MotionNotSent

class MockRobot:
    def __init__(self):
        self.xyz=[.30,0.,.25]
        self.rpy=[0.,0.,0.]
        self.width=.06
        self.gripper_hold_target=None;self.gripper_state='idle'

    def read(self):
        tick=now()
        return dict(source_s=tick,joint_rad=[self.xyz[0]-.3,self.xyz[1],self.xyz[2]-.25,0,0,0],
                    xyz_m=list(self.xyz),rpy_rad=list(self.rpy),width_m=self.width,
                    enabled=True,valid=True,fault=False,device={'firmware':'mock','gripper_enabled':True,'gripper_effort_raw':0,
                        'gripper_hold_target_m':self.gripper_hold_target,'gripper_control_state':self.gripper_state,'drives':[
                        dict(motor=i,high_receipt_s=tick,high_fresh=True,low_fresh=True,speed_mrad_s=0)
                        for i in range(1,7)]})

    def send(self,target,may_send=lambda:True):
        if not may_send():raise MotionNotSent('运动请求已撤销或过期')
        self.xyz=list(target['xyz_m'])
        if target.get('gripper_write',True):
            self.width=target['width_m']
            self.gripper_hold_target=self.width if target.get('gripper_hold') else None
            self.gripper_state=target.get('gripper_state','controlled')

    def stop(self,fb,safety):
        pass

    def hold(self,fb):
        # The simulated robot reaches each target immediately.
        self.xyz=list(fb['xyz_m'])
        self.rpy=list(fb['rpy_rad'])
        self.width=fb['width_m'] if self.gripper_hold_target is None else self.gripper_hold_target

    def close(self):
        pass

    def enable_gripper(self,may_continue=lambda:True):
        if not may_continue():raise InterruptedError('cancelled')
        return self.read()

