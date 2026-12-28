"""One-way simulated IMU interlock. Never touches the live integration state."""
from __future__ import annotations
import math
import numpy as np

# The empirical robot value is supplied by the operator. It is independent
# of the stricter simulation limit and cannot be increased by a program.
HARD_LIMIT_DEG=29.79
SIM_LIMIT_DEG=20.0

class TiltStop(RuntimeError):
    """A latched protection stop. No controller is allowed to clear it."""


class Limit:
    def __init__(self):
        self.peaks={'torso':0.,'pelvis':0.}
        self.peak_at={}
        self.previous={}
        self.stop=None
        self.count=0

    def check(self,torso,pelvis,t,phase):
        if self.stop is not None:
            raise TiltStop(self.stop['reason'])
        self.count+=1
        angles={'torso':float(torso),'pelvis':float(pelvis)}
        reason=None
        if not all(math.isfinite(a) and 0<=a<=180 for a in angles.values()):reason='invalid_attitude'
        elif max(angles.values())>=HARD_LIMIT_DEG:reason='hardware_angle_protection'
        elif max(angles.values())>=SIM_LIMIT_DEG:reason='simulation_angle_protection'
        for name,a in angles.items():
            if a>self.peaks[name] and math.isfinite(a):
                self.peaks[name]=a
                self.peak_at[name]=dict(phase=phase,time_s=round(float(t),6))
            rate=max(0.,a-self.previous.get(name,a))
            if not reason and a+1.25*rate>=SIM_LIMIT_DEG:
                reason='predicted_angle_protection'
        self.previous=angles
        if reason:
            self.stop=dict(reason=reason,phase=phase,time_s=round(float(t),6),
                           angles_deg={k:v if math.isfinite(v) else None for k,v in angles.items()})
            raise TiltStop(reason)

    def evidence(self):
        return dict(hardware_limit_deg=HARD_LIMIT_DEG,limit_deg=SIM_LIMIT_DEG,peak_deg=self.peaks,
                    peak_at=self.peak_at,stop=self.stop,samples=self.count,
                    within_limit=self.count>0 and self.stop is None and max(self.peaks.values())<SIM_LIMIT_DEG)


class Monitor(Limit):
    """Post-integration orientation on every motor substep, including waiting."""
    def __init__(self,model,offset_s=0.):
        super().__init__()
        import mujoco as mj
        self.model=model
        self.offset=float(offset_s)
        self.indices=[model.body('robot_1/'+name).id for name in ('torso_link','pelvis')]
        self.scratch=mj.MjData(model)
        self.kinematics=mj.mj_kinematics
        self.dt=float(model.opt.timestep)
        self.last=None

    def sample(self,d,phase):
        if self.last is not None and not math.isclose(d.time-self.last,self.dt,abs_tol=1.e-8,rel_tol=0):
            raise TiltStop('discontinuous attitude sampling')
        self.last=float(d.time)
        self.scratch.qpos[:]=d.qpos
        self.kinematics(self.model,self.scratch)
        def inclination(i):
            z=float(self.scratch.xmat[i,8])
            return math.degrees(math.acos(max(-1.,min(1.,z)))) if math.isfinite(z) else float('nan')
        self.check(inclination(self.indices[0]),inclination(self.indices[1]),d.time-self.offset,phase)

