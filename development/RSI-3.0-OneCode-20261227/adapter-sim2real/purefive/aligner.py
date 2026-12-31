"""Observer only. Transform timestamped measurements to the next S0 target epoch."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from copy import copy
import mujoco as mj

def orientation(q):
    return R.from_quat(np.roll(q[3:7],-1))
def sole(w):
    return w.data.xpos[w.feet]+w.data.xmat[w.feet].reshape(2,3,3)@np.array([.035,0.,-.035])
def project(w,q,dq,dt,now):
    # Do not extrapolate world velocity from the unsmoothed VIO difference.
    q=q.copy();dq=dq.copy()
    p0=sole(w)
    q[w.q]+=dt*dq[w.v]
    q[3:7]=np.roll((orientation(q)*R.from_rotvec(dt*dq[3:6])).as_quat(),1)
    w.sense(q,dq,now)
    p1=sole(w)
    levels=(p0[:,2]+p1[:,2])*.5
    a=np.clip(1-(levels-levels.min())/.006,0,1)
    q[:3]+=np.clip(a@(p0-p1)/a.sum(),-dt*1.4,dt*1.4)
    w.sense(q,dq,now)
    return q,dq
class Align:
    def __init__(self,w,method):
        self.method=method
        self.last=None
        self.future=copy(w)
        self.future.data=mj.MjData(w.model)
    def read(self,w,raw,cycle,stamp,now):
        dt=(now-stamp)*.001
        if self.method=='original':return raw
        if self.method=='root_only':return w
        if self.method.startswith('observer'):
            from .observer import predict
            return predict(self,w,raw,cycle,stamp,now)
        if self.method not in ('kin_fk','kin_policy','kin_both'):raise ValueError(self.method)
        q=w.data.qpos.copy(); v=w.data.qvel.copy()
        self.future.sense(q,v,stamp*.001)
        q,v=project(self.future,q,v,dt,now*.001)
        if self.method!='kin_policy':w.sense(q,v,now*.001)
        return raw if self.method=='kin_fk' else self.future
