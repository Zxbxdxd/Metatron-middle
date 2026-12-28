"""Robot-only soft constraints shared by single- and dual-arm solvers.
Goals refer to observed geometry in the odometry frame. No world queries.
"""
from __future__ import annotations
from functools import lru_cache
import math
import numpy as np

from .tilt import SIM_LIMIT_DEG

# Reserve room for tracking, contact and pose estimation. The monitoring
# thresholds are independent of these optimization weights.
TORSO=math.radians(SIM_LIMIT_DEG-4.5)
PELVIS=math.radians(SIM_LIMIT_DEG-6.)
OPERATIONAL_LIMIT_DEG=SIM_LIMIT_DEG


@lru_cache(1)
def optics():
    from rsi_vision.insight9 import camera_config
    rig=camera_config()
    return np.asarray(rig['body_T_camera']),np.asarray(rig['K']),np.asarray([rig['width'],rig['height']])


def camera(data,body):
    local,_,_=optics()
    t=np.eye(4)
    t[:3]=data.xmat[body].reshape(3,3)@local[:3]
    t[:3,3]+=data.xpos[body]
    return t


def view_cost(data,body,points):
    from .recovery import assess_visibility
    _,k,size=optics()
    cam=camera(data,body)
    pen=0.
    for a in points:
        v=assess_visibility(cam,k,size,a,radius=.038)
        pen+=.014*min(3.,max(0.,.055-v['margin']))
        if v['state']=='behind':pen+=.025
    return pen


def posture_row(axis,jr,limit):
    """A smooth dead band near upright, a firm penalty before the evaluation limit."""
    a=math.acos(float(np.clip(axis[2],-1,1)))
    vec=np.array([axis[1],-axis[0],0.])/max(1.e-8,math.sin(a))
    gain=.013+1.47*float(np.clip((a-limit+.038)/.062,0.,1.))
    return gain*(vec@jr),gain*max(.001*a,a-limit)


def sight_rows(ik,d,focus,J,e,weight=.083):
    """Keep the workspace inside a conservative cone of the calibrated camera."""
    import mujoco as mj
    J[:]=0.
    e[:]=0.
    if focus is None:return
    mount,K,size=optics()
    cam=camera(d,ik.torso)
    diff=np.asarray(focus)-cam[:3,3]
    v=cam[:3,:3].T@diff
    if np.linalg.norm(diff)<.13:return
    bound=np.minimum(K[:2,2],size-K[:2,2])/K.diagonal()[:2]
    # d(R^T(p-t))/dq = R^T(-J_t + [p-t]x J_w)
    limit=.61*bound
    residual=np.abs(v[:2])-limit*v[2]
    if max(residual)<=0.:return
    mj.mj_jac(ik.m,d,ik.jp,ik.jr,cam[:3,3],ik.torso)
    x,y,z=diff
    skew=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    V=ik.V if hasattr(ik,'V') else ik.v
    jac=cam[:3,:3].T@(skew@ik.jr[:,V]-ik.jp[:,V])
    for i in range(2):
        if residual[i]>0.:
            J[i]=weight*(np.copysign(1.,v[i])*jac[i]-limit[i]*jac[2])
            e[i]=-weight*min(.45,residual[i])

