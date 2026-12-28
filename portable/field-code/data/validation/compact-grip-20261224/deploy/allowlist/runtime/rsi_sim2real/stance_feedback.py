"""Small support-moment feedback for a standing robot with moving wrists.

The local COM is reconstructed relative to the feet. World position cancels,
so no object pose, contact normal or simulated external force is required.
Only ankle motor setpoints in the existing inverse dynamics loop are affected.
"""
from __future__ import annotations
import numpy as np
from .recovery import support_margin
from .tilt import SIM_LIMIT_DEG


def feet_error(com,soles,reference_com,reference_soles,frame):
    measured=com-np.mean(soles,axis=0)
    desired=reference_com-np.mean(reference_soles,axis=0)
    return (measured-desired)@frame


class StanceMonitor:
    """A geometric indicator from joint/IMU FK, independent of the task scorer."""
    def __init__(self,soles):
        self.soles=soles
        self.reset()

    def reset(self):
        self.previous=None
        self.latest=None
        self.stable_ticks=0

    def update(self,d,root,torso):
        if not self.soles or len(self.soles)!=2:
            self.reset()
            return
        # Subtract the feet before temporal differentiation. The sensor
        # origin and common translation errors must not create a velocity.
        clouds=[d.xpos[b]+np.asarray(pts)@d.xmat[b].reshape(3,3).T for b,pts in self.soles]
        if any(len(c)<2 for c in clouds):
            self.reset()
            return
        points=np.vstack(clouds)
        centre=np.mean(points,axis=0)
        local=d.subtree_com[root]-centre
        prev=self.previous
        self.previous=(float(d.time),local[:2].copy())
        if prev is None or not .015<=d.time-prev[0]<=.025:
            self.stable_ticks=0
            self.latest=None
            return
        velocity=(local[:2]-prev[1])/(d.time-prev[0])
        try:
            row=support_margin(points-centre,local,velocity)
        except ValueError:
            self.latest=None
            self.stable_ticks=0
            return
        tilt=np.degrees(np.arccos(np.clip(d.xmat[[root,torso],8],-1,1)))
        gap=abs(float(min(clouds[0][:,2])-min(clouds[1][:,2])))
        steady=bool(row['capture_margin_m']>.012 and np.linalg.norm(velocity)<.12 and
                    max(tilt)<SIM_LIMIT_DEG-1. and gap<.012)
        # Use two consecutive control samples so one noisy joint derivative
        # alone cannot truncate a scan. No image samples enter this filter.
        warning=bool(self.latest and max(self.latest['capture_margin_m'],row['capture_margin_m'])<.018
                     and row['com_margin_m']<.05)
        self.stable_ticks=self.stable_ticks+1 if steady else 0
        self.latest=dict(row,sole_gap_m=gap,velocity_m_s=velocity.tolist(),
                         lean_deg=tilt.tolist(),stable_ticks=self.stable_ticks,slow_scan=warning)


def terminal_support(track,index):
    """Continue double-support tracking at the chosen pose with zero target velocity."""
    if not 0<=index<len(track['rows']):raise ValueError('invalid terminal sample')
    if np.max(np.ptp(track['feet'],axis=0))>.002:
        raise ValueError('cannot lock a swinging foot')
    state={k:np.array(track[k][index:index+1],copy=True) for k in ('rows','feet','path')}
    for k in ('com_vel','vel','acc'):
        state[k]=np.zeros_like(track[k][:1])
    return dict(state,root=track['root'],soles=[])


def loaded_soles(p):
    """Use the same floor-only support contacts as the existing low-level PD loop.

    No hand, scene-object or score contacts are provided to the program.
    If a foot unloads, fall back to the live single-support force distribution.
    """
    d,m=p.d,p.m
    support={body:[] for body in p.ik.feet}
    for c in d.contact:
        a,b=map(int,c.geom)
        if p.eff.ground not in (a,b) or c.efc_address<0 or c.dist>.001:continue
        body=int(m.geom_bodyid[b if a==p.eff.ground else a])
        if body in support:
            support[body].append(d.xmat[body].reshape(3,3).T@(c.pos-d.xpos[body]))
    if any(not pts for pts in support.values()):return None
    return [(body,np.stack(pts)) for body,pts in support.items()]


class StandFeedback:
    def __init__(self,p):
        import mujoco as mj
        self.tmp=mj.MjData(p.m)
        self.ft=list(p.ik.feet)
        self.root=p.root
        self.scale=p.m.body_subtreemass[p.root]*abs(p.m.opt.gravity[2])
        self.monitor=StanceMonitor(p.planted_soles)
        self.reset()
        self.peak=0.
        self.count=0

    def reset(self):
        self.monitor.reset()
        self.last=None
        self.speed=np.zeros(2)
        self.delta=np.zeros(2)
        self.track=None
        self.excluded=False

    @property
    def ready(self):
        return self.monitor.stable_ticks>=3

    def joint_moment(self,p,q,track):
        import mujoco as mj
        if track is not None:
            state,i=track
            if self.track is not state:
                self.track=state
                self.excluded=np.max(np.ptp(np.asarray(state['feet']),axis=0))>.002
            if self.excluded:
                self.monitor.reset()
                self.last=None
                self.delta[:]=0.
                self.speed[:]=0.
                return None
            q=state['rows'][i]
        # Controller-side IMU, positions and robot kinematics. The nominal
        # and measured poses use the same sole and body frames.
        d=p.d
        self.monitor.update(d,self.root,p.ik.torso)
        t=self.tmp
        t.qpos[:]=q
        mj.mj_kinematics(p.m,t)
        mj.mj_comPos(p.m,t)
        sole=t.xmat[self.ft].reshape(2,3,3)
        front=sole[:,:2,0].mean(0)
        front/=max(np.linalg.norm(front),1.e-9)
        frame=np.array([[front[0],-front[1]],[front[1],front[0]]])
        delta=feet_error(d.subtree_com[self.root,:2],d.xpos[self.ft,:2],
                         t.subtree_com[self.root,:2],t.xpos[self.ft,:2],frame)
        if self.last is not None:
            self.speed+=.22*(np.clip((delta-self.last)/.02,-.45,.45)-self.speed)
        self.last=delta
        # Shift the pressure point back toward the centre of the soles.
        # The two legs share a bounded moment with smooth engagement.
        change=delta+.135*self.speed
        demand=np.sign(change)*np.maximum(abs(change)-.003,0.)
        target=np.clip(.55*self.scale*demand,[-8.,-5.],[8.,5.])
        self.delta+=np.clip(.28*(target-self.delta),-.92,.92)
        self.peak=max(self.peak,float(np.linalg.norm(self.delta)))
        self.count+=1
        out=np.zeros(len(p.eff.v))
        out[[4,10]]=.5*self.delta[0]
        out[[5,11]]=-.5*self.delta[1]
        return out

