"""One-way simulation audit at motor rate. None of these readings return to the policy."""
from __future__ import annotations
import math
import numpy as np
from .posture import OPERATIONAL_LIMIT_DEG
from .tilt import Monitor

def outcome(original, *, limit=None, peak=None, contact=None):
    failures=[]
    if limit is not None and (peak is None or not math.isfinite(peak) or peak>=limit):
        failures.append('body_tilt')
    if contact is not None:
        if (not contact['started'] or not contact['ended'] or contact['samples']==0 or
                contact['dual']!=contact['samples']):
            failures.append('bilateral_contact')
    return dict(original=bool(original),quality_failures=failures,
                accepted=bool(original and not failures))

class Audit:
    def __init__(self,plant,*,bilateral=False,limit=None):
        self.root=plant.root
        self.torso=plant.ik.torso
        self.dt=float(plant.m.opt.timestep)
        self.monitor=Monitor(plant.m,offset_s=3.)
        self.high=dict(torso=-1.,pelvis=-1.)
        self.when={}
        self.above=0
        self.n=0
        self.limit=limit
        self.push=None
        if bilateral:
            score=plant.score
            self.chair=score.chair
            self.hand=dict(score.hands)
            self.parents=plant.m.body_rootid[plant.m.geom_bodyid]
            self.push=dict(started=False,ended=False,samples=0,dual=0,left=0,right=0,first_gap_s=None)
            self.normal=np.zeros(6)
            self.series=[]

    def observe(self,m,d,phase):
        self.monitor.sample(d,phase)
        if phase=='initialize':return
        self.n+=1
        lean=max(0.,min(1.,min(d.xmat[self.root,8],d.xmat[self.torso,8])))
        self.above+=int(lean<math.cos(math.radians(OPERATIONAL_LIMIT_DEG)))
        for name,k in (('torso',self.torso),('pelvis',self.root)):
            a=math.degrees(math.acos(max(-1.,min(1.,d.xmat[k,8]))))
            if a>self.high[name]:
                self.high[name]=a
                self.when[name]=dict(phase=phase,time_s=round(d.time-3.,5))
        state=self.push
        if state is None:return
        if phase=='push':state['started']=True
        if phase=='open' and state['started']:state['ended']=True
        if not state['started'] or state['ended']:return
        import mujoco as mj
        load=[0.,0.]
        for i,c in enumerate(d.contact):
            if c.efc_address<0 or c.dist>.001:continue
            a,b=c.geom
            if self.parents[b]==self.chair:a,b=b,a
            if self.parents[a]!=self.chair:continue
            side=self.hand.get(m.geom_bodyid[b])
            if side is None:continue
            mj.mj_contactForce(m,d,i,self.normal)
            if self.normal[0]>.03:load[side]+=self.normal[0]
        self.series.append(load)
        state['samples']+=1
        for side,value in zip(('left','right'),load):state[side]+=int(value>0)
        if min(load)>0:state['dual']+=1
        elif state['first_gap_s'] is None:state['first_gap_s']=round(d.time-3.,5)

    def finish(self,path,passed):
        if self.push is not None:
            np.savez_compressed(path/'bilateral.npz',normal_n=np.asarray(self.series),dt=self.dt)
        tilt=self.monitor.evidence()
        result=outcome(passed,limit=self.limit,peak=max(tilt['peak_deg'].values()),contact=self.push)
        if not tilt['within_limit']:
            result['accepted']=False
            if 'body_tilt' not in result['quality_failures']:result['quality_failures'].append('body_tilt')
        return dict(dt=self.dt,contact=self.push,control_samples_after_warmup=self.n,**tilt,**result)

class Tap(list):
    """Read the preceding completed substep before the next command is appended."""
    def __init__(self,observer,plant):
        super().__init__(plant.controls)
        self.observer=observer
        self.plant=plant
        self.name=None
        self.count=0

    def append(self,u):
        if self.count:self.observer.observe(self.plant.m,self.plant._data,self.name)
        self.count+=1
        super().append(u)

    def flush_tick(self):
        if self.count!=8:raise RuntimeError('unobserved or repeated motor step')
        self.observer.observe(self.plant.m,self.plant._data,self.name)
        self.count=0

