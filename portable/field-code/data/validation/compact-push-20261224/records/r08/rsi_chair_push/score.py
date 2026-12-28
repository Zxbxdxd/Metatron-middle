"""Motor-rate bilateral evidence plus the original 50 Hz two-metre office score."""
from pathlib import Path
import numpy as np
from rsi_sim2real.io import read,save
from .parking import Judge

class Parking:
    def __init__(self,p):
        cfg=dict(p.cfg)
        cfg['office_chair_tidy_task']=dict(cfg['office_chair_tidy_task'],**read(Path(__file__).with_name('limits.json')))
        self.original=Judge(p.m,p.d,cfg)
        self.goals=[]
        self.begin=None;self.end=None
        self.grasp=None
        self.dt=p.m.opt.timestep
        self.ticks=0

    def sample(self,d,phase):
        if phase=='push' and self.begin is None:self.begin=self.ticks
        if phase=='open' and self.begin is not None and self.end is None:self.end=self.ticks
        self.ticks+=1
        if not self.ticks%8:self.goals.append(self.original())
    def result(self,p):
        if not self.goals:return dict(accepted=False)
        begin,end=self.begin,self.end
        loads=np.asarray(p.judge.contact).sum(2)
        pressure=loads[begin:end] if begin is not None else np.empty((0,2))
        dual=(pressure>0).all(1)
        missed=np.flatnonzero(~dual)
        last=self.goals[-1]
        tail=self.goals[-100:]
        steady=bool(last['success'] and last['stable_hold_s']>=2.-1.e-8 and len(tail)==100 and
            all(g['under']>=6 and g['ground']==10 and g['park_center'] and not g['touch'] and not g['other'] and not g['desk'] and
                g['travel'][:2,0].min()>=2. for g in tail) and min((last['local']-self.goals[0]['local'])[:2,0])>=2.-1.e-9)
        force=np.array(p.judge.loads)
        checks=dict(grasp_verified=bool(self.grasp and self.grasp.get('accepted')),
            sustained_both_hands=begin is not None and end is not None and len(dual)>0 and bool(dual.all()),
            parked_two_metres=steady,passed_release=p.stage=='released',protected=p.monitor.stop is None,unassisted=p.unassisted,
            supported=bool(len(force)>1200 and force[1200:].sum(1).min()>.03),
            safe_body=not any(p.judge.disallowed[1200:]))
        return dict(accepted=all(checks.values()),gates=checks,wheel_m=float(last['travel'][0,0]),seat_m=float(last['travel'][1,0]),
            samples=len(dual),both=int(dual.sum()),by_side=np.count_nonzero(pressure>0,axis=0),start=begin,stop=end,
            first_gap_s=None if not len(missed) else float(missed[0]*self.dt),stable_hold_s=last['stable_hold_s'],
            under=last['under'],ground=last['ground'],park_center=last['park_center'],contact_free=not last['touch'],
            max_progress_m=max(float(g['travel'][0,0]) for g in self.goals),method=self.original.report() if self.goals else {})
    def archive(self,p):
        save(p.out_root/'grip-audit.json',self.grasp)
        save(p.out_root/'parking.json',dict(final=self.goals[-1] if self.goals else None,method=self.original.report() if self.goals else None))
        if self.goals:np.savez_compressed(p.out_root/'parking.npz',**{k:np.asarray([v[k]for v in self.goals]) for k in
         ('time_s','success','stable_hold_s','travel','local','ground','under','hands','tour','touch','torso','pelvis','speed','spin','yaw')if k in self.goals[0]})

