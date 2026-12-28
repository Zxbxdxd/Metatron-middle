"""Actuator-only A4 host. Local to one measured run, without any restore operation."""
from __future__ import annotations
import copy, json, time, os, shutil
from pathlib import Path
from types import SimpleNamespace as NS
from dataclasses import asdict
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from rsi_sim2real.io import read, save, sha, plain
from rsi_sim2real.gpu0_bridge import require
from rsi_sim2real.assets import materialize
from rsi_sim2real.profile import Episode
from rsi_sim2real.compact_approach import ConfinedApproach, settle_free, sensed_path
from rsi_sim2real.metatron_walk import heading
from rsi_metatron.stance_pair import StancePair
from rsi_sim2real.native_plant import BodyLayout
from rsi_cola.motion import Coordinator
from rsi_cola.walk import shift
from rsi_agent_hand.provider import AgentHand
from rsi_vision.grasp_regions import resolve_region
from rsi_sim2real.recovery import relocalize
from rsi_sim2real.registration_evidence import palm_tracking
from rsi_sim2real.paired_reach import arm_lengths
from rsi_chair_grip.assessment import HANDS,LABELS
import chair_scene as scene
from planted_host import Plant
from .guidance import assess_view

class Robot:
    """Existing office G1 and 10-wheel chair. Initialization only before first control."""
    def __init__(self,base,episode,layout):
        cfg=read(base/'config/geometry.json')
        self.cfg=cfg
        self.opts=read(base/'config/parameters.json')
        self.opts['seed']=episode.seed
        self.m=m=scene.scene(cfg,self.opts)
        scene.audit_model(m)
        materialize(mj,m,cfg,scene.init,episode,'chair2m',layout)
        d=self.d=mj.MjData(m)
        self.hands=scene.init(m,d,cfg)
        self.mounts={s:scene.mount(cfg['mounts'],s) for s in HANDS}
        self.wrist={s:m.body('robot_1/'+s+'_wrist_yaw_link').id for s in HANDS}
        self.palms={s:m.body('robot_1/revo2_'+s+'/'+s+'_hand_base_link').id for s in HANDS}
        self.shoulders={s:m.body('robot_1/'+s+'_shoulder_pitch_link').id for s in HANDS}
        require(all(np.allclose(scene.body(d,self.wrist[s])@self.mounts[s],scene.body(d,self.palms[s]),atol=1e-7)for s in HANDS),'hand mount drift')
        self.ik=StancePair(m)
        self.root=self.ik.root
        self.eff=BodyLayout(m,d)
        self.qref=d.qpos.copy()
        self.robot_rows=np.array([q for body in range(m.nbody) if m.body_rootid[body]==self.root
           for j in range(m.body_jntadr[body],m.body_jntadr[body]+m.body_jntnum[body])
           for q in range(m.jnt_qposadr[j],m.jnt_qposadr[j]+(7 if m.jnt_type[j]==mj.mjtJoint.mjJNT_FREE else 1))])
        require(len(self.robot_rows)==58 and self.ik.rq==0,'changed G1 skeleton')
        self.score=NS(seat=m.body(scene.UPPER).id,floor_geom_id=m.geom('ground').id,
                      hands={b:(0 if 'left' in m.body(b).name else 1)for b in range(m.nbody) if m.body(b).name.startswith('robot_1/revo2_')})


    def records(self):
        d=self.d
        return dict(time_s=float(d.time),com=d.subtree_com[self.root].copy(),soles=[scene.body(d,i)for i in self.ik.feet],
           base=scene.body(d,self.root), shoulders={s:d.xpos[i].copy()for s,i in self.shoulders.items()},
           hinges=d.qpos[self.eff.q].copy(),palms={s:scene.body(d,i)for s,i in self.palms.items()},
           commands={s:m.state['command'].copy()for s,m in self.hands.items()})

def setup(base,seed):
    episode=Episode(seed)
    layout=dict(episode.manifest(),placement='randomized',random_spawn=True)
    p=Robot(base,episode,layout)
    layout.update(robot_pose=p.qref[p.robot_rows],task='chair_grip',robot_output=False,restore=False,simulation_only=True)
    x=NS(p=p,episode=episode,region=resolve_region(p.cfg['grasp_registry']['chair_upper']),trial=scene,
         create=Coordinator,hand=AgentHand,hands=base/'hands',body=scene.body,cfg=p.cfg,settings=p.opts)
    return x,layout

def judge_summary(judge,events,phases,controls,refs,tilt,unassisted):
    """Score the stationary reach with the unmodified gates. Audit navigation independently."""
    # Keep a complete 400 Hz history. Walking can have single support, the
    # final fixed reach still requires the exact original double-support gate.
    start=next(i for i,v in enumerate(phases) if v=='raise')
    steps=[i for i,v in enumerate(phases[:start]) if v=='change_stance']
    begin=steps[-1]+1 if steps else next(i for i,v in enumerate(phases) if v!='initialize')
    fixed=copy.copy(judge)
    for key in ('timestamps','opposed','loads','feet','chair','contact','disallowed'):
        setattr(fixed,key,getattr(judge,key)[8*begin:])
    for key in ('palm','finger'):setattr(fixed,key,getattr(judge,key)[begin:])
    summary=fixed.report(events,phases[begin:],controls[8*begin:],np.asarray(refs)[begin:],tilt)
    # Motion during the approach is never excluded from collision or tilt checks.
    contacts=sorted({tuple(v) for row in judge.disallowed[150*8:] for v in row})
    summary['approach_contacts']=contacts
    totals=np.asarray(judge.loads)[150*8:].sum(1)
    summary['minimum_total_foot_N']=float(totals.min())
    labels=np.repeat(np.asarray(phases),8)
    both=(labels!='change_stance')&(labels!='initialize')
    summary['fixed_minimum_N']=np.min(np.asarray(judge.loads)[both],axis=0)
    summary['gates'].update(no_assistance=bool(unassisted),whole_body_safe=not contacts,
         support_during_walk=bool(totals.min()>.03),both_when_stationary=bool(summary['fixed_minimum_N'].min()>.03))
    summary['accepted']=all(summary['gates'].values())
    summary['approach_s']=begin*.02
    return summary

class MobilePlant(Plant):
    def __init__(self,x,base,job,plan):
        super().__init__(x,plan,job)
        self.ep=x.episode
        self.walker=ConfinedApproach(self.m,self.host.arm,base)
        self.empty_ready=self.q.copy()
        self.sequence=0
        self.image=None
        self.complete=False
        self.commands=[]
        self.prepared=None
        self.calibration=None
        self.out_root=job
        self.latest=None
        self.last_optical_count=None
        self.stopped=None
        self.tries=0
        self.step_count=0
        self.epoch=0
        self.controller=None
        self.model_gpu=self.walker.policy.graph.get_providers()[0]
        require(self.model_gpu=='CUDAExecutionProvider','Metatron requires GPU')
        self.seen=[]

    def start_run(self):
        for _ in range(150):self.tick('initialize',self.q,self.f,False)
        self.controller=Coordinator(self)

    def sense(self):
        state=super().sense()
        state.update(q_rad=self.d.qpos[self.p.eff.q].copy(),dq_rad_s=self.d.qvel[self.p.eff.v].copy())
        return state

    def public_state(self):
        s=self.sense()
        s['hands']={k:{a:v for a,v in h.items() if a in ('fk','wrist_fk','encoder_rad')}for k,h in s['hands'].items()}
        return dict(time_s=s['time_s'],robot=s,vision=copy.deepcopy(self.latest) if self.latest else {'status':'unobserved'},
                    task=dict(id='chair_mobile',success=bool(self.scores and self.scores['accepted']),
                     method_success=dict(observed_agent_hand_b74=bool(self.complete and len(self.executed)==2))))

    def invalidate(self):
        self.current_environment=()
        self.grasps.clear()
        self.registrations.clear()
        self.last_registration=None
        self.prepared=None
        if self.latest is not None:self.latest['stale']=True
        self.view=None

    def corridor(self, view, base):
        return sensed_path(self, view, base)

    def capture_one(self):
        if self.last_optical_count==self.actions:raise ValueError('unchanged_state_no_new_exposure')
        if self.sequence>=10:raise ValueError('exposure_budget_exhausted')
        self.invalidate()
        phase='view_%02d'%self.sequence
        self.exposure=self.device.pair(mj,self.m,self.sequence)
        self.view=copy.copy(self.d)
        rec=self.records()
        self.body_at_capture=self.body()
        signals,refs,frame=self.during('observe',lambda:self.sensor.capture(
                self.view,phase,['chair','desk'],rec['palms']))
        self.sequence+=1
        self.last_optical_count=self.actions
        self.frame=frame
        self.view=dict(id=frame,findings={'worktop':None})
        self.stamp=self.command_count
        self.image=self.sensor.dir/phase/'rgb.png'
        report=self.sensor.log[-1]
        def align():
            offset=relocalize({},[(signals[s][:3,3],v)for s,v in refs.items()],calibration=self.calibration)
            if offset.get('source')=='current':self.calibration=np.asarray(offset['bias'],float)
            correction=np.asarray(offset['bias']) if offset.get('bias') is not None else None
            if 'chair' in signals and correction is not None:
                seat=signals['chair'].copy()
                seat[:3,3]-=correction
                self.last_registration=seat
            reason=report.get('details',{}).get('chair',{}).get('error')
            if self.last_registration is None and not reason:reason='no_housing_alignment' if correction is None else 'no_backrest_registration'
            view=assess_view(rec['base'],self.last_registration,self.ctx.region,
                   getattr(self.sensor,'depth_samples',{}).get('chair'),getattr(self.sensor,'rays',{}).get('chair'),
                   correction,arm_lengths(self.controller.k,self.body_at_capture),reason)
            view.update(frame_id=frame,frame_time_s=report['time_s'],source='sam3_wapr_rgbd',stale=False,
                        status='captured',calibration=offset.get('source'),calibration_qualified=False)
            return view
        self.latest=self.during('spatial_analysis',align)
        self.during('depth_clearance',lambda:self.corridor(self.latest,rec['base']))
        self.seen.append(dict(action_count=self.actions,frame=frame,phase=phase,observation=copy.deepcopy(self.latest)))
        return dict(registered=self.last_registration is not None,view=copy.deepcopy(self.latest))

    def adjust(self,xy_m,yaw_rad):
        require(self.step_count<8,'movement_budget_exhausted')
        if self.latest is None or self.latest.get('stale'):raise ValueError('reobserve_before_new_stance')
        old=self.command_count
        self.step_count+=1
        try:
            result=shift(self,self.controller,dict(xy_m=xy_m,yaw_rad=yaw_rad,held=[]))
            # A finite stationary hold after locomotion keeps odometry aligned
            # with the next exposure. This is a commanded settle, not another view.
            return dict(result,**settle_free(self))
        finally:
            if self.command_count>old:self.invalidate()

    def review(self,observation_id):
        if not self.latest or self.latest.get('stale') or observation_id!=self.frame or self.last_registration is None:
            raise ValueError('valid_current_registration_required')
        if self.prepared is not None:return self.prepared['public']
        self.tries+=1
        folder=self.out_root/('pair_%02d'%self.tries)
        folder.mkdir()
        self.out=folder
        try:
            proposal=self.propose()
        finally:
            self.out=self.out_root
        from .recipe import approach, align_free
        orient=self.last_registration[:3,:3]
        seq=approach(proposal,orient[:,2],orient[:,1])
        align_free(seq, self.controller, self.walker, orient[:,2], orient[:,1])
        receipt=self.controller.apply(seq,True)
        from rsi_agent_hand.common import digest
        key=digest(dict(frame=observation_id,seq=seq))
        public=dict(plan_id=key,assessment=receipt['assessment'],duration_s=sum(x['duration'] for x in receipt['segments']),
                    approach_xyzw=[{s:r[s]['xyzw'] for s in HANDS} for r in seq[:2]],
                    preview=True,observation_id=observation_id)
        self.prepared=dict(public=public,sequence=seq)
        save(folder/'request.json',seq)
        save(folder/'preview.json',receipt)
        return public

    def execute(self,plan_id):
        if self.complete or self.prepared is None or plan_id!=self.prepared['public']['plan_id']:
            raise ValueError('request_current_preview')
        sequence=self.prepared['sequence']
        result=self.controller.apply(sequence,False)
        self.invalidate()
        self.complete=True
        self.scores=judge_summary(self.judge,self.events,self.phases,self.ctrl,self.refs,self.monitor.evidence(),self.unassisted)
        return dict(result,tracking=palm_tracking(self.controller.goal,self.sense()['hands']))

    def archive(self):
        from collections import Counter
        counts=Counter((self.phases[i//8] if i//8<len(self.phases) else 'partial',*c)
            for i,row in enumerate(self.judge.disallowed) for c in row)
        save(self.out_root/'contact-audit.json',dict(records=[dict(phase=p,kind=k,links=[a,b],samples=n)
            for (p,k,a,b),n in counts.items()]))
        self.sensor.close()
        if self.sensor.log:shutil.copytree(self.sensor.dir,self.out_root/'frames')
        save(self.out_root/'events.json',self.events)
        save(self.out_root/'observations.json',self.seen)
        save(self.out_root/'timing.json',[asdict(v)for v in self.slow.log])
        save(self.out_root/'tools.json',self.commands)
        np.savez_compressed(self.out_root/'trajectory.npz', initial=self.start,states=self.states,controls=self.ctrl,
            phases=np.asarray(self.phases,dtype=str),refs=self.refs,contact=self.judge.contact,opposed=self.judge.opposed,
            loads=self.judge.loads,feet=self.judge.feet,palm=self.judge.palm,seat=self.judge.chair)

