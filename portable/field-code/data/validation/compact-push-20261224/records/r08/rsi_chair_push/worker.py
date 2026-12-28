"""Full, continuous chair transport. Only an independent evaluator can credit parking."""
import math,copy
import numpy as np
from rsi_chair_mobile.simulation import setup,MobilePlant
from rsi_sim2real.io import sha
from rsi_sim2real.gpu0_bridge import require
from rsi_sim2real.metatron_walk import heading
from rsi_sim2real.profile import yaw_matrix
from .score import Parking
from .transport import align,transport,release,fine_translation,contact_guidance

class PushPlant(MobilePlant):
    def start_run(self):
        self.stage='free';self.push_count=0
        self.parking=Parking(self.p)
        sample=self.judge.sample
        def record(d,phase):
            sample(d,phase)
            self.parking.sample(d,phase)
        self.judge.sample=record
        super().start_run()
    def public_state(self):
        row=super().public_state()
        row['task']=dict(id='chair_push',success=bool(self.scores and self.scores['accepted']),
            method_success=dict(observed_agent_hand_b74=self.stage=='released' and self.push_count>0))
        row['robot']['control_phase']=self.stage
        for side,hand in self.sense()['hands'].items():
            row['robot']['hands'][side]['command_rad']=hand['command_rad']
        return row
    def corridor(self, view, base):
        contact_guidance(self,view)
        return super().corridor(view,base)
    def observe_scene(self):
        before=self.records()
        self.capture_one()
        observed=self.sensor.log[-1]['measurement']
        meta=self.latest
        if 'desk'in observed and self.calibration is not None:
            desk=np.array(observed['desk'])[:3,3]-self.calibration
            meta['desk_edge_robot_xy_m']=(yaw_matrix(-heading(before['base']))@(desk-before['base'][:3,3])[:2]).tolist()
            if self.last_registration is not None:
                delta=desk-self.last_registration[:3,3]
                basis=self.last_registration[:3,:3]
                meta['edge_projection_m']=[float(delta@basis[:,2]),float(delta@basis[:,0])]
        self.seen[-1]['observation']=copy.deepcopy(meta)
        return dict(view=meta)
    def command(self,skill,args):
        if skill=='observe':
            if args!={'mode':'capture'}:raise ValueError('explicit exposure required')
            ans=self.observe_scene()
        elif skill=='change_stance':ans=align(self,**args)
        elif skill=='preview_bimanual' and self.stage=='free':ans=self.review(**args)
        elif skill=='move_bimanual' and self.stage=='free':
            if not self.prepared:raise ValueError('request_current_preview')
            opened={s:self.prepared['sequence'][0][s]['joints_rad']for s in ('left','right')}
            ans=super().execute(**args)
            self.open_fingers=opened
            self.stage='grip'
            self.complete=False
            self.parking.grasp=self.scores
            self.scores=None
        elif skill=='push_bimanual':ans=transport(self,**args)
        elif skill=='fine_translation':ans=fine_translation(self,**args)
        elif skill=='release_bimanual':ans=release(self,**args)
        elif skill=='hold':
            seconds=float(args['seconds'])
            if not .04<=seconds<=6.:raise ValueError('hold duration .04..6')
            for _ in range(round(seconds/.02)):self.tick('hold',self.q,self.f,False)
            ans=dict(seconds=seconds)
        else:raise ValueError('unknown skill or incorrect precondition')
        if self.stage=='released':self.scores=self.parking.result(self)
        return ans
    def archive(self):
        super().archive()
        if hasattr(self,'parking'):
            self.parking.archive(self)
            self.scores=self.parking.result(self)

def build(base,parent,out,req,seal):
    require(sha(parent/'artifacts/model.mjb')==seal['models']['chair_push']==req['model_sha'],'office model drift')
    x,initial=setup(parent,req['seed'])
    p=PushPlant(x,parent,out,dict(req,run=str(out.parent/'frames')))
    return p,initial

