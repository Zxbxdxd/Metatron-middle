"""Paired manipulation feedback from joint encoders and delayed body FK only."""
from __future__ import annotations
import numpy as np


def resistance(command,measured):
    """Opposition of the thumb group and the other fingers in channel units."""
    diff=np.asarray(command)-np.asarray(measured)
    if diff.shape!=(6,) or not np.isfinite(diff).all():raise ValueError('six finite hand channels required')
    return float(max(0.,min(np.max(diff[:2]),np.max(diff[2:]))))


def encoders(p,side):
    hand=p.hands[side]
    q=p.d.qpos[hand.qadr[hand.active_rows]]
    return hand.state['command']-q


class CoupledHands:
    """Maintain a measured grasp line against differential wrist and base tracking errors.

    No knowledge of executed navigation disturbances, object pose, contact ID,
    body wrenches or final target score. Integrated correction is rate limited.
    """
    sides=('left','right')

    def __init__(self,p,axis,events):
        self.events=events
        self.axis=np.array(axis,float)
        self.axis/=np.linalg.norm(self.axis)
        self.side=np.cross([0.,0.,1.],self.axis)
        poses=p.records()['palms']
        origin=np.stack([poses[s][:3,3] for s in self.sides])
        self.facing=np.stack([poses[s][:3,:3] for s in self.sides])
        self.start=origin.mean(0)
        self.line=origin[0]-origin[1]
        self.offset=np.zeros((2,3))
        self.load=np.array([self.strength(p,s) for s in self.sides])
        self.ref=np.maximum(.008,self.load.copy())
        self.fade=np.zeros(2,dtype=int)
        self.weak=np.zeros(2,dtype=bool)
        self.samples=0
        self.angular=np.zeros((2,3))
        self.events.append(dict(type='paired_hold',target_line_m=self.line,initial_encoder_rad=self.load.copy()))

    @staticmethod
    def strength(p,s):
        # A deflected digit is evidence of resistance, not a force sensor.
        residual=encoders(p,s)
        return float(np.max(abs(residual[2:])))

    def update(self,p,remaining):
        from scipy.spatial.transform import Rotation
        data=p.d
        hands=np.stack([data.xpos[p.palms[s]] for s in self.sides])
        residual=self.line-(hands[0]-hands[1])
        travel=hands.mean(axis=0)-self.start
        lateral=float(travel@self.side)
        self.samples+=1
        floor_normal=np.array([0.,0.,1.])
        for n,s in enumerate(self.sides):
            self.load[n]+=.24*(self.strength(p,s)-self.load[n])
            low=self.load[n]<max(.003,self.ref[n]*.27)
            self.fade[n]=np.clip(self.fade[n]+(1 if low else -2),0,12)
            weak=self.fade[n]>=5
            if self.weak[n]!=weak:
                self.weak[n]=weak
                self.events.append(dict(type='paired_reach' if weak else 'paired_response',
                    tick=self.samples,side=s,resistance_rad=self.load[n],lateral_m=lateral))
            # Recover a vanishing side without pulling the supporting side away.
            direction=1.-2*n
            # The two hands translate a rigid, level support. Preserve the
            # starting contact height instead of accumulating vertical base drift.
            wanted=.81*direction*residual
            wanted-=floor_normal*np.clip(1.1*travel[2],-.02,.035)
            wanted-=self.side*np.clip(getattr(self,'lateral_gain',.27)*lateral,-.036,.036)
            decay=np.clip(1.-self.load[n]/self.ref[n],0.,1.)
            if self.fade[1-n]<5:wanted+=self.axis*(.008*decay)
            # A rising wrist can peel the fingers away long before the
            # encoder signal disappears. Reduce drift while still loaded.
            excess=travel[2]-.5*direction*residual[2]
            lift=max(0.,excess-.005)
            wanted-=floor_normal*min(.04,2.8*lift)
            gain=.051+.066*decay
            self.offset[n]+=np.clip(gain*(wanted-.42*self.offset[n]),-.00165,.00165)
            self.offset[n]=np.clip(self.offset[n],[-.05,-.05,-.072],[.05,.05,.035])
            orientation=data.xmat[p.palms[s]].reshape(3,3)
            rotation=Rotation.from_matrix(self.facing[n]@orientation.T).as_rotvec()
            self.angular[n]+=np.clip(.055*(rotation-.6*self.angular[n]),-.003,.003)
            self.angular[n]=np.clip(self.angular[n],-.11,.11)
        if remaining<=2 or self.samples%20==0:
            self.events.append(dict(type='paired_feedback',tick=self.samples,height_delta_m=travel[2],
                relative_error_m=residual,resistance_rad=self.load.copy(),offset_m=self.offset.copy()))
        return np.column_stack((self.offset,self.angular))

    def increase_grip(self,r):
        """Maintain modest closure reserve on a shared rigid object using verified hand limits."""
        commands={}
        for s in self.sides:
            h=r.b.hands[s]
            measured=r.p.hands[s].state['command']
            earlier=r.open[s]
            delta=np.clip((measured-earlier)*.18,-.074,.074)
            delta[0]=0.
            for a in (1.,.5):
                nxt=np.clip(measured+a*delta,h.profile.lower,h.profile.upper)
                if not h.collision_pairs(.00004,drive=nxt):
                    commands[s]=nxt
                    break
        if commands:
            r.move('stabilize_pair',.35,fingers=commands)
            self.load=np.array([self.strength(r.p,s) for s in self.sides])
            self.ref=np.maximum(.008,self.load.copy())
            self.events.append(dict(type='paired_preload',resistance_rad=self.load.copy()))
