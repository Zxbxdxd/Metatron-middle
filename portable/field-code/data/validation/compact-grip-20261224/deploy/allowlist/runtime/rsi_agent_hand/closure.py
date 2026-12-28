"""Optional six-drive differential closure from encoders only.

A residual is a tracking error in radians. It neither estimates pressure
nor certifies touch. Limits and lag thresholds are simulation fixtures.
"""
from __future__ import annotations

import numpy as np

from . import FINGERS
from .common import require,scalar


def plan(hand,scene,request,points,contacts):
    """Only permit positive flexion on explicitly required closing fingers.

    Individual modifications are rechecked at every command. No mutation
    of the stored candidate or its selected contact groups is allowed.
    """
    limit=request["contact_intent"].get("max_closure_correction_rad",0.)
    if not limit:return None
    from .path import preview_path
    from copy import deepcopy
    p=hand.profile
    target=p.vector(points["squeeze"][-1]["joints_rad"])
    start=p.vector(points["grasp"][-1]["joints_rad"])
    ceiling=target.copy()
    group=[]
    for c in contacts:
        if not c["required"] or c["digit"] not in FINGERS:continue
        j=FINGERS.index(c["digit"])+1
        if target[j]-start[j]<=1.e-5:continue
        group.append(j)
        ceiling[j]=min(p.upper[j],target[j]+limit)
    if len(set(group))<2:return None
    # Validate the common limit on the complete approach/opening trajectory.
    revised=deepcopy(points)
    revised["squeeze"][-1]["joints_rad"]=hand.named(ceiling)
    preview_path(hand,scene,request,revised,contacts)
    return dict(mode="bounded_encoder_lag/1",max_step_rad_s=.072,nominal=hand.named(target),
            maximum=hand.named(ceiling),drives=sorted(set(group)),observations=["sent_rad","measured_rad"],
            pressure_input=False,measured_contact=None,simulation_only=True)


class Closure:
    """A bounded follow task, no force units and no threshold for load-bearing."""
    def __init__(self,profile,config,kinematics=None):
        self.kinematics=kinematics
        self.profile=profile
        self.nom=profile.vector(config["nominal"])
        self.top=profile.vector(config["maximum"])
        self.index=np.array(config["drives"],int)
        self.rate=scalar(config["max_step_rad_s"],"rate",1.e-5,.1)
        require(config["mode"]=="bounded_encoder_lag/1" and 2<=len(set(self.index))==len(self.index)<=5 and
              np.all((self.index>0)&(self.index<6)) and np.all(self.nom<=self.top) and
              np.max(self.top-self.nom)<=.065000001 and np.all((self.top==self.nom)|np.isin(np.arange(6),self.index)),
              "closure_bound","source_mismatch")
        self.command=self.nom.copy()
        self.filtered=np.zeros(6)
        self.last=None
        self.count=0
        self.reason=None

    def update(self,t,sent,measured):
        if self.reason:return self.command.copy()
        if (measured is None or sent is None or not np.isfinite(t) or
                np.shape(sent)!=(6,) or np.shape(measured)!=(6,) or
                not np.isfinite(sent).all() or not np.isfinite(measured).all()):
            self.reason="encoder_missing"
            return self.command.copy()
        dt=.02 if self.last is None else t-self.last
        if not .002<=dt<=.05:
            self.reason="encoder_age"
            return self.command.copy()
        self.last=t
        err=np.asarray(sent)-measured
        if np.max(np.abs(err))>.105 or np.max(np.abs(self.command-sent))>.025:
            self.reason="excess_tracking_error"
            return self.command.copy()
        self.count+=1
        self.filtered+=min(1.,dt/.048)*(err-self.filtered)
        idx=self.index
        peer=float(np.max(self.filtered[idx]))
        # No engagement signature means no extra closure. Never substitute
        # a different digit or keep advancing into a blocked drive.
        if self.count>3 and .0022<peer<.075:
            goal=min(.012,.69*peer)
            delta=np.clip(15.*(goal-self.filtered[idx]),0.,self.rate)*dt
            proposed=self.command.copy()
            proposed[idx]=np.minimum(self.top[idx],self.command[idx]+delta)
            if np.any(proposed!=self.command):
                # The posture with all six drives at their maxima need not
                # contain the worst self-collision. Test each asymmetric update.
                if self.kinematics is None:
                    self.reason="kinematics_missing"
                elif np.any(proposed<self.profile.lower) or np.any(proposed>self.profile.upper):
                    self.reason="limit"
                else:
                    self.kinematics.fk(proposed)
                    if self.kinematics.collision_pairs(.00001):
                        self.reason="self_collision"
                    else:self.command=proposed
        return self.command.copy()

    def receipt(self):
        def named(v):return dict(zip(self.profile.active,v.tolist()))
        return dict(mode="bounded_encoder_lag/1",samples=self.count,last_time_s=self.last,reason=self.reason,
            lag_rad=named(self.filtered),additional_rad=named(self.command-self.nom),
            pressure_input=False,verified_contact=None,verified_load_N=None)


def from_candidate(hand,c,kinematics):
    config=c["constraints"].get("encoder_closure")
    if not config:return None
    require(kinematics.side==c["side"] and kinematics.spec["profile_sha256"]==c["profile_sha256"],
            "wrong_closure_hand","source_mismatch")
    solver=Closure(hand.profile,config,kinematics)
    require(np.allclose(solver.nom,hand.state["target"],atol=.0001,rtol=0.),"wrong_closure_start","source_mismatch")
    return solver


def observed_step(session,hand,solver):
    measurement=session.data.qpos[hand.qadr[hand.active_rows]].copy()
    return solver.update(float(session.data.time),hand.state["command"],measurement)
