"""Unloaded palms can rotate during a translation after deliberate release.

The measured pose sets the initial condition. No simulation object pose,
contact label, fixture, task deadline or joint state reset enters this solver.
Both arms use one time law and the Metatron five-point controller.
"""
from __future__ import annotations
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from rsi_sim2real.paired_profile import parameterize
from rsi_sim2real.paired_preview import reference
from .measured_start import first_reference


def _frames(k, q, palms):
    k.poses(q)
    d=k.scratch
    return {s:(d.xpos[b].copy(), d.xmat[b].reshape(3,3).copy()) for s,b in palms.items()}


def _leg(k, q0, palms, goals, weight):
    m,d = k.m,k.scratch
    q=q0.copy()
    for s,b in palms.items():
        columns=np.array([j for j,i in enumerate(k.q)
            if m.joint(int(m.dof_jntid[k.V[j+6]])).name.split('/')[-1].startswith(s+'_')
            and m.body_rootid[b]==k.root
            and m.jnt_bodyid[m.dof_jntid[k.V[j+6]]] not in k.feet
            and j>=15])
        if len(columns)!=7:raise ValueError('expected a seven-axis arm chain')
        dof=k.V[6+columns]
        joints=k.q[columns]
        target,orientation=goals[s]
        lo,hi=k.lo[columns].copy(), k.hi[columns].copy()
        # Do not start a new wrist path by snapping a measured shoulder
        # into an interior posture. Allow movement away from the trunk.
        if s=='left':lo[1]=max(lo[1],.01)
        else:hi[1]=min(hi[1],-.01)
        lo=np.minimum(lo,q[joints]);hi=np.maximum(hi,q[joints])
        for _ in range(18):
            k.poses(q)
            p=d.xpos[b];rot=d.xmat[b].reshape(3,3)
            mj.mj_jacBody(m,d,k.jp,k.jr,b)
            A=np.vstack((k.jp[:,dof], weight*k.jr[:,dof]))
            error=np.r_[target-p,weight*Rotation.from_matrix(orientation@rot.T).as_rotvec()]
            normal=A.T@A+.00014*np.eye(7)
            rhs=A.T@error+.00011*(q0[joints]-q[joints])
            delta=np.zeros(7)
            if mj.mju_boxQP(delta,np.empty((7,14)),None,normal,-rhs,
                     np.maximum(-.048,lo-q[joints]),np.minimum(.048,hi-q[joints]))<0:
                raise ValueError('clearance IK failed')
            q[joints]+=delta
            if np.linalg.norm(delta)<.00008:break
    return q


def plan(p, q0, palms, segments, *, weight=.038, speed=.16):
    """Free orientation, fixed feet and pelvis. Return achieved displacement explicitly."""
    k=p.controller.k
    indices=p.host.arm.q
    limits=k.m.jnt_range[p.host.joints]
    y=first_reference(q0,indices,limits)
    raw=y.copy()
    h0=_frames(k,y,palms)
    parts=[];info=[]
    for label,vector in segments:
        v=np.asarray(vector,dtype=float)
        length=np.linalg.norm(v)
        if not length:continue
        if v.shape!=(3,) or not np.isfinite(v).all() or length>.4:
            raise ValueError('finite local departure vector required')
        start=_frames(k,y,palms)
        knots=np.linspace(0,1,int(np.ceil(length/.008))+3)
        rows=[y.copy()]
        for t in knots[1:]:
            goals={s:(a+t*v,b) for s,(a,b) in start.items()}
            y=_leg(k,y,palms,goals,weight)
            rows.append(y.copy())
        body,base,u,rates=parameterize(k,knots,np.array(rows),max(45,int(np.ceil(length/speed/.02))),indices)
        if np.any(body < limits[:,0]-1.e-7) or np.any(body > limits[:,1]+1.e-7):
            raise ValueError('invalid departure joint reference')
        ended=_frames(k,y,palms)
        moved=np.array([ended[s][0]-start[s][0] for s in palms])
        pose_error=np.linalg.norm(moved-v,axis=1)
        minimum=.005
        # Require both arms to make progress along the requested exit
        # axis, with no self-penetration anywhere on the actual motor path.
        prior=np.zeros(len(palms))
        for row in body:
            scratch=y.copy()
            scratch[indices]=row
            for hull in p.controller.hulls:
                gaps=hull.gaps(scratch)
                if gaps:minimum=min(minimum,min(gaps.values()))
            step=_frames(k,scratch,palms)
            along=np.array([(step[s][0]-start[s][0])@v/length for s in palms])
            if np.any(along<prior-.002):raise ValueError('departure reverses direction')
            prior=np.maximum(along,prior)
        if minimum < -1e-5:
            raise ValueError('self contact on departure')
        if (prior<min(.016,.60*length)).any():
            raise ValueError('insufficient motion in requested direction')
        parts.append((body[1:],None,None,None,None,y.copy(),base[1:],label))
        info.append(dict(label=label,requested_m=v,solved_m=moved,endpoint_error_m=pose_error,
                         rotation_relaxed=True,minimum_gap_m=minimum,rates=rates))
    track=reference(k,raw,parts,indices)
    return track,parts,info


def translate(p,segments, *, unloaded):
    if not segments:return []
    start=p.body()
    palms=p.palms.copy()
    weight=.038 if unloaded else .15
    origin = p.walker.native.last.copy()
    def preview():
        from rsi_sim2real.native_plant import projected_path
        # In contact both hands must follow the handle, including a
        # reversal. Bound peak speed of the smooth quintic to .068 m/s.
        track,parts,info=plan(p,start,palms,segments,weight=weight,speed=.16 if unloaded else .036)
        offset=0
        paths=[]
        for part in parts:
            size=len(part[0])
            paths.append((part[-1],projected_path(p.walker,track[0][offset:offset+size+1], origin=origin)))
            offset+=size
        return paths,info
    paths,info=p.during('departure_plan' if unloaded else 'pair_adjust_plan',preview)
    for note in info:
        note['rotation_relaxed']=unloaded
        if not unloaded and max(note['endpoint_error_m'])>.008:
            raise ValueError('paired translation requires a different reach')
    for label,path in paths:
        for i in range(1,path.n+1):
            p.tick(label,p.q,p.f,reference=path,index=i)
    end=p.sense()
    p.controller.goal={s:np.array(end['hands'][s]['fk'])for s in palms}
    p.controller.solved=p.body()
    p.events.append(dict(type='unloaded_departure' if unloaded else 'paired_translation',time=p.d.time,segments=info))
    return info
