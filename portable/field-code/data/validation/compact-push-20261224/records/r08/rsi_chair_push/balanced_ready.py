"""A double-support transition from empty-hand walking to a chosen arm posture.

The measured soles and the articulated robot alone define the feasible
centre of mass. No payload coordinates, success flags or extra forces.
"""
from __future__ import annotations
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from rsi_sim2real.paired_reach import soles
from rsi_sim2real.paired_profile import parameterize
from rsi_sim2real.paired_preview import reference
from rsi_sim2real.coordinated_ik import _bounded
from .measured_start import first_reference


def center_knot(k, measured, prev, feet, center):
    """Preserve the pelvis orientation, ankle poses and prescribed arm joints."""
    m,trial=k.m,k.scratch
    dofs=np.r_[k.V[:3],k.V[6:18]]
    where=np.r_[np.arange(k.rq,k.rq+3),k.q[:12]]
    prior=measured[where]
    cap=np.r_[[.008,.008,.006],np.full(12,.052)]
    lo=prior-np.r_[[.085,.085,.045],np.full(12,.4)]
    hi=prior+np.r_[[.085,.085,.028],np.full(12,.4)]
    lo[3:]=np.minimum(prior[3:],np.maximum(lo[3:],k.lo[:12]))
    hi[3:]=np.maximum(prior[3:],np.minimum(hi[3:],k.hi[:12]))
    weight=np.repeat([.006,.08,.009],[2,1,12])
    q=prev.copy()
    for iteration in range(12):
        pose=k.poses(q)
        J=[];e=[]
        for (point,rot),(where_now,rot_now),b in zip(feet,pose,k.feet):
            mj.mj_jacBody(m,trial,k.jp,k.jr,b)
            J.extend([4.*k.jp[:,dofs],.90*k.jr[:,dofs]])
            e.extend([4.*(point-where_now),.90*Rotation.from_matrix(rot@rot_now.T).as_rotvec()])
        mj.mj_jacSubtreeCom(m,trial,k.jp,k.root)
        J.append(2.*k.jp[:2,dofs]);e.append(2.*(center-trial.subtree_com[k.root,:2]))
        J=np.vstack(J)
        h=J.T@J+np.diag(weight**2+1e-5)
        w=J.T@np.concatenate(e)+weight**2*(prior-q[where])
        step=_bounded(h,-w,np.maximum(-cap,lo-q[where]),np.minimum(cap,hi-q[where]))
        q[where]+=step
        if max(abs(step))<.000012:break
    return q


def prepare(k, initial, joints, arms, goal, limits):
    start=first_reference(initial,joints,limits)
    feet=k.poses(initial)[:2]
    com0=k.scratch.subtree_com[k.root,:2].copy()
    polygons=soles(k,feet)
    pivot=np.mean([group[:,:2].mean(0) for group in polygons],axis=0)
    # Leave the centre where it is for already centred arrivals. Phase a
    # recentering motion together with the unloaded arms at the stance edge.
    delta=pivot-com0;L=np.linalg.norm(delta)
    shift=delta*min(.75,.045/max(1e-8,L),max(0.,1.-.014/max(1e-8,L)))
    q=start.copy()
    diff=goal[arms]-q[joints[arms]]
    knots=np.linspace(0.,1.,max(11,min(38,1+int(max(abs(diff))/.047))))
    path=[start.copy()]
    for u in knots[1:]:
        q[joints[arms]]=start[joints[arms]]+u*diff
        q=center_knot(k,start,q,feet,com0+u*shift)
        path.append(q.copy())
    body,bases,progress,rates=parameterize(k,knots,np.array(path),44,joints)
    if np.any(body<limits[:,0]-1.e-7) or np.any(body>limits[:,1]+1.e-7):
        raise ValueError("non-admissible arrival reference")
    rows=body[1:]
    parts=[(rows,None,None,None,None,None,bases[1:],None)]
    track=reference(k,start,parts,joints)
    return rows,bases[1:],track,dict(shift_m=shift,initial_com_m=com0,pivot_m=pivot,
           end_residual_m=track[2][-1]-com0-shift,time_law=rates)


def finish_free(p,controller,home,*,occupied):
    if occupied:raise ValueError("free-arm transition only")
    h=p.host;k=controller.k
    initial=p.body()
    joints=p.walker.e.q.copy()
    arms=np.concatenate(p.walker.arm_indices)
    origin = p.walker.native.last.copy()
    def preview():
        from rsi_sim2real.native_plant import projected_path
        _,_,track,note=prepare(k,initial,joints,arms,home,k.m.jnt_range[h.joints])
        return projected_path(p.walker,track[0], origin=origin),note
    path,note=p.during("arrival_plan",preview)
    start=p.d.time
    for i in range(1,path.n+1):
        p.tick("stance_ready",p.q,p.f,reference=path,index=i)
    p.events.append(dict(type="unloaded_arrival",start_s=start,end_s=p.d.time,
                         control_ticks=path.n,support_plan=note))
    controller.solved=p.body()
    controller.goal={s:np.array(v["fk"])for s,v in p.sense()["hands"].items()}
    return .02*path.n

