"""Soft IK clearance from measured geometry, using only the robot CAD.

The plant's obstacle bodies and contact state are not inputs. A surface
constraint can influence a joint solution, never teleport a link or an object.
"""
from __future__ import annotations
import numpy as np


def hull_samples(m,body):
    """Extreme points of the robot link's own collision mesh in link axes."""
    from scipy.spatial.transform import Rotation
    clouds=[]
    directions=np.mgrid[-1:2,-1:2,-1:2].reshape(3,-1).T
    for g in np.flatnonzero((m.geom_bodyid==body)&(m.geom_contype!=0)):
        i=m.geom_dataid[g]
        if i<0:
            continue
        a=m.mesh_vertadr[i]
        raw=m.mesh_vert[a:a+m.mesh_vertnum[i]]
        subset=np.unique((raw@directions.T).argmax(0))
        R=Rotation.from_quat(np.roll(m.geom_quat[g],-1)).as_matrix()
        clouds.append(raw[subset]@R.T+m.geom_pos[g])
    if clouds:
        return np.concatenate(clouds)
    return np.empty((0,3))


class SupportEdge:
    """Linearise the nearest exposed boundary at each IK iteration."""
    def __init__(self,robot,patch):
        self.top=patch['front']
        self.F=np.r_[patch['forward'],0.]
        self.Y=np.r_[-self.F[1],self.F[0],0.]
        self.half=.5*patch['width_m']+.045
        self.depth=patch['depth_m']+.025
        self.links=[]
        m=robot.m
        for side in ('left','right'):
            ids=[]
            labels=[]
            for label in ('elbow','wrist_roll','wrist_pitch','shoulder_yaw',
                          'shoulder_pitch','shoulder_roll'):
                i=m.body('robot_1/'+side+'_'+label+'_link').id
                samples=hull_samples(m,i)
                ids.append(samples)
                labels.extend([i]*len(samples))
            points=np.concatenate(ids)
            if labels:
                self.links.append((np.array(labels),points))
        torso=m.body('robot_1/torso_link').id
        points=hull_samples(m,torso)
        if len(points):
            self.links.append((np.full(len(points),torso,dtype=int),points))
        self.planes=np.stack([self.F,-self.F,self.Y,-self.Y,[0.,0.,1.]])
        self.offset=np.array([self.depth,-.006,self.half,self.half,0.])
        self.bilateral=None

    def active(self,ik):
        k=ik.scratch
        for idx,local in self.links:
            xyz=k.xpos[idx]+np.einsum('nij,nj->ni',k.xmat[idx].reshape(-1,3,3),local)
            dist=(xyz-self.top)@self.planes.T-self.offset
            nearest=dist.max(1)
            j=np.argmin(nearest)
            if nearest[j]<.010:
                direction=self.planes[dist[j].argmax()]
                yield idx[j],xyz[j],direction,.010-nearest[j]

    def rows(self,ik,A,B):
        import mujoco as mj
        A[:]=0.
        B[:]=0.
        # Retain any existing forearm-pair separation constraint. Use
        # the available rows for the largest unresolved distances.
        if self.bilateral is not None:
            self.bilateral.rows(ik,A,B)
        for body,point,normal,gap in self.active(ik):
            weight=2.45
            i=np.argmin(abs(B))
            correction=weight*min(.024,gap)
            if abs(B[i])<correction:
                mj.mj_jac(ik.m,ik.scratch,ik.jp,None,point,int(body))
                A[i]=weight*normal@ik.jp[:,ik.V]
                B[i]=correction


def refine(r,prior,goals,pelvis,steps,nominal,center):
    """Correct the current knot only when a measured edge is in the way."""
    from coordinated import fixed
    from physical import SIDES
    p=r.p
    margin=r.edge_ik
    q=prior[0]
    p.ik.poses(q)
    if not any(True for _ in margin.active(p.ik)):
        return prior
    margin.bilateral=getattr(r,'separation',None)
    hands=[]
    for side in SIDES:
        if hasattr(r,'p2'):
            w=r.p2(np.eye(4),goals[side],p.cfg["mounts"][side])[1]
        else:
            w=goals[side]@np.linalg.inv(p.mounts[side])
        hands.append((w[:3,3],w[:3,:3]))
    return fixed(p.ik,q,p.feet,hands,
                 r.pelvis if pelvis is None else np.asarray(pelvis),
                 p.unloaded if nominal is None else nominal,
                 min(steps,14),r.com if center is None else center,free=None,separation=margin)
