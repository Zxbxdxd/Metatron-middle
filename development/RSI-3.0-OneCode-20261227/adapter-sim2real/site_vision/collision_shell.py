"""Field-only narrow phase for the two G1 hip shells.

Keep MuJoCo's full convex body as the broad phase. A positive distance
requires a separating plane over every relevant vertex. For a closed
roll shell we may use the union of convex covers of clipped solid slabs.
This is a kinematic CAD calculation, never an assertion of physical contact.
"""
from functools import lru_cache

import numpy as np
import mujoco as mj
import mesh_interval as interval

CLEAR=.0005


def closed_slices(vertices,faces,count=24):
    """Keep every vertex and every edge/plane intersection.

    The intersection of a closed polyhedral solid and a slab lies in the
    convex hull of those points, including cut caps. Unclosed shells,
    inconsistent winding and degenerate input cannot yield a certificate.
    """
    v=np.asarray(vertices,dtype=float)
    f=np.asarray(faces)
    if (v.ndim!=2 or v.shape[1]!=3 or not len(v) or not np.isfinite(v).all() or
        f.ndim!=2 or f.shape[1]!=3 or not len(f) or f.dtype.kind not in "ui"
        or f.min()<0 or f.max()>=len(v) or count<1 or len(np.unique(f))!=len(v)):
        return ()
    edges=np.vstack((f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]))
    direct=np.unique(edges,axis=0)
    paired,counts=np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
    if np.any(counts!=2) or len(direct)!=len(edges) or np.any(paired[:,0]==paired[:,1]):
        return ()
    a,b=v[paired[:,0]],v[paired[:,1]]
    z=v[:,2]
    if z.max()<=z.min():return ()
    cut=np.linspace(z.min(),z.max(),count+1)
    parts=[]
    last=np.empty((0,3))
    for low,high in zip(cut[:-1],cut[1:]):
        crossing=((a[:,2]<high)&(b[:,2]>high))|((b[:,2]<high)&(a[:,2]>high))
        p,q=a[crossing],b[crossing]
        points=p+(high-p[:,2:3])/(q[:,2:3]-p[:,2:3])*(q-p)
        slab=np.vstack((v[(z>=low)&(z<=high)],last,points))
        if len(slab):
            if not np.isfinite(slab).all():return ()
            slab.flags.writeable=False
            parts.append((slab.min(0),slab.max(0),slab))
        last=points
    return tuple(parts)


def vertices(m,g):
    j=int(m.geom_dataid[g])
    if j<0 or m.mesh_vertnum[j]<=0:raise ValueError("missing_collision_mesh")
    k=int(m.mesh_vertadr[j])
    return m.mesh_vert[k:k+int(m.mesh_vertnum[j])].astype(float)


@lru_cache(maxsize=4)
def roll_pieces(model,geom):
    mid=int(model.geom_dataid[geom])
    if mid<0:return ()
    f=int(model.mesh_faceadr[mid])
    return closed_slices(vertices(model,geom),model.mesh_face[f:f+int(model.mesh_facenum[mid])])


def hip_pair(m,pair):
    if any(m.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH for i in pair):return False
    a,b=[m.body(int(m.geom_bodyid[i])).name for i in pair]
    return any(b in ("robot_1/"+side+"_hip_roll_link","robot_1/"+side+"_hip_pitch_link") and
              (a.startswith("robot_1/revo2_"+side+"/") or a.startswith("robot_1/"+side+"_wrist_"))
              for side in ("left","right"))


def cover_bound(m,d,pair):
    a,b=pair
    if not hip_pair(m,pair) or not m.body(int(m.geom_bodyid[b])).name.endswith("_hip_roll_link"):
        return None
    pieces=roll_pieces(m,b)
    if not pieces:return None
    rot=d.geom_xmat.reshape(-1,3,3)
    hand=(vertices(m,a)@rot[a].T+(d.geom_xpos[a]-d.geom_xpos[b]))@rot[b]
    if not np.isfinite(hand).all():raise ValueError("nonfinite_collision_pose")
    pad=float(m.geom_margin[a]+m.geom_margin[b])+1.e-9
    if not np.isfinite(pad) or pad<0:return None
    lo,hi=hand.min(0),hand.max(0)
    def box_gap(item):
        x,y,_=item
        return float(np.linalg.norm(np.maximum(0,np.maximum(x-hi,lo-y))))-pad
    best=float("inf")
    for piece in sorted(pieces,key=box_gap):
        if box_gap(piece)>=best:break
        bound=interval.bounds(piece[2],hand,pad)
        if not bound or bound[0]<CLEAR:return None
        best=min(best,bound[0])
    return best if np.isfinite(best) and best>=CLEAR else None


def corrected(m,d,pair,raw):
    """Replace only a zero or false overlap with full positive evidence."""
    if not np.isfinite(raw):raise ValueError("invalid_gap")
    if raw>0. or not hip_pair(m,pair):return raw,None
    if raw==0.:
        proof=interval.mesh_bounds(m,d,pair)
        if proof and proof[0]>1.e-9:
            return proof[0],"convex_interval"
    bound=cover_bound(m,d,pair)
    if bound is not None:return bound,"closed_hip_slices"
    return raw,None


def corrected_pairs(hull,pose):
    raw=hull.gaps(pose)
    m,d=hull.ik.m,hull.ik.scratch
    return {pair:(gap,*corrected(m,d,pair,gap)) for pair,gap in raw.items()}


def coordinator(base):
    """Only the private R1 layout receives this preview class, never r08 itself."""
    class FieldCoordinator(base):
        def _clearance(self,q,hand,fnext,u,worktop):
            raw=super()._clearance(q,hand,fnext,u,worktop)
            if raw[0]<=0.:
                pose=self.k.scratch.qpos.copy()
                pairs=[v for hull in self.hulls for v in corrected_pairs(hull,pose).values()]
                if not pairs or abs(min(v[0] for v in pairs)-raw[0])>1e-9:
                    raise ValueError("inconsistent_collision_sweep")
                # A partially proven close pair stays below CLEAR.
                raw[0]=min(v[1] for v in pairs)
            return raw
    return FieldCoordinator
