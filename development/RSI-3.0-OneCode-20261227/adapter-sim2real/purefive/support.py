import math
import numpy as np
from types import SimpleNamespace
def _hull(vertices):
    """CCW sole hull. The normals point out of the polygon."""
    points=sorted(set(map(tuple,vertices[:,:2])))
    def one(seq):
        result=[]
        for p in seq:
            while len(result)>1:
                a,b=result[-2:]
                if (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])>1.e-12:break
                result.pop()
            result.append(p)
        return result[:-1]
    p=np.asarray(one(points)+one(reversed(points)))
    if len(p)<3:return None
    diff=np.roll(p,-1,axis=0)-p
    normal=np.column_stack([diff[:,1],-diff[:,0]])
    normal/=np.linalg.norm(normal,axis=1)[:,None]
    return normal,(p*normal).sum(1)

def reserve(groups,points):
    hull=_hull(np.vstack(groups))
    if hull is None:return None
    normals,support=hull
    gap=support[None,:]-np.asarray(points)[:,:2]@normals.T
    i,j=np.unravel_index(gap.argmin(),gap.shape)
    return float(gap[i,j]),normals[j],int(i)

def norm(x):return float(np.linalg.norm(x))

def unit(x):
    return np.asarray(x,float)/max(1.e-9,norm(x))

def read_kinematics(ik,q,stamp):
    """Robot FK only. No workpiece joints, estimated leg forces, contact state or live physics."""
    from ._soles import soles
    feet=ik.poses(q)[:2]
    cloud=soles(ik,feet)
    d=ik.scratch
    return sample(stamp,cloud,np.stack([t for t,_ in feet]),d.subtree_com[ik.root],
                  d.xmat[ik.root],d.xmat[ik.torso])

def read_policy_input(w):
    from ._soles import soles
    d=w.data
    feet=[(d.xpos[i].copy(),d.xmat[i].reshape(3,3).copy()) for i in w.feet]
    cloud=soles(SimpleNamespace(m=w.model,feet=w.feet),feet)
    return sample(d.time,cloud,d.xpos[w.feet],d.subtree_com[w.base],d.xmat[w.base],d.xmat[w.torso])

def sample(stamp,cloud,feet,com,pelvis,torso):
    R=np.asarray(torso).reshape(3,3)
    f=unit(np.asarray(pelvis).reshape(3,3)[:2,0])
    return dict(time=float(stamp),soles=[np.asarray(c).copy() for c in cloud],
                feet=np.asarray(feet).copy(),com=np.asarray(com).copy(),
                basis=np.array([[f[0],-f[1]],[f[1],f[0]]]),
                tilt=float(np.degrees(np.arccos(np.clip(R[2,2],-1,1)))),lean=R[:2,2].copy())

def forecast(state,velocity):
    sole=state["soles"]
    h=float(state["com"][2]-np.vstack(sole)[:,2].mean())
    if not 0.<h<2. or not np.isfinite(velocity).all():return None
    com=state["com"][:2]
    cp=com+np.asarray(velocity)*math.sqrt(h/9.81)
    result=reserve(sole,np.stack((com,cp)))
    if result is None:return None
    gap,n,idx=result
    return dict(min_mm=round(gap*1000,3),limiter="capture" if idx else "com",
          point_xy_m=cp.tolist(),edge_direction=n.tolist(),
          edge_base=(state["basis"].T@n).round(4).tolist(),
          tilt_deg=round(state["tilt"],3),
          height_gap_mm=round(1000*abs(float(sole[0][:,2].min()-sole[1][:,2].min())),3),
          force_input=False)

