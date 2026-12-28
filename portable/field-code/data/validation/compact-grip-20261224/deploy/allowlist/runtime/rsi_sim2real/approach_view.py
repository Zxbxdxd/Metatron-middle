"""Single exposure obstacle samples for the open-hand approach to any work surface."""
from __future__ import annotations

import numpy as np


def measured_samples(masks,depth,cal,readout):
    """Unproject the visible returns of each requested mask once.

    The common registration offset is supplied by the sensor. No assumed
    surfaces for missing depth and no scene or free-body geometry.
    """
    K=np.array(cal['K'])
    pose=np.asarray(cal['world_T_camera'])
    out={}
    for name,mask in masks.items():
        if mask.shape!=depth.shape:continue
        v,u=np.nonzero(mask & np.isfinite(depth) & (depth>.045) & (depth<2.8))
        if len(u)<24:continue
        stride=max(1,int(np.ceil(len(u)/1900)))
        v,u=v[::stride],u[::stride]
        points=np.column_stack(((u-K[0,2])/K[0,0],(v-K[1,2])/K[1,1],np.ones(len(v))))
        xyz=(points*depth[v,u,None])@pose[:3,:3].T+pose[:3,3]
        # One sensor reading for the origin of this same-exposure cloud.
        # The remaining points are relative distances in the same frame.
        out[name]=readout(xyz[0])+(xyz-xyz[0])
    return out


def limit_lift(base,basis,cloud,start,target,*,radius=.117):
    """Keep the open hand on the near side while crossing the observed height band."""
    p=(cloud-base)@basis
    here=(start-base)@basis
    goal=(target-base)@basis
    lo,hi=sorted((here[1],goal[1]))
    low,top=sorted((here[2],goal[2]))
    yz=(p[:,1]>lo-radius)&(p[:,1]<hi+radius)&(p[:,2]>low-.04)&(p[:,2]<top+.07)
    use=p[yz & (p[:,0]>.028)]
    if len(use)<8 or goal[2]-here[2]<.09:return None
    front=np.quantile(use[:,0],.025)
    bound=front-radius
    if max(goal[0],here[0])<=bound:return None
    return float(bound)


def stage_empty(r,goals):
    """A palm can clear the tabletop while the fingertips still hit a protruding handle."""
    from .feedback import axes
    points=getattr(r,'visible_surfaces',{})
    if not points or getattr(r.p,'servo',None) is not None:return goals,None
    cloud=np.vstack(list(points.values()))
    robot=r.p.records()
    base=robot['base'][:3,3]
    frame=axes(robot['base'])
    updated={k:v.copy() for k,v in goals.items()}
    retreat={k:v.copy() for k,v in robot['palms'].items()}
    need=False
    for side,goal in updated.items():
        start=robot['palms'][side]
        limit=limit_lift(base,frame,cloud,start[:3,3],goal[:3,3])
        if limit is None:continue
        limit=max(.025,limit)
        direction=frame[:,0]
        forward=float((start[:3,3]-base)@direction)
        lead=float((goal[:3,3]-base)@direction)
        gap=max(0.,forward-limit)
        if gap>.028:
            retreat[side][:3,3]-=direction*min(gap+.018,.145)
            need=True
        goal[:3,3]-=direction*min(.17,max(0.,lead-limit))
        r.events.append(dict(type='visible_approach',side=side,start_m=forward,
                             desired_m=lead,limit_m=limit,retreat_m=gap))
    return updated,(retreat if need else None)

