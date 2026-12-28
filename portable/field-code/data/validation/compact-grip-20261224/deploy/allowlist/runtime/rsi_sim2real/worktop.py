"""A broad visible support patch for approach and collision clearance.

Only a registered depth map and the exposure-time optical frame are used.
No mesh, map, fixed workcell pose, temporal filter or object center inference.
"""
from __future__ import annotations

import math
import numpy as np


def edge(depth,cal,base,*,near_z=None):
    # Use actual returns, not a grid interpolated across occlusions.
    k=np.asarray(cal['K'])
    f=np.asarray(cal['world_T_camera'])
    y,x=np.nonzero((depth>.08)&(depth<2.85))
    s=max(1,len(y)//32000)
    y,x=y[::s],x[::s]
    dirs=np.column_stack(((x-k[0,2])/k[0,0],(y-k[1,2])/k[1,1],np.ones(len(y))))
    xyz=(dirs*depth[y,x,None])@f[:3,:3].T+f[:3,3]
    forward=f[:2,2]
    forward=forward/max(1e-6,np.linalg.norm(forward))
    mid=np.asarray(base)
    ht=xyz[:,2]-mid[2]
    xyz=xyz[(ht>-.27)&(ht<.47)&(((xyz[:,:2]-mid[:2])@forward)>.095)]
    if len(xyz)<360:
        return
    if near_z is not None:
        # Reject shelves which are visibly below or above the item.
        xyz=xyz[(xyz[:,2] > near_z-.128)&(xyz[:,2]<near_z+.022)]
    bins=np.rint(xyz[:,2]/.007).astype(int)
    centers,n=np.unique(bins,return_counts=True)
    for mode in centers[n.argsort()[-3:][::-1]]:
        pts=xyz[abs(xyz[:,2]-.007*mode)<.006]
        if len(pts)<350:
            continue
        if len(pts)>2700:
            pts=pts[::len(pts)//2000]
        # Minimum area rectangle fits the visible edges. Never extrapolate
        # past a clipped patch. A visible point within the plane can stand
        # in for its lateral centre, but never for a target's pose.
        theta=np.arctan2(forward[1],forward[0])+np.deg2rad(np.arange(-33,34))
        axes=np.stack([np.cos(theta),np.sin(theta)])
        x=pts[:,:2]@axes
        y=pts[:,:2]@np.stack([-axes[1],axes[0]])
        a,b=np.quantile(x,[.004,.996],axis=0)
        c,d=np.quantile(y,[.004,.996],axis=0)
        idx=np.argmin((b-a)*(d-c))
        span=b[idx]-a[idx];width=d[idx]-c[idx]
        if span<.16 or width<.26:
            continue
        F=axes[:,idx]; L=np.r_[-F[1],F[0]]
        p=F*a[idx]+.5*(c[idx]+d[idx])*L
        return dict(front=np.r_[p,np.median(pts[:,2])],forward=F,
                    depth_m=float(span),width_m=float(width),returns=len(pts))


def staging(b,distance,points):
    """Align before the one-metre approach only when exposure predicts a
    collision or the work area would be outside the final field of view.
    The subsequent forward action retains the complete requested length.
    """
    target,plate=[p if np.isfinite(p).all() else None for p in points]
    deck=b.driver.worktop
    if deck is None:
        raise RuntimeError("no visible approach surface")
    origin=b.data.qpos[:2]
    F=deck['forward']
    Y=np.r_[-F[1],F[0]]
    now=b.five()[0][:2,0].copy()
    now/=np.linalg.norm(now)
    angle=float(np.arctan2(now[0]*F[1]-now[1]*F[0],now@F))
    edge=deck['front'][:2]
    side=float((edge-origin)@Y)
    if target is not None:
        side=float((target[:2]-origin)@Y+.098)
        if plate is not None:
            side+=.36*float((plate[:2]-target[:2])@Y-.26)
    along=float((edge-origin)@F)-distance
    off_axis=side-distance*float(now@Y)
    # A preparatory movement uses its own uncertain navigation request.
    # Leave space for toe clearance, the final approach and a supported lean.
    if along<.145 or abs(off_axis)>.235 or abs(angle)>.25:
        # Use part of the mandated approach along a diagonal instead
        # of doing a long pure cross-step against the support margins.
        # A clipped table edge alone cannot identify the lateral pickup
        # bearing. In that case face its normal to keep both ends in view.
        turn_part=(float(np.clip(math.copysign(max(abs(side)-.28,0.),side),-.24,.24))
                   if target is not None else 0.)
        turn=float(np.clip(angle+turn_part,-.37,.37))
        side_travel=distance*np.sin(turn-angle)
        backoff=max(.0,.287-along-distance*(1.-np.cos(turn-angle)))
        delta=Y*(side-side_travel)-F*backoff
        if np.linalg.norm(delta)<.05 and abs(turn)<.12:
            return
        print('staging from worktop',np.round([along,side],3),'shift',delta.round(3),'turn',round(turn,3),flush=True)
        b.walk(0.,trim=delta,turn=turn,preparing=True)

