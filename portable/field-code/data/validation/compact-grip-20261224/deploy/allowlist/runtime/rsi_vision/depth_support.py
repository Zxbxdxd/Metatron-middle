"""One exposure, one RGB mask, one metric mesh. No object labels or world state.

Use the extent of the observed CAD to separate incompatible depth returns
*before* WAPR. An inconsistent result is left unregistered. No invented
pixels, second capture, inferred position, or modification of the raw frame.
"""
from __future__ import annotations

import numpy as np
from scipy.ndimage import distance_transform_edt

VERSION = "single-frame-surface/1"
MIN_POINTS = 24


def _points(z, K, indices):
    v,u=indices
    depth=z[v,u].astype(float,copy=False)
    return np.column_stack(((u-K[0,2])*depth/K[0,0],(v-K[1,2])*depth/K[1,1],depth))


def select_depth(z, mask, K, diameter):
    """Return same-image measured support and an auditable coverage report.

    Axial distance between two points on one rigid object cannot exceed its
    diameter. Pick the most supported such interval. Prefer the inside of
    the RGB silhouette to depth discontinuities at its edge.
    """
    z=np.asarray(z)
    mask=np.asarray(mask,bool)
    K=np.asarray(K,float)
    D=float(diameter)
    if (z.ndim!=2 or z.shape!=mask.shape or K.shape!=(3,3) or
            not np.isfinite(K).all() or min(K[0,0],K[1,1])<=0 or not np.isfinite(D) or D<=0):
        raise ValueError("invalid optical depth, mask, intrinsics or diameter")
    ind=np.nonzero(mask & np.isfinite(z) & (z>0))
    v,u=ind
    n=len(u)
    report=dict(version=VERSION,valid_points=n,diameter_m=D,selected_points=0,selected_fraction=0.,
                ready=False,reason="insufficient_depth")
    kept=np.zeros(mask.shape,bool)
    if n<MIN_POINTS:return kept,report
    depths=z[ind].astype(float)
    middle=float(np.median(depths))
    # Allow for depth sampling and projection at the sensor's metric scale.
    pixel=middle/min(K[0,0],K[1,1])
    pad=float(np.clip(5.*pixel,.003,.012))
    width=D+2.*pad
    report.update(median_z_m=middle,margin_m=pad,interval_width_m=width)
    if np.ptp(depths)<=width:
        chosen=np.ones(n,bool)
        ratio=0.
    else:
        ys,xs=np.nonzero(mask)
        x,y=min(xs),min(ys)
        cropped=mask[y:max(ys)+1,x:max(xs)+1]
        inside=distance_transform_edt(np.pad(cropped,1))[v-y+1,u-x+1]
        weights=.25+.75*np.clip(inside/max(1.,np.percentile(inside,80)),0.,1.)
        order=np.argsort(depths,kind='stable')
        sorted_z=depths[order]
        right=np.searchsorted(sorted_z,sorted_z+width,side='right')
        acc=np.r_[0.,np.cumsum(weights[order])]
        score=acc[right]-acc[:-1]
        i=int(np.argmax(score))
        # Prefer the measured peak rather than padding its far side. A
        # disjoint layer can be a foreground occluder or a background edge.
        chosen=np.zeros(n,bool)
        chosen[order[i:right[i]]]=True
        disjoint=(right<=i)|(np.arange(n)>=right[i])
        ratio=float(score[disjoint].max(initial=0.)/score[i])
    kept[v[chosen],u[chosen]]=True
    count=int(chosen.sum())
    report.update(selected_points=count,selected_fraction=count/n,competing_weight_ratio=ratio,
                  support_z_m=[float(depths[chosen].min()),float(depths[chosen].max())])
    if count<MIN_POINTS:
        return kept,report
    if count/n<.40 or ratio>.82:
        report["reason"]="ambiguous_depth_layers"
        return kept,report
    report.update(ready=True,reason=None)
    return kept,report


def confirm_pose(z,mask,K,transform,bounds,diameter,*,support=None):
    """Test the reported transform against *all* eligible samples.

    The bounds belong to the original mesh frame, not necessarily its centre.
    This is a consistency check, not an estimator or a pose substitution.
    """
    kept,info=select_depth(z,mask,K,diameter) if support is None else support
    info=info.copy()
    if not info["ready"]:return info
    T=np.asarray(transform,float)
    box=np.asarray(bounds,float)
    if (T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[-1],[0,0,0,1],atol=1e-6)
            or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=.002)
            or np.linalg.det(T[:3,:3])<.998 or box.shape!=(2,3) or not np.isfinite(box).all()
            or np.any(box[1]<box[0])):
        return dict(info,ready=False,reason="invalid_pose_geometry")
    cam=_points(np.asarray(z),np.asarray(K),np.nonzero(kept))
    local=(cam-T[:3,3])@T[:3,:3]
    outside=np.maximum(np.maximum(box[0]-local,local-box[1]),0.)
    gap=np.linalg.norm(outside,axis=1)
    # Coarse WAPR poses may still require a same-frame surface refinement.
    tol=max(info["margin_m"],min(.024,.09*diameter))
    hits=int(np.sum(gap<=tol))
    ratio=hits/len(cam)
    info.update(compatible_points=hits,compatible_fraction=ratio,all_valid_fraction=hits/info["valid_points"],
                box_tolerance_m=tol,median_outside_m=float(np.median(gap)),
                center_z_m=float((T[:3,:3]@box.mean(0)+T[:3,3])[2]))
    if hits<min(MIN_POINTS,len(cam)) or ratio<.5:
        info.update(ready=False,reason="pose_depth_conflict")
    return info


def estimate(engine,rgb,z,K,prepared,diameter,mask,bounds):
    """One WAPR invocation at most, no retries or implicit frame acquisition."""
    z=np.asarray(z)
    mask=np.asarray(mask,dtype=bool)
    selected,info=select_depth(z,mask,K,diameter)
    if not info["ready"]:return None,info
    # Retain the RGB outline in pixels with missing depth. Never fill holes
    # or let a rejected surface affect the depth seed.
    invalid=np.logical_or(~np.isfinite(z),z<=0)
    reject=mask & ~selected & ~invalid
    cleaned=z.copy()
    cleaned[reject|invalid]=0.
    shaped=mask & ~reject
    result=engine.estimate_one_category_one_instance(rgb,cleaned,K,prepared,diameter,mask=shaped)
    pose=np.asarray(result["pose_4x4"],float)
    info=confirm_pose(z,mask,K,pose,bounds,diameter,support=(selected,info))
    return result,info
