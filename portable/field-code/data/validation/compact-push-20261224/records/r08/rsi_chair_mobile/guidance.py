"""One-view navigation evidence. No motion, rollout, goals or ground truth here."""
import math
import numpy as np

def flat(angle):
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,-s],[s,c]])

def from_segment(samples):
    """A partially visible vertical surface can guide a new view, never a grip."""
    if samples is None or len(samples)<32:return None
    xyz=np.asarray(samples,float)
    lo,hi=np.quantile(xyz[:,2],[.12,.975])
    if hi-lo<.04:return None
    top=xyz[(xyz[:,2]>=hi-.14)&(xyz[:,2]<=hi+.025)]
    if len(top)<24:return None
    center=np.median(top,axis=0)
    active=top[np.linalg.norm(top[:,:2]-center[:2],axis=1)<.35]
    if len(active)<20:return None
    mid=np.median(active[:,:2],axis=0)
    offset=active[:,:2]-mid
    values,vec=np.linalg.eigh(offset.T @ offset)
    axis=vec[:,-1]
    edges=np.quantile(offset@axis,[.015,.985])
    width=float(np.ptp(edges))
    normal=vec[:,0].copy()
    if normal@mid<0:normal=-normal
    # A severely cropped/degenerated patch only gives a viewing direction.
    stable=width>.16 and values[-1]>5.*values[0] and normal[0]>.4
    return (mid+axis*np.mean(edges),normal if stable else mid/max(.05,np.linalg.norm(mid)),stable,width)

def assess_view(base,pose,region,samples,ray,correction,lengths,reason):
    yaw=math.atan2(base[1,0],base[0,0])
    basis=flat(yaw)
    radius=float(min(lengths))
    out=dict(registered=pose is not None,reason=None if pose is not None else reason,
             bearing_rad=None if ray is None else float(ray),guidance=None)
    if pose is not None:
        grip=(pose@np.r_[region['grip_point_object_m'],1])[:3]
        point=basis.T @ (grip[:2]-base[:2,3])
        normal=basis.T @ (pose[:2,:3] @ np.asarray(region['push_direction_object'],float))
        normal/=max(1.e-6,np.linalg.norm(normal))
        if normal@point<0:normal=-normal
        gap=radius*1.04
        source='registered_region'
        out.update(grasp_center_robot_m=np.r_[point,grip[2]-base[2,3]].tolist(),registered_pose=pose.tolist())
    else:
        if samples is None:return out
        xyz=np.asarray(samples,float)-base[:3,3]
        if correction is not None:xyz-=correction
        xyz[:,:2]=xyz[:,:2]@basis
        fit=from_segment(xyz)
        if fit is None:return out
        point,normal,stable,width=fit
        if not .08<point[0]<2.5:return out
        out.update(visible_width_m=width,normal_reliable=bool(stable))
        source='partial_depth_navigation_only'
        gap=radius*(1.16 if stable else 1.24)
    bearing=math.atan2(point[1],point[0])
    # Uncalibrated directions are useful but never presented as object poses.
    if correction is None:gap+=.055
    offset=point-gap*normal
    if not np.isfinite(offset).all():return out
    t=math.atan2(normal[1],normal[0])
    hint=offset*min(1.,.56/max(1.e-9,np.linalg.norm(offset)))
    if pose is None:t=.6*t+.4*bearing
    out['bearing_rad']=float(bearing)
    out['guidance']=dict(source=source,xy_m=hint.round(5).tolist(),yaw_rad=round(float(np.clip(t,-.62,.62)),5),
        range_m=round(float(point@normal),4),side_m=round(float(point@np.r_[-normal[1],normal[0]]),4),
        reach_scale_m=round(radius,4),target_distance_m=round(gap,4))
    return out
