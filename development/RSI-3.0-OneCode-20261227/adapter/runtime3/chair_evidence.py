"""Compare the visible top contour and the CAD projection. This module issues no action poses."""
from __future__ import annotations
import numpy as np


def inspect_rim(labels, depth, intrinsics, estimates, target):
    """One SAM3 mask. Report individual measured returns, no filling or frame fusion."""
    result = dict(registered=False, dispatchable=False, coordinate_frame="upright_rgb_optical",
                  convention="u_right_v_down_origin_top_left")
    key="backrest" if "backrest" in labels else "chair"
    result["mask"]=key
    if key not in labels:
        return dict(result,issue="chair_mask_missing")
    mask = np.asarray(labels[key],bool)
    if mask.shape!=depth.shape:
        return dict(result,issue="mask_size_mismatch")
    cols = np.flatnonzero(mask.any(axis=0))
    if not len(cols) or cols[0]==0 or cols[-1]==mask.shape[1]-1:
        return dict(result,issue="partial_or_empty_chair")
    # The whole-chair silhouette includes casters and arms. Keep columns that
    # reach its upper part. This is solely a visible-edge diagnostic.
    row = mask.argmax(axis=0)
    if key=="chair":
        top = int(row[cols].min())
        cols=cols[row[cols] <= top + .15*(np.flatnonzero(mask.any(axis=1))[-1]-top)]
    if len(cols)<40 or len(cols)<.90*(cols[-1]-cols[0]) or row[cols].min()==0:
        return dict(result,issue="incomplete_upper_contour")
    u = int((cols[0]+cols[-1])//2)
    if u not in cols:
        return dict(result,issue="occluded_center")
    v = int(row[u])
    K = np.asarray(intrinsics,dtype=float)
    result.update(edge_uv=[u,v],edge_columns=[int(cols[0]),int(cols[-1])],
                  contour=[[int(x),int(row[x])] for x in cols[::3]])
    samples=[]
    # A visible edge is a depth discontinuity. Prefer an actual return on the
    # specified pixel, otherwise state explicitly where a nearby sample lies.
    for x in range(max(0,u-4),min(u+5,mask.shape[1])):
        for y in range(v,min(v+10,mask.shape[0])):
            z=float(depth[y,x])
            if mask[y,x] and z>0 and np.isfinite(z):
                samples.append(((x-u)**2+(y-v)**2,x,y,z))
    if samples:
        _,x,y,z=min(samples)
        result.update(depth_pixel=[x,y],optical_z_m=z,
                      optical_xyz_m=(z*np.linalg.solve(K,[x,y,1])).tolist(),
                      local_sample_count=len(samples),
                      local_z_extent_m=[min(s[-1] for s in samples),max(s[-1] for s in samples)])
    if "chair" not in estimates:
        return dict(result,issue="wapr_no_chair")
    pose=np.asarray(estimates["chair"]["camera_T_object"],float)
    point=(pose@np.r_[target,1])[:3]
    if not np.isfinite(point).all() or point[2]<=0:
        return dict(result,issue="invalid_wapr_projection")
    uv=(K@point)[:2]/point[2]
    delta=float(np.linalg.norm(uv-[u,v]))
    result.update(cad_projected_uv=uv.tolist(),offset_pixels=delta)
    # Reject a vertically inverted 'backrest top' when the CAD point is
    # visibly in the lower half of the mask. Never promote a contour to FK.
    bottom=int(np.flatnonzero(mask.any(axis=1))[-1])
    if uv[1]>v+.5*(bottom-v):
        result["issue"]="cad_grip_projects_below_backrest_top"
    return result


def upright_fit(labels,depth,cal,estimates,ops):
    """Refine an inverted WAPR chair seed with the visible crown from this same depth.

    The original backrest fitter still tests the 12 mm band, width, visibility,
    horizontal strip count and CAD consistency. Never infer a hand landmark.
    """
    from rsi_vision.registered_depth import neighbourhood
    if "chair" not in labels or "chair" not in estimates:
        raise ValueError("sam3_wapr_pair_required")
    z,ok,k,t,mask=neighbourhood(cal,depth,depth>0,labels["chair"])
    fit=ops.visual_fit
    xyz=fit.points(z,k,t,mask&ok)
    if len(xyz)<440:
        raise ValueError("sparse_chair")
    raw=np.asarray(estimates["chair"]["camera_T_object"],float)
    world=np.asarray(cal["world_T_camera"],float)@raw
    eye=t[:3,3]
    # Keep the measured WAPR transverse orientation. The up axis comes
    # from the supplied optical registration, never a recorded pose.
    n=world[:3,2].copy()
    n[2]=0
    if not np.isfinite(n).all() or np.linalg.norm(n)<.1:
        raise ValueError("degenerate_chair_direction")
    n/=np.linalg.norm(n)
    if n@(np.median(xyz,axis=0)-eye)<0:n*=-1
    lateral=np.cross(fit.U,n)
    cad=fit.mesh("chair")
    rim=cad[cad[:,1]>cad[:,1].max()-.011]
    height=np.quantile(xyz[:,2],.99)
    upper=xyz[(xyz[:,2]>height-.040)&(xyz[:,2]<height+.004)]
    if len(upper)<90:
        raise ValueError("insufficient_rim_points")
    bounds=np.quantile(upper@lateral,[.008,.992])
    center=n*(np.quantile(upper@n,.03)-rim[:,2].min())
    center+=lateral*(bounds.mean()-(rim[:,0].min()+rim[:,0].max())*.5)
    center[2]=height-cad[:,1].max()
    seed=fit.tf(center,np.stack((lateral,fit.U,n),axis=1))
    pose,meta=fit.backrest(xyz,seed,eye)
    residual=abs(np.ptp(meta["edges"])-np.ptp(rim[:,0]))
    if residual>.045 or meta["fit_strips"]<6 or abs(meta["z"]-height)>.019:
        raise ValueError("upper_edge_fit_inconsistent")
    marker=(np.linalg.inv(cal["world_T_camera"])@pose@np.r_[ops.region["grip_point_object_m"],1.])[:3]
    if not np.isfinite(marker).all() or marker[2]<=0:
        raise ValueError("nonpositive_camera_range")
    uv=(np.asarray(cal["K"])@marker)[:2]/marker[2]
    if not (0<=uv[0]<cal["width"] and 0<=uv[1]<cal["height"]):
        raise ValueError("projected_off_image")
    return pose,dict(n=int(meta["n"]),fit_strips=int(meta["fit_strips"]),
                     span_residual_m=float(residual),source="sam3_wapr_upright_cad",
                     raw_up_z=float(world[2,1]),pixel_uv=uv.tolist(),camera_xyz_m=marker.tolist(),
                     dispatchable=False)


def refine_observation(robot,result,rim,depth,cal,estimates,folder):
    """Only replace a failed *object* fit. Hand, registration and alignment checks still apply."""
    if "chair" in result["measurement"]:
        return
    ops=robot.ops
    try:
        with np.load(folder/"masks.npz",allow_pickle=False) as labels:
            pose,evidence=upright_fit(labels,depth,cal,estimates,ops)
    except (ValueError,IndexError,ops.visual_fit.Unobserved) as err:
        rim["fit_issue"]=str(err)
        return
    rim["refinement"]=evidence
    # A partial observation remains display-only until both housings have
    # actual depth returns and the same-exposure optical alignment is current.
    view=result["vision"]
    if not all(view["registration_frames"].get(k)==view["frame_id"] for k in ("left","right")):
        return
    offset=result["offset"]
    if offset.get("source")!="current" or not cal["single_exposure_alignment"]["calibrated"]:
        return
    bias=np.asarray(offset["bias"],float)
    detected=pose.copy()
    detected[:3,3]-=bias
    public=ops.assess_view(robot.records()["base"],detected,ops.region,None,None,bias,
                           ops.arm_lengths(robot.prepare().k,robot.body()),None)
    if not public.get("registered"):return
    result["initial_chair_fit"]=result["details"].get("chair")
    result["details"]["chair"]=evidence
    result["measurement"]["chair"]=pose.tolist()
    robot.last_registration=detected
    view.update(public)
    view["registration_frames"]["chair"]=view["frame_id"]
    ops.contact_guidance(robot,view)

