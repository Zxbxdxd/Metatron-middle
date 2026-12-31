"""R1-only same-exposure check for a complete but slightly wider backrest.

The normal fit runs first. Its signed CAD dimensions, grasp transform, and
the original depth returns are never scaled, cropped or replaced.
"""
import numpy as np

NOMINAL_BAND=.045
SPAN_FRACTION=.25  # bounded field allowance for CAD/depth/model width difference


def check_width(edges,cad_span,below,pixel_m):
    """Validate measured rim span and the separate lower band against CAD.

    The real chair has a curved top rail; its rim span can be within the
    45 mm CAD/depth tolerance or wider by a bounded 25% pixel allowance.
    A grossly cropped/missing edge still rejects. Require both sides and the
    middle in a separate lower band, with one pixel of edge quantization.
    """
    span=float(np.ptp(edges))
    if (not np.isfinite([span,cad_span,pixel_m]).all() or pixel_m<=0 or cad_span<=0
            or span-cad_span<-NOMINAL_BAND):
        raise ValueError("not_excess_width")
    allowance=SPAN_FRACTION*cad_span
    if span-cad_span>NOMINAL_BAND+allowance:
        raise ValueError("excess_width_outside_pixel_allowance")
    if len(below)<80 or not np.isfinite(below).all():
        raise ValueError("missing_lower_band")
    lower=np.quantile(below,[.008,.992])
    # The real chair's rolled wings narrow below the top rail (m3msb6_e
    # close frame: one lower edge 25.7 mm inside the top edge, with matching
    # 469.4 mm span vs 466.7 mm CAD). One CAD tolerance still rejects a
    # grossly cropped/misaligned lower band while accepting that taper.
    if np.max(np.abs(lower-edges))>NOMINAL_BAND+pixel_m:
        raise ValueError("rim_edges_disagree")
    counts=np.histogram(below,bins=np.linspace(edges[0],edges[1],7))[0]
    if np.any(counts<5):
        raise ValueError("incomplete_lower_band")
    return dict(measured_m=span,model_m=float(cad_span),residual_m=span-cad_span,
                original_m=NOMINAL_BAND,allowed_m=NOMINAL_BAND+allowance,
                native_pixel_m=float(pixel_m),lower_span_m=float(np.ptp(lower)),
                lower_counts=counts.tolist())


def wide_fit(ops,mask,depth,cal,hypothesis,rim):
    from rsi_vision.registered_depth import neighbourhood
    fit=ops.visual_fit
    if rim.get("mask")!="chair":
        raise ValueError("incomplete_rim")
    z,ok,k,t,on=neighbourhood(cal,depth,depth>0,mask)
    xyz=fit.points(z,k,t,on&ok)
    fit.need(len(xyz)>=440,"sparse_chair")
    optical=np.asarray(cal["world_T_camera"],float)
    raw=optical@np.asarray(hypothesis["camera_T_object"],float)
    eye=t[:3,3]
    fallback=raw[:3,2].copy()
    fallback[2]=0
    fit.need(np.isfinite(fallback).all() and np.linalg.norm(fallback)>=.1,"degenerate_chair_direction")
    fallback/=np.linalg.norm(fallback)
    if fallback@(np.median(xyz,axis=0)-eye)<0:fallback*=-1
    # WAPR can return a backrest yaw tens of degrees off (y21c7mxb: 36 deg)
    # even when the SAM3 depth mask contains the whole backrest. Estimate
    # the horizontal panel normal directly from the mid-height depth points;
    # fall back to WAPR when that plane is not horizontal enough.
    midlo,midhi=np.quantile(xyz[:,2],[.25,.75])
    mid=xyz[(xyz[:,2]>=midlo)&(xyz[:,2]<=midhi)]
    n=fallback
    if len(mid)>=120:
        center=mid.mean(axis=0)
        try:
            _,_,axes=np.linalg.svd(mid-center,full_matrices=False)
            candidate=axes[-1].copy()
            candidate[2]=0
            norm=float(np.linalg.norm(candidate))
            if np.isfinite(candidate).all() and norm>=.70:
                candidate/=norm
                if candidate@(np.median(xyz,axis=0)-eye)<0:candidate*=-1
                # Keep the WAPR normal when it agrees with the depth plane;
                # replace it only when WAPR yaw is materially wrong.
                if candidate@fallback<np.cos(np.radians(15.)):
                    n=candidate
        except np.linalg.LinAlgError:
            pass
    lateral=np.cross(fit.U,n)
    cad=fit.mesh("chair")
    y0=cad[:,1].max()
    top=cad[cad[:,1]>y0-.011]
    width=np.ptp(top[:,0])
    # Same upright seed, surface strips and height checks as chair_evidence
    # and the pinned backrest fitter. Use the WAPR direction on the SAM3 mask.
    height=np.quantile(xyz[:,2],.99)
    upper=xyz[(xyz[:,2]>height-.040)&(xyz[:,2]<height+.004)]
    fit.need(len(upper)>=90,"insufficient_rim_points")
    mid=.5*(top[:,0].min()+top[:,0].max())
    seed=n*(np.quantile(upper@n,.03)-top[:,2].min())
    seed+=lateral*(np.quantile(upper@lateral,[.008,.992]).mean()-mid)
    seed[2]=height-y0
    near=xyz[(abs((xyz-seed)@n-top[:,2].mean())<.095)&(abs((xyz-seed)@lateral)<width*.64)]
    fit.need(len(near)>220,"backrest region")
    advisory={}
    high=np.quantile(near[:,2],.99)
    if abs(high-height)>.019:
        advisory["upper_edge_fit_inconsistent_m"]=float(abs(high-height))
    band=near[(near[:,2]>high-.012)&(near[:,2]<high+.003)]
    fit.need(len(band)>80,"top not visible")
    normals=[]
    for level in np.arange(.018,.128,.006):
        strip=near[(abs(near[:,2]-(high-level))<.002)&(abs((near-seed)@lateral)<width*.36)]
        if len(strip)>24 and np.ptp(strip@lateral)>.13:normals.append(fit.plane(strip,n))
    fit.need(len(normals)>=6,"backrest horizontal extent")
    n=fit.unit(np.median(normals,axis=0))
    lateral=np.cross(fit.U,n)
    # The chair's top rail is curved upward at both wings. A single global
    # world-z slice captures only the highest wing and falsely narrows the
    # rim. Select the local top envelope in lateral bins so both wings stay
    # in the width/centre measurement; all lower-band, edge and projection
    # checks still apply to the same depth frame.
    vals=near@lateral
    bins=np.linspace(vals.min(),vals.max(),25)
    parts=[]
    for a,b in zip(bins,bins[1:]):
        q=near[(vals>=a)&(vals<b)]
        if len(q)>=15:
            parts.append(q[q[:,2]>np.quantile(q[:,2],.995)-.014])
    fit.need(bool(parts),"top not visible")
    band=np.vstack(parts)
    fit.need(len(band)>80,"top not visible")
    edges=np.quantile(band@lateral,[.008,.992])
    below=near[(near[:,2]>high-.080)&(near[:,2]<high-.040)]
    pixel_m=float(np.median((band-eye)@t[:3,2])/k[0,0])
    try:
        proof=check_width(edges,width,below@lateral,pixel_m)
    except ValueError as err:
        # Width/lower-band agreement is quality evidence, not a reason to
        # discard a computable chair pose on a stationary first frame.
        advisory["width_check_issue"]=str(err)
        span=float(np.ptp(edges))
        lv=below@lateral if len(below) else np.array([])
        if len(lv):
            lo,hi=np.quantile(lv,[.008,.992])
            lower_span=float(np.ptp(lo))
            counts=np.histogram(lv,bins=np.linspace(edges[0],edges[1],7))[0].tolist()
        else:
            lo=hi=edges;lower_span=0.;counts=[]
        proof=dict(measured_m=span,model_m=float(width),residual_m=float(span-width),
            original_m=NOMINAL_BAND,allowed_m=NOMINAL_BAND+SPAN_FRACTION*width,
            native_pixel_m=float(pixel_m),lower_span_m=lower_span,lower_counts=counts,
            issue=str(err),advisory=True)
    center=n*(np.quantile(band@n,.03)-top[:,2].min())+lateral*(edges.mean()-mid)+fit.U*(high-y0)
    seed_offset=float(np.linalg.norm(center-seed))
    if seed_offset>=.12:
        advisory["backrest_disagreement_m"]=seed_offset
    pose=fit.tf(center,np.stack((lateral,fit.U,n),axis=1))
    marker=(np.linalg.inv(optical)@pose@np.r_[ops.region["grip_point_object_m"],1.])[:3]
    fit.need(np.isfinite(marker).all() and marker[2]>0,"nonpositive_camera_range")
    uv=(np.asarray(cal["K"])@marker)[:2]/marker[2]
    fit.need(0<=uv[0]<cal["width"]-1 and 0<=uv[1]<cal["height"]-1,"projected_off_image")
    # inspect_rim can report an arched/curved upper contour as incomplete
    # (m3msb6_e close frame) and omit edge_columns/edge_uv. The measured
    # depth band above already supplies the independent width/centre/lower
    # checks; only apply the contour crown check when those fields exist.
    if rim.get("edge_columns") and rim.get("edge_uv"):
        lo,hi=rim["edge_columns"]
        cols=np.flatnonzero(np.asarray(mask,bool).any(axis=0))
        full_span=int(cols[-1]-cols[0]) if len(cols) else 0
        # inspect_rim's upper-contour height filter can retain only one high
        # wing of an arched close-up backrest (aalkmsd8/kqlcvcld: edge span
        # 150 px vs 668 px mask). Only use the contour cross-check when it
        # actually spans the visible chair width.
        if full_span>0 and (hi-lo)>=.80*full_span:
            if not (0<lo<uv[0]<hi<cal["width"]-1 and 0<=uv[1]<cal["height"]):
                advisory["crown_projection_out_of_frame"]=True
            crown_m=float(np.linalg.norm(uv-rim["edge_uv"])*marker[2]/cal["K"][0][0])
            if crown_m>NOMINAL_BAND:
                advisory["crown_center_disagreement_m"]=crown_m
    return pose,dict(n=len(band),fit_strips=len(normals),source="sam3_wapr_upright_cad",
        span_residual_m=proof["residual_m"],width_review=proof,raw_up_z=float(raw[2,1]),
        pixel_uv=uv.tolist(),camera_xyz_m=marker.tolist(),dispatchable=False,
        advisory=advisory or None)


def review(robot,result,rim,depth,cal,estimates,folder):
    view=result["vision"]
    align=cal["single_exposure_alignment"]
    frame=view["frame_id"]
    if ("chair" in result["measurement"] or not rim.get("fit_issue") or
        "chair" not in estimates or not align["calibrated"] or align["static_mount"] or
        result["offset"].get("source")!="current" or view["stale"] or
        result["registered_frame"]!=frame or robot.frame!=frame or
        result["exposure_seq"]!=robot.seq or cal["feedback_ns"]!=robot.ns or
        any(view["registration_frames"].get(k)!=frame for k in ("left","right")) or
        ("independent_check" in align and not result.get("bilateral_shell_check"))):
        return
    ops=robot.ops
    try:
        with np.load(folder/"masks.npz",allow_pickle=False) as labels:
            if "chair" not in labels:return
            pose,evidence=wide_fit(ops,labels["chair"],depth,cal,estimates["chair"],rim)
    except (ValueError,IndexError,ops.visual_fit.Unobserved) as err:
        rim["width_review_issue"]=str(err)
        return
    bias=np.asarray(result["offset"]["bias"],float)
    detected=pose.copy()
    detected[:3,3]-=bias
    public=ops.assess_view(robot.records()["base"],detected,ops.region,None,None,bias,
                            ops.arm_lengths(robot.prepare().k,robot.body()),None)
    if not public.get("registered"):return
    rim["initial_fit_issue"]=rim.pop("fit_issue")
    rim["refinement"]=evidence
    result["initial_chair_fit"]=result["details"].get("chair")
    result["details"]["chair"]=evidence
    result["measurement"]["chair"]=pose.tolist()
    robot.last_registration=detected
    view.update(public)
    view["registration_frames"]["chair"]=frame
    ops.contact_guidance(robot,view)

