"""Measured Revo2 housing points for a single raised-hands RGB-D observation.

The fixed landmarks can fall on holes in the left depth grid. Obtain query
rays on the *visible CAD surface* of this same rigid housing. FK only selects
rays and bounds the error. No synthetic depth or projection counts as a hit.
"""
import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter

SIDES=("left","right")


def shell(robot,side):
    import mujoco as mj
    m,d=robot.m,robot.d
    body=robot.palms[side]
    if m.body(body).name!=f"robot_1/revo2_{side}/{side}_hand_base_link":
        raise ValueError("unbound_hand_base")
    meshes=[]
    for g in np.flatnonzero((m.geom_bodyid==body)&(m.geom_group==2)):
        mesh=int(m.geom_dataid[g])
        if mesh<0 or m.geom_type[g]!=mj.mjtGeom.mjGEOM_MESH:raise ValueError("missing_hand_surface")
        a=m.mesh_vertadr[mesh]
        v=m.mesh_vert[a:a+m.mesh_vertnum[mesh]].astype(float)
        a=m.mesh_faceadr[mesh]
        f=m.mesh_face[a:a+m.mesh_facenum[mesh]]
        R=np.empty(9)
        mj.mju_quat2Mat(R,m.geom_quat[g])
        world=(v@R.reshape(3,3).T+m.geom_pos[g])@d.xmat[body].reshape(3,3).T+d.xpos[body]
        meshes.append(world[f])
    if not meshes:raise ValueError("missing_hand_surface")
    return np.concatenate(meshes)


def visible_surface(triangles,K,T,shape):
    """Rasterize the nearest shell triangle per native left pixel."""
    cam=(triangles-T[:3,3])@T[:3,:3]
    if not np.isfinite(cam).all() or cam[:,:,2].min()<=.045:raise ValueError("invalid_shell_range")
    uvz=cam@K.T
    uv=uvz[:,:,:2]/uvz[:,:,2:]
    a,b,c=uv.transpose(1,0,2)
    e,f=b-a,c-a
    det=e[:,0]*f[:,1]-e[:,1]*f[:,0]
    x,y=np.maximum(0,np.ceil(uv.min(1)).astype(int)).T
    u,v=np.minimum([shape[1]-1,shape[0]-1],np.floor(uv.max(1)).astype(int)).T
    width=np.maximum(0,u-x+1)
    counts=np.where(abs(det)>1.e-8,width*np.maximum(0,v-y+1),0)
    if counts.sum()>4_000_000:raise ValueError("invalid_surface_projection")
    i=np.repeat(np.arange(len(cam)),counts)
    j=np.arange(len(i))-(np.cumsum(counts)-counts)[i]
    cx=x[i]+j%width[i]
    cy=y[i]+j//width[i]
    dx,dy=cx-a[i,0],cy-a[i,1]
    r=(dx*f[i,1]-dy*f[i,0])/det[i]
    s=(dy*e[i,0]-dx*e[i,1])/det[i]
    good=(r>=0)&(s>=0)&(r+s<=1)
    r,s,i=r[good],s[good],i[good]
    depth=1./((1-r-s)/cam[i,0,2]+r/cam[i,1,2]+s/cam[i,2,2])
    image=np.full(shape,np.inf)
    np.minimum.at(image,(cy[good],cx[good]),depth)
    return image


def measured_landmark(fit,side,palm,expected,z,valid,K,T):
    # Require an actual bright shell return at the selected ray. Avoid the
    # silhouette, discontinuities, the rear mounting face and finger links.
    interior=minimum_filter(np.isfinite(expected),5,mode="constant")
    y,x=np.nonzero(interior & valid & (abs(expected-z)<.015))
    width=maximum_filter(expected,5)[y,x]-minimum_filter(expected,5)[y,x]
    keep=(width<.018)&(x%2==0)&(y%2==0)
    y,x=y[keep],x[keep]
    rays=np.column_stack((x,y,np.ones(len(x))))@np.linalg.inv(K).T
    queries=(rays*expected[y,x,None])@T[:3,:3].T+T[:3,3]
    local=(queries-palm[:3,3])@palm[:3,:3]
    keep=(local[:,2]>.002)&(local[:,1]*(-1 if side=="left" else 1)>0)
    hits=[]
    for q,point in zip(queries[keep],local[keep]):
        try:measured,info=fit.landmark(z,K,T,valid,q)
        except fit.Unobserved:continue
        error=measured-q
        # Grazing-angle plane fits on the visible housing can accumulate
        # ~15-20 mm along the shell while still agreeing between two
        # disjoint patches; keep the independent witness check below.
        if not np.isfinite(error).all() or np.linalg.norm(error)>.020:continue
        hits.append((measured,error,dict(info,point=point.tolist(),encoder=q.tolist())))
    # Two disjoint discs of radius sqrt(18) on the native grid must
    # independently pass the original plane fitter and agree on the offset.
    hits.sort(key=lambda hit:-hit[2]["n"])
    for j,(m,bias,info) in enumerate(hits):
        for _,second,witness in hits[j+1:]:
            uv=np.subtract(info["native_pixel"],witness["native_pixel"])
            if uv@uv<=72 or np.linalg.norm(bias-second)>.009:continue
            return fit.tf(m,palm[:3,:3]),dict(info,source="same_frame_housing/1",
                    witness=witness,witness_delta_mm=float(1000*np.linalg.norm(bias-second)))
    return None


def complete(robot,result,cal,depth,rgb):
    """Supply only missing landmarks. The same chair fitter owns the chair."""
    view=result["vision"]
    frame=view["frame_id"]
    ids=view["registration_frames"]
    align=cal["single_exposure_alignment"]
    crosscheck="independent_check" in align
    if ((not crosscheck and all(side in ids for side in SIDES)) or not align["calibrated"] or align["static_mount"] or
        robot.cfg.get("field_hand_mount",{}).get("id")!="revo2-site-20261225"):
        return
    if (robot.frame!=frame or result["registered_frame"]!=frame or result["exposure_seq"]!=robot.seq
            or cal["feedback_ns"]!=robot.ns or any(v!=frame for v in ids.values()) or view["stale"]):
        raise ValueError("mixed_frame_housing")
    from rsi_vision.registered_depth import neighbourhood
    white=(rgb.min(axis=2)>60)&(np.ptp(rgb,axis=2)<65)
    z,ok,K,T,light=neighbourhood(cal,depth,depth>0,white)
    rec=robot.records()
    ops=robot.ops
    for side in SIDES:
        if side in ids and not crosscheck:continue
        surface=visible_surface(shell(robot,side),K,T,z.shape)
        found=measured_landmark(ops.visual_fit,side,rec["palms"][side],surface,z,ok&light,K,T)
        if found is None:continue
        m,details=found
        if side in ids:
            old=np.array(result["measurement"][side])[:3,3]-result["details"][side]["encoder"]
            diff=np.linalg.norm(old-(m[:3,3]-details["encoder"]))
            if diff<=.009:
                result["details"][side]["surface_check"]=dict(**details,difference_mm=float(1000*diff))
            continue
        details["fixed_landmark"]=result["details"].get(side)
        result["details"][side]=details
        result["measurement"][side]=m.tolist()
        ids[side]=frame
    if crosscheck:
        result["bilateral_shell_check"]=all(
            side in ids and ("surface_check" in result["details"][side] or
                              "witness" in result["details"][side]) for side in SIDES)
    if result["offset"].get("source")=="current" and all(side in ids for side in SIDES):return
    if not all(side in ids for side in SIDES):return
    pairs=[(np.array(result["measurement"][s])[:3,3],np.array(result["details"][s]["encoder"])) for s in SIDES]
    if not all(np.linalg.norm(a-b)<=.020 for a,b in pairs):raise ValueError("unverified_hand_housing")
    offset=ops.relocalize({},pairs,calibration=None)
    if offset["source"]!="current":return
    result["offset"]=offset
    view["calibration"]="current"
    if ids.get("chair")!=frame:return
    corrected=np.array(result["measurement"]["chair"])
    corrected[:3,3]-=offset["bias"]
    public=ops.assess_view(rec["base"],corrected,ops.region,None,None,offset["bias"],
                           ops.arm_lengths(robot.prepare().k,robot.body()),None)
    if public.get("registered"):
        robot.last_registration=corrected
        view.update(public)
        ops.contact_guidance(robot,view)

