"""Single-frame optical correction for raised hands. No command or capture interface.

The nominal pitch can place the wrist rays on the forearms. Resolve pitch and
roll from a broad measured floor, then yaw and translation from the two rigid
WRISTS. Leave the palm housings, object and contact points out of this fit.
The original measured Revo2 landmarks and SAM3/WAPR fit still have to agree.
"""
from copy import deepcopy
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def floor_normal(cloud):
    # A broad horizontal support near ground height, not a table, wall,
    # desired chair pose or the robot reference. Fit and validate disjoint rays.
    points=cloud[::8]
    valid=cloud[4::8]
    require(len(valid)>=100,"no_floor_returns")
    rng=np.random.default_rng(9)
    a,b,c=points[rng.integers(len(points),size=(3,160))]
    n=np.cross(b-a,c-a)
    n*=np.sign(n[:,2:])
    n/=np.maximum(1.e-9,np.linalg.norm(n,axis=1,keepdims=True))
    offset=np.einsum("ij,ij->i",a,n)
    keep=(n[:,2]>np.cos(np.deg2rad(25))) & (abs(offset)<.20)
    require(keep.any(),"no_ground_plane")
    n,offset=n[keep],offset[keep]
    i=np.argmax((abs(points@n.T-offset)<.015).sum(axis=0))
    n,d=n[i],offset[i]
    for width in (.030,.016,.010):
        chosen=points[abs(points@n-d)<width]
        require(len(chosen)>=50,"ground_patch_too_small")
        n=np.linalg.svd(chosen-chosen.mean(0),full_matrices=False)[2][-1]
        n*=np.sign(n[2])
        d=np.median(chosen@n)
    residual=abs(valid@n-d)
    held=valid[residual<.010]
    require(n[2]>np.cos(np.deg2rad(25)) and abs(d)<.20 and len(held)>=50
            and len(held)>=.15*len(valid),"ground_not_supported")
    span=np.linalg.svd(held[:,:2]-held[:,:2].mean(0),compute_uv=False)/np.sqrt(len(held))
    require(span[-1]>.15,"ground_not_broad")
    cross=np.cross(n,[0.,0.,1.])
    angle=np.linalg.norm(cross)
    correction=Rotation.from_rotvec(cross*(np.arctan2(angle,n[2])/max(angle,1.e-12)))
    return correction.as_matrix(),dict(horizontal_support=len(held),floor_offset_m=float(d),
        tilt_deg=float(correction.magnitude()*180/np.pi),floor_sigma_m=span.tolist())


def rigid_wrists(robot):
    from rsi_sim2real.alignment import wrist_surfaces
    import mujoco as mj
    groups={"left":[],"right":[]}
    seen=set()
    for g,surface in wrist_surfaces(robot.m):
        body=int(robot.m.geom_bodyid[g])
        name=robot.m.body(body).name.split("/")[-1]
        side=name.split("_")[0]
        if side not in groups or not name.startswith(side+"_wrist_"):
            continue
        # Some models use the very same surface for visual and collision.
        key=(body,int(robot.m.geom_dataid[g]))
        if key in seen:continue
        seen.add(key)
        R=np.empty(9)
        mj.mju_quat2Mat(R,robot.m.geom_quat[g])
        local=surface@R.reshape(3,3).T+robot.m.geom_pos[g]
        groups[side].append(local@robot.d.xmat[body].reshape(3,3).T+robot.d.xpos[body])
    require(all(groups.values()),"wrist_mesh_missing")
    return {k:np.concatenate(v) for k,v in groups.items()}


def _solve(cloud,eye,wrists,split):
    tree=cKDTree(np.concatenate(list(wrists.values())))
    near=cloud[tree.query(cloud,distance_upper_bound=.058)[0]<.058]-eye
    train=near[split::5]
    held=near[2+split::5]
    require(len(held)>=55,"no_bilateral_wrist_depth")
    # 4-DOF robust ICP. No change to the independently measured vertical.
    x=np.zeros(4)
    for step in range(200):
        radius=max(.008,.034*.96**step)
        placed=train@Rotation.from_euler("z",x[0]).as_matrix().T+eye+x[1:]
        distance,idx=tree.query(placed,distance_upper_bound=radius)
        keep=distance<radius
        require(keep.sum()>=55,"unmatched_wrists")
        weight=1-(distance[keep]/radius)**2
        points=placed[keep]
        jac=np.empty((len(points),3,4))
        jac[:,:,1:]=np.eye(3)
        jac[:,:,0]=np.cross([0.,0.,1.],points-eye-x[1:])
        delta,_,rank,_=np.linalg.lstsq((jac*weight[:,None,None]).reshape(-1,4),
            ((tree.data[idx[keep]]-points)*weight[:,None]).ravel(),rcond=None)
        require(rank==4 and np.isfinite(delta).all(),"ambiguous_wrist_transform")
        x+=1.65*delta
        if radius==.008 and (np.linalg.norm(delta)<.00001 or
                (step==99 and abs(x[0])<.079 and np.linalg.norm(delta)<.0001)):break
    require(np.isfinite(x).all() and np.linalg.norm(x[1:])<.058 and
            np.linalg.norm(delta)<.0001,"unresolved_wrist_alignment")
    yaw=Rotation.from_euler("z",x[0]).as_matrix()
    test=held@yaw.T+eye+x[1:]
    votes={}
    for side,surface in wrists.items():
        dist=cKDTree(surface).query(test,distance_upper_bound=.009)[0]
        accepted=dist<.009
        score=float(((1.-(dist[accepted]/.009)**2)**2).sum())
        require(accepted.sum()>=55 and score>=28.,"missing_wrist_support_"+side)
        votes[side]=dict(n=int(accepted.sum()),score=score,
                         median_mm=float(np.median(dist[accepted])*1000))
    return yaw,x[1:],dict(shell_samples=len(held),shell_agreement=sum(v["score"] for v in votes.values()),
                          held_out= votes,fit_iterations=step+1)


def align_wrists(cloud,eye,wrists,*,coarse_unused=False):
    yaw,shift,proof=_solve(cloud,eye,wrists,0)
    angle=abs(Rotation.from_matrix(yaw).as_rotvec()[2])
    if angle<.079:return yaw,shift,proof
    # The coarse heading search returns zero at its grid edge. Only in
    # that case can the fine solver consume the two stages' combined span.
    # No averaging: require a disjoint fit and bilateral held-out support.
    require(coarse_unused and angle<2*.079,"unresolved_wrist_alignment")
    other,t,check=_solve(cloud,eye,wrists,1)
    require(abs(Rotation.from_matrix(other).as_rotvec()[2])<2*.079,"wrist_confirmation_range")
    # Bound disagreement over the full 1.4 m shell search volume.
    discrepancy=np.linalg.norm(t-shift)+1.4*np.linalg.norm(other-yaw,ord=2)
    require(discrepancy<=.009,"wrist_confirmation_disagrees")
    proof["independent_check"]=dict(**check,max_difference_mm=float(discrepancy*1000),
                                    primary_yaw_rad=float(np.arctan2(yaw[1,0],yaw[0,0])),
                                    check_yaw_rad=float(np.arctan2(other[1,0],other[0,0])))
    return yaw,shift,proof


def raised_camera(robot,depth,cal):
    from rsi_vision.registered_depth import neighbourhood
    fit=robot.ops.visual_fit
    original=cal["single_exposure_alignment"]
    if original["calibrated"] or original["static_mount"]:return cal
    z,ok,K,T=neighbourhood(cal,depth,depth>0)
    ground=fit.points(z,K,T,ok&(z>.75)&(z<3.5))
    level,stats=floor_normal(ground[ground[:,2]<.75])
    optical=np.array(cal["world_T_camera"])
    eye=optical[:3,3]
    near=fit.points(z,K,T,ok&(z<.85)&(z>.24))
    yaw,shift,proof=align_wrists((near-eye)@level.T+eye,eye,rigid_wrists(robot),
        coarse_unused=original.get("rotation_deg")==[0.,0.,0.])
    fix=np.eye(4)
    fix[:3,:3]=yaw@level
    fix[:3,3]=eye+shift-fix[:3,:3]@eye
    result=deepcopy(cal)
    for item in (result,result["depth_source"]):
        item["world_T_camera"]=(fix@item["world_T_camera"]).tolist()
    # Check relative lens poses on the actual native grid after applying the
    # common transform. Missing samples stay missing.
    neighbourhood(result,depth,depth>0)
    nominal=np.array(original["nominal_world_T_camera"])
    total=Rotation.from_matrix((fix@optical)[:3,:3]@nominal[:3,:3].T)
    result["single_exposure_alignment"]=dict(**stats,**proof,method="raised-floor-wrists/1",
        nominal_world_T_camera=nominal.tolist(),rotation_deg=total.as_rotvec(degrees=True).tolist(),
        translation_m=shift.tolist(),initial=original,calibrated=True,static_mount=False)
    return result

