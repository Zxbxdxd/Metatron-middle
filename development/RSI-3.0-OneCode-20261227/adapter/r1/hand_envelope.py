"""Resolve conservative empty-hand sphere alerts against this hand's measured shape.

No sensor samples are removed. Each closed local box encloses every vertex
(and thus the entire convex hull) of a visual or collision mesh. Evaluate all
nearby observations, accounting for the intervening translation and rotation.
"""
import numpy as np
from scipy.spatial.transform import Rotation
import mesh_interval


def yaw_clearance(robot, side):
    """Arc bound for a fixed-finger hand rotated about its last wrist axis."""
    import mujoco as mj
    m=robot.m
    d=mj.MjData(m)
    d.qpos[:]=robot.d.qpos
    mj.mj_kinematics(m,d)
    joint=m.joint(f"robot_1/{side}_wrist_yaw_joint").id
    index=21 if side=="left" else 28
    if m.jnt_type[joint]!=mj.mjtJoint.mjJNT_HINGE or robot.host.joints[index]!=joint:
        raise ValueError("unknown_wrist_axis")
    palm=robot.ops.scene.body(d,robot.palms[side])
    anchor=(d.xanchor[joint]-palm[:3,3])@palm[:3,:3]
    axis=d.xaxis[joint]@palm[:3,:3]
    if not np.isfinite(axis).all() or abs(np.linalg.norm(axis)-1.)>1.e-8:raise ValueError("invalid_wrist_axis")
    surfaces=[]
    if not np.isfinite(boxes(robot,side,surfaces=surfaces)).all():raise ValueError("invalid_hand_geometry")
    radius=max(float(np.linalg.norm(np.cross(xyz-anchor,axis),axis=1).max())+pad
               for _,xyz,pad in surfaces)
    if not np.isfinite(radius) or radius<=0:raise ValueError("invalid_wrist_radius")
    return radius


def boxes(robot,side,*,surfaces=None):
    import mujoco as mj
    if robot.cfg.get("field_hand_mount",{}).get("id")!="revo2-site-20261225":
        raise ValueError("unverified_hand_envelope")
    m=robot.m
    d=mj.MjData(m)
    d.qpos[:]=robot.d.qpos
    mj.mj_kinematics(m,d)
    origin=robot.ops.scene.body(d,robot.palms[side])
    prefix="robot_1/revo2_"+side+"/"
    bounds=[]
    links=set()
    wrist="robot_1/"+side+"_wrist_yaw_link"
    for g in range(m.ngeom):
        bid=int(m.geom_bodyid[g])
        name=m.body(bid).name
        if not name.startswith(prefix) and name!=wrist:continue
        mesh=int(m.geom_dataid[g])
        if mesh<0 or m.geom_type[g]!=mj.mjtGeom.mjGEOM_MESH:
            raise ValueError("missing_hand_sweep_mesh")
        links.add(name)
        start=int(m.mesh_vertadr[mesh])
        v=m.mesh_vert[start:start+m.mesh_vertnum[mesh]].astype(float)
        rot=np.empty(9)
        mj.mju_quat2Mat(rot,m.geom_quat[g])
        xyz=(v@rot.reshape(3,3).T+m.geom_pos[g])@d.xmat[bid].reshape(3,3).T+d.xpos[bid]
        local=(xyz-origin[:3,3])@origin[:3,:3]
        margin=max(0.,float(m.geom_margin[g]))
        bounds.append([local.min(0)-margin,local.max(0)+margin])
        if surfaces is not None:
            surfaces.append((name,local,margin))
    if wrist not in links or any(prefix+side+"_"+s+"_link" not in links
            for s in ("hand_base","thumb_touch","index_touch","middle_touch","ring_touch","pinky_touch")):
        raise ValueError("unverified_hand_sweep_coverage")
    return np.asarray(bounds)


def clearance(tree,origins,rotations,bounds,required,*,surfaces=None,proof=None,shell_pad=.015):
    # Outside this query radius even the farthest box corner clears
    # required + the full relative-motion allowance.
    if not (origins.ndim==2 and origins.shape[1]==3 and len(origins)>1 and
            rotations.shape==(len(origins),3,3) and bounds.ndim==3 and
            bounds.shape[1:]==(2,3) and len(bounds) and np.all(bounds[:,0]<=bounds[:,1]) and
            tree.n and np.isfinite(required) and required>=.010 and np.isfinite(shell_pad) and shell_pad>=.005 and
            all(np.isfinite(v).all() for v in (bounds,origins,rotations)) and
            np.allclose(rotations@rotations.transpose(0,2,1),np.eye(3),atol=1.e-6,rtol=0)
            and np.all(np.linalg.det(rotations)>0)):
        raise ValueError("invalid_hand_sweep")
    outer=np.linalg.norm(np.abs(bounds).max(1),axis=1).max()
    turn=Rotation.from_matrix(rotations[1:]@rotations[:-1].transpose(0,2,1)).magnitude()
    half_step=.5*(np.linalg.norm(np.diff(origins,axis=0),axis=1)+outer*turn)
    pad=np.maximum(np.r_[half_step,0.],np.r_[0.,half_step])
    # Reserve a configurable pad for the unresolved difference between the
    # measured shell and the mesh. Empty-hand W uses a smaller pad/requirement
    # than A's terminal tracking reserve; real observed obstacles still stop.
    allowance=pad+shell_pad
    limit=required+2*shell_pad
    indices=tree.query_ball_point(origins,outer+allowance+limit)
    if surfaces is not None and len(surfaces)!=len(bounds):
        raise ValueError("unpaired_hand_geometry")
    lb=limit
    for i,ids in enumerate(indices):
        if not ids:continue
        local=(tree.data[ids]-origins[i])@rotations[i]
        outside=np.maximum(np.maximum(bounds[None,:,0]-local[:,None,:],
                                      local[:,None,:]-bounds[None,:,1]),0.)
        gaps=np.linalg.norm(outside,axis=2)-allowance[i]
        if surfaces is not None:
            # An enclosing box can put its empty corner in the path of a
            # measured point. Resolve only those ambiguous point/mesh pairs.
            # The same pose, all vertices, mesh margin and interval padding
            # apply. A failed proof keeps the conservative box result.
            for row,j in np.argwhere(gaps<required):
                name,vertices,margin=surfaces[j]
                interval=mesh_interval.bounds(vertices,local[row:row+1],margin)
                old=float(gaps[row,j])
                if interval is not None:
                    lo,hi=interval
                    if not (np.isfinite([lo,hi]).all() and 0<lo<=hi):
                        raise ValueError("invalid_walk_distance_proof")
                    gaps[row,j]=lo-allowance[i]
                if proof is not None:
                    proof["queries"]+=1
                    proof["indices"].add(int(ids[row]))
                    proof["box_min_m"]=min(proof["box_min_m"],old)
                    if gaps[row,j]<proof["min_m"]:
                        proof.update(min_m=float(gaps[row,j]),link=name,sample=i,
                                     point_index=int(ids[row]),resolved=interval is not None,
                                     motion_pad_m=float(pad[i]),shell_pad_m=float(shell_pad))
                if gaps[row,j]<required:
                    return float(gaps[row,j])
        lb=min(lb,float(gaps.min()))
        if lb<required:break
    return lb


def sweep(robot,side,tree,origins,rotations,balls,required,*,walk=False,shell_pad=.015):
    broad=min(float(tree.query(origins+length*rotations[:,:,2])[0].min()-radius)
              for length,radius in balls)
    if not np.isfinite(broad):raise ValueError("missing_observed_hand_clearance")
    # Keep resolving mesh boxes whenever the conservative sphere bound is under
    # the original 15 mm band, even if the caller now accepts a 10 mm bound.
    if not walk and broad>=max(required,.015):return broad,None
    surfaces=[] if walk else None
    proof=dict(queries=0,indices=set(),min_m=np.inf,box_min_m=np.inf) if walk else None
    limits=boxes(robot,side,surfaces=surfaces)
    refined=clearance(tree,origins,rotations,limits,required,surfaces=surfaces,proof=proof,shell_pad=shell_pad)
    review=dict(side=side,sphere_m=broad,required_m=required,mesh_lower_bound_m=refined)
    if proof and proof["queries"]:
        proof["point_count"]=len(proof.pop("indices"))
        review["convex_review"]=proof
    return refined,review

