"""Per-exposure gravity and robot-shell alignment of an RGB-D rig.

No history or environment model. The input shell is FK of the robot's own
rigid wrist housings, projected at the RGB timestamp. A confidence failure
leaves that axis uncorrected, never inferred from a target's desired pose.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def wrist_surfaces(model):
    """Return the local surfaces of the rigid housings, excluding fingers."""
    import mujoco as mj
    ret = []
    for i in range(model.ngeom):
        name = model.body(model.geom_bodyid[i]).name
        if not any(s in name for s in ('hand_base_link','wrist_yaw_link','wrist_pitch_link','wrist_roll_link')):
            continue
        ix = int(model.geom_dataid[i])
        if model.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH or ix<0 or model.geom_group[i]>1 or model.geom_rgba[i,3]==0.:
            continue
        a = model.mesh_vertadr[ix]
        v = model.mesh_vert[a:a+model.mesh_vertnum[ix]].astype(float)
        a = model.mesh_faceadr[ix]
        f = model.mesh_face[a:a+model.mesh_facenum[ix]]
        tri = v[f]
        # Equal area samples. Large, flat housing faces have few mesh vertices.
        area = np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
        if area.sum()<1.e-6:
            continue
        count = int(np.clip(area.sum()*180000,256,5600))
        seq = np.arange(count)+.5
        bins = np.searchsorted(np.cumsum(area),area.sum()*seq/count)
        u,v = (seq*.61803398875)%1.,(seq*.41421356237)%1.
        s = np.sqrt(u)
        pts = np.einsum('ij,ijk->ik',np.stack([1.-s,s*(1-v),v*s],1),tri[bins])
        ret.append((i,pts))
    return ret


def level(xyz,valid):
    """Robust normal of broad horizontal surfaces from local depth patches."""
    a,b,c = xyz[:-5:3,:-5:3],xyz[5::3,:-5:3],xyz[:-5:3,5::3]
    use = valid[:-5:3,:-5:3]&valid[5::3,:-5:3]&valid[:-5:3,5::3]
    normal = np.cross((a-b)[use],(a-c)[use])
    normal *= np.sign(normal[:,2:3])
    strength = np.linalg.norm(normal,axis=1)
    keep = (normal[:,2] > .992*strength)&(strength>2.e-6)
    v = normal[keep]/strength[keep,None]
    if len(v)<50:
        return np.eye(3),0
    n = np.median(v,axis=0)
    inliers = v[np.linalg.norm(v-n,axis=1)<.006]
    if len(inliers)<50:
        return np.eye(3),0
    n = np.median(inliers,axis=0)
    cross = np.cross(n,[0,0,1])
    w = np.linalg.norm(cross)
    return Rotation.from_rotvec(cross*np.arctan2(w,n[2])/max(1.e-9,w)).as_matrix(),len(inliers)


def heading(cloud, shells, eye):
    # Maximize agreement of measured surface points with known housing
    # geometry. Distance is truncated to make occlusion and fingers harmless.
    if not shells or not len(cloud):
        return 0.,0,0.
    near = np.zeros(len(cloud),bool)
    for pts in shells:
        low,high = pts.min(0)-.050,pts.max(0)+.050
        near |= ((cloud>=low)&(cloud<=high)).all(1)
    samples = cloud[near]-eye
    if len(samples)<55:
        return 0.,0,0.
    samples = samples[::max(1,len(samples)//1800)]
    tree = cKDTree(np.concatenate(shells)-eye)
    def quality(yaw):
        xyz = samples @ Rotation.from_euler('z',yaw).as_matrix().T
        d,_ = tree.query(xyz,distance_upper_bound=.009)
        return np.sum((1.-np.minimum(1.,(d/.009)**2))**2)
    angles = np.linspace(-.079,.079,23)
    scores = np.array([quality(a) for a in angles])
    i = scores.argmax()
    if i==0 or i==len(angles)-1 or scores[i] < 27.:
        return 0.,len(samples),float(scores[i])
    fine = np.linspace(angles[i-1],angles[i+1],13)
    scores = np.array([quality(a) for a in fine])
    return float(fine[scores.argmax()]),len(samples),float(scores.max())


def register(cal, depth, shells, *, mount=None):
    from rsi_vision.registered_depth import neighbourhood
    z,ok,K,T = neighbourhood(cal,depth,depth>0)
    y,x = np.indices(z.shape)
    rays = np.stack([(x-K[0,2])/K[0,0],(y-K[1,2])/K[1,1],np.ones_like(x)],2)
    pts = (rays*z[:,:,None]) @ T[:3,:3].T+T[:3,3]
    R,n = level(pts,ok)
    optical = np.array(cal['world_T_camera'])
    eye = optical[:3,3]
    angles = (pts[ok & (z<1.4)]-eye)@R.T+eye
    yaw,count,quality = heading(angles,shells,eye)
    fix = np.eye(4)
    fix[:3,:3] = Rotation.from_euler('z',yaw).as_matrix()@R
    calibrated = (quality>=28. and n>=50)
    fallback = mount is not None and not calibrated
    if fallback:
        # Rotation about the optical centre from ONE previously visible
        # housing on this same rigid mount. Never fit an object across views.
        fix[:3,:3]=optical[:3,:3]@mount@optical[:3,:3].T
    fix[:3,3] = eye - fix[:3,:3]@eye
    binding = dict(cal,depth_source=dict(cal['depth_source']))
    for record in [binding,binding['depth_source']]:
        record['world_T_camera'] = (fix@np.asarray(record['world_T_camera'])).tolist()
    binding['single_exposure_alignment'] = dict(
        nominal_world_T_camera=optical.tolist(), horizontal_support=n,
        shell_samples=count,shell_agreement=quality,calibrated=bool(calibrated),static_mount=bool(fallback),
        rotation_deg=Rotation.from_matrix(fix[:3,:3]).as_rotvec(degrees=True).tolist())
    return binding
