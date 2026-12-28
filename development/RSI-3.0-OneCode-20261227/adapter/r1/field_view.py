"""Unloaded fixed-stance view preparation. Cartesian inputs only, in measured odometry."""
import hashlib
import math

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree

SIDES=('left','right')
PREFIX=35
SETTLE=80
DWELL=100
BOUNDS=((.12,.26),(.17,.25),(-.11,.03),(-1.1,.15),(1.0,4.0))
VERSION='fixed-stance-view/1'


def validate_view_path(profile):
    if not isinstance(profile,list) or not 1<=len(profile)<=3:
        raise ValueError('expected one to three empty-hand waypoints')
    for row in profile:
        if (not isinstance(row,list) or len(row)!=5 or
                any(type(x) not in (int,float) or not a<=x<=b for x,(a,b) in zip(row,BOUNDS))):
            raise ValueError('invalid chest-relative palm waypoint')
    if any(b[2]<a[2] or b[0]<a[0] for a,b in zip(profile,profile[1:])):
        raise ValueError('expected progressive lift and extension')


def local_view_rows(chest,profile):
    validate_view_path(profile)
    Q=Rotation.from_euler('z',math.atan2(chest[1,0],chest[0,0])).as_matrix()
    rows=[]
    for i,(front,width,height,slope,seconds) in enumerate(profile):
        row=dict(label='view_ready',seconds=seconds)
        for side,sign in zip(SIDES,(1.,-1.)):
            normal=np.array([0.,-sign,0.])
            tip=np.array([1.,0.,slope])
            tip/=np.linalg.norm(tip)
            M=Q@np.column_stack((normal,np.cross(tip,normal),tip))
            pos=chest[:3,3]+Q@np.array([front,sign*width,height])
            row[side]=dict(xyz=pos.tolist(),xyzw=Rotation.from_matrix(M).as_quat().tolist(),
                           use_measured=i==0)
        rows.append(row)
    return rows


def view_fingerprint(ref):
    h=hashlib.sha256()
    for a in (ref.markers,ref.rotations,ref.yaw):
        h.update(np.ascontiguousarray(a,dtype='<f8').tobytes())
    return h.hexdigest()


def join_view(five,mounts,parts):
    """Keep the exact committed five slots. Decay the FK anchor offset along the first reach."""
    from rsi_sim2real.native_plant import palm_path
    targets=[dict(part[5][j]) for i,part in enumerate(parts) for j in range(int(i>0),len(part[5]))]
    path=palm_path(five,mounts,[targets[0]]*PREFIX+targets+[targets[-1]]*(SETTLE+DWELL))
    first=parts[0][0]
    w=1.-np.r_[np.zeros(PREFIX),first]
    for j in (3,4):
        dp=five[j,:3,3]-path.markers[0,j]
        dr=Rotation.from_matrix(five[j,:3,:3]@path.rotations[0,j].T).as_rotvec()
        if np.linalg.norm(dp)>.055 or np.linalg.norm(dr)>.45:
            raise ValueError('measured hand far from last submitted anchor')
        path.markers[:len(w),j]+=w[:,None]*dp
        path.rotations[:len(w),j]=Rotation.from_rotvec(w[:,None]*dr).as_matrix()@path.rotations[:len(w),j]
    path.markers[:PREFIX+1]=five[:,:3,3]
    path.rotations[:PREFIX+1]=five[:,:3,:3]
    # The short empty-hand reach has no contact. Keep the same static R1
    # masks, support reference and unloaded tracking state at the join.
    path.correct=()
    if (not np.all(path.markers[:,:3]==five[:3,:3,3]) or
            not np.all(path.rotations[:,:3]==five[:3,:3,:3]) or
            np.max(np.linalg.norm(np.diff(path.markers[:,3:],axis=0),axis=-1))>.009 or
            not np.isfinite(path.markers).all() or not np.isfinite(path.rotations).all()):
        raise ValueError('discontinuous or nonfinite view reference')
    return path


def view_snapshot(k,q):
    k.poses(q)
    ids=[k.root,k.torso,*k.feet]
    d=k.scratch
    pos=d.xpos[ids].copy()
    tilt=np.degrees(np.arccos(np.clip(d.xmat[ids,8],-1.,1.)))
    chest=np.eye(4)
    chest[:3,3]=pos[1]
    chest[:3,:3]=d.xmat[k.torso].reshape(3,3)
    return pos,tilt,chest


def check_empty(sample,chest):
    for side,sign in zip(SIDES,(1.,-1.)):
        h=sample['hands'][side]
        pose=np.array(h['fk'])
        y=chest[:3,1]
        if (np.max(np.abs(h['command_rad']))>.15 or
                np.max(np.abs(np.subtract(h['command_rad'],h['encoder_rad'])))>.085 or
                not -.26<pose[2,3]-chest[2,3]<-.08 or -sign*(pose[:3,0]@y)<.8 or
                pose[2,2]>-.8 or not .12<sign*((pose[:3,3]-chest[:3,3])@y)<.32):
            raise ValueError('empty inward natural hands required')


def check_observed_hand(robot,sample,chest):
    """Only the explicitly limited, operator-confirmed no-finger-writer
    test uses the measured, unchanged Revo2 shape. Do not manufacture a
    flat-hand command or substitute this check for the g0010 grip contract."""
    if not getattr(robot,"passive_fingers",False):
        return check_empty(sample,chest)
    for side in SIDES:
        h=sample["hands"][side]
        q=np.asarray(h["encoder_rad"],float)
        cmd=np.asarray(h["command_rad"],float)
        profile=robot.hands[side].profile
        if (h.get("command_source")!="encoder_at_entry" or q.shape!=(6,) or
                not np.isfinite(q).all() or not np.array_equal(q,cmd) or
                np.any(q<profile.lower) or np.any(q>profile.upper)):
            raise ValueError("invalid_passive_finger_feedback_"+side)


def check_static_digits(robot,parts):
    if not getattr(robot,"passive_fingers",False):return
    for part in parts:
        for hand in part[1:3]:
            for side in SIDES:
                if hand[side]!=robot.f[side]:
                    raise ValueError("finger_change_in_view_only_"+side)


def thumb_mask(z,K,extrinsics,centers,radii):
    """Project only measured thumb geometry. Keep holes and every unmatched depth sample."""
    camera=np.asarray(extrinsics,float)
    inv=camera[:3,:3]
    local=(np.asarray(centers)-camera[:3,3])@inv
    sampled=z[::4,::4]
    v,u=np.nonzero(np.isfinite(sampled)&(sampled>.045)&(sampled<2.4))
    K=np.asarray(K,float)
    rays=np.stack([(4*u-K[0,2])/K[0,0],(4*v-K[1,2])/K[1,1],np.ones(len(u))],axis=1)
    xyz=rays*sampled[v,u,None]
    hit=np.zeros(len(xyz),bool)
    for center,radius in zip(local,radii):
        if not math.isfinite(radius) or not 0<radius<.045:
            raise ValueError('unverified thumb geometry')
        hit |= np.sum((xyz-center)**2,axis=1)<=radius**2
    masked=z.copy()
    masked[4*v[hit],4*u[hit]]=0
    return masked,int(hit.sum())


def view_depth(p):
    """Same frame and original measured readout, before housing calibration is available."""
    import mujoco as mj
    from rsi_sim2real.io import read
    from rsi_sim2real.compact_approach import visible_points
    original=np.asarray(p.current_environment,float)
    if p.calibration is not None:
        return original,dict(thumb_samples=0,source='registered')
    path=p.image.parent
    cam=read(path/'camera.json')
    if (not p.view or p.view['id']!=p.frame or p.latest.get('frame_id')!=p.frame or
            cam.get('source')!='Insight9' or cam.get('profile_sha256')!=p.profile or cam.get('feedback_ns')!=p.exposure_sequence_ns):
        raise ValueError('unbound single-frame depth')
    m=p.m
    d=mj.MjData(m)
    d.qpos[p.p.robot_rows]=p.body_at_capture[p.p.robot_rows]
    mj.mj_kinematics(m,d)
    active=(m.body_rootid[m.geom_bodyid]==p.p.root)&((m.geom_contype!=0)|(m.geom_conaffinity!=0))
    ids=m.geom_bodyid[active]
    centers=d.xpos[ids]+np.einsum('nij,nj->ni',d.xmat[ids].reshape(-1,3,3),m.geom_pos[active])
    radii=m.geom_rbound[active]
    thumbs=np.array([any(m.body(int(i)).name.startswith('robot_1/revo2_'+s+'/'+s+'_thumb_')
                         for s in SIDES) for i in ids])
    with np.load(path/'depth.npz',allow_pickle=False) as f:
        z,n=thumb_mask(f['z'],cam['K'],cam['world_T_camera'],centers[thumbs],radii[thumbs])
    # Preserve the sensor readout and its uncertainty for every non-robot point.
    points=visible_points(z,cam['K'],cam['world_T_camera'],p.ep.readout,
                          p.calibration,centers,radii)
    if not 0<=len(original)-len(points)<=n or (len(points) and
            np.max(cKDTree(original).query(points)[0])>1.e-7):
        raise ValueError('different exposure or point transform')
    return points,dict(source='same_frame_before_registration',thumb_samples=n,
                       original_points=len(original),kept_points=len(points))


def preview_view(p,profile):
    """Only the existing measured-state planning branch, never an execution-time IK path."""
    from rsi_sim2real import paired_reach
    from copy import deepcopy
    k=p.controller.k
    q=p.body().copy()
    snap=dict(p.sense(),finger_origin=deepcopy(p.f))
    pos,_,chest=view_snapshot(k,q)
    check_observed_hand(p,snap,chest)
    rows=local_view_rows(chest,profile)
    native=p.walker.native
    if native.ref.transfers or native.ref.held or getattr(native.ref,'correct',()):
        raise ValueError('natural static R1 required')
    anchor=native.last.copy()
    mounts={s:v.copy() for s,v in p.walker.mounts.items()}
    def prepare():
        points,mask=view_depth(p)
        if points.ndim!=2 or points.shape[1]!=3 or not len(points) or not np.isfinite(points).all():
            raise ValueError('missing same-frame depth for view')
        if p.cfg.get("field_hand_mount",{}).get("id")=="revo2-site-20261225":
            from view_clearance import plan_view
            parts,assessment=plan_view(p,rows,snap,q)
        else:
            parts=p.controller.plan(rows,snap,q,None)
            assessment=paired_reach.inspect([x[-1] for x in parts])
        check_static_digits(p,parts)
        ref=join_view(anchor,mounts,parts)
        tree=cKDTree(points)
        # Exclude only the surfaces already identified as robot by the
        # original single-exposure depth pipeline. Use both palm and finger envelopes.
        gaps=[]
        for side in SIDES:
            poses=np.stack([row[side] for part in parts for row in part[5]])
            centers=poses[:,:3,3]
            for reach,radius in ((0.,.079),(.070,.073),(.128,.054)):
                gaps.append(float(tree.query(centers+reach*poses[:,:3,2])[0].min()-radius))
        assessment['depth_evidence']=mask
        assessment['observed_hand_gap_mm']=round(1000*min(gaps),2)
        extra=0.
        if getattr(p,"track_palms",False):
            import terminal_feedback
            extra=terminal_feedback.LIMIT_M
            assessment['required_observed_hand_gap_mm']=1000*(.015+extra)
        if min(gaps)<.015+extra:
            assessment['feasible']=False
            assessment['issues']=list(assessment['issues'])+['observed_hand_clearance']
        return ref,parts[-1][3],assessment
    ref,goal,assessment=p.during('view_preview',prepare)
    return dict(reference=ref,goal=goal,assessment=assessment,anchor=anchor,q=snap['q_rad'],
                pos=pos,sha256=view_fingerprint(ref),frame=p.frame,epoch=p.command_count)


def check_view_start(p,plan):
    ref=plan['reference']
    k=p.controller.k
    pos,tilt,chest=view_snapshot(k,p.body())
    measured=p.sense()
    check_observed_hand(p,measured,chest)
    if (plan['frame']!=p.frame or p.latest.get('stale') is not False or p.command_count!=plan['epoch'] or
            not np.array_equal(plan['anchor'],p.walker.native.last) or view_fingerprint(ref)!=plan['sha256'] or
            np.max(np.abs(np.subtract(plan['q'],measured['q_rad'])))>.015 or
            np.max(np.linalg.norm(pos-plan['pos'],axis=-1))>.005):
        raise ValueError('view plan stale')
    return pos,tilt


def view_metrics(records):
    """Measured kinematics only. A stationary configuration is not proof of foot loading."""
    d=np.array([v['xy_mm'] for v in records])
    peak=d.max(0)
    hold=records[-DWELL:]
    m=dict(ankle_peak_mm=float(max(peak[2:])),ankle_end_mm=float(max(d[-1,2:])),
           pelvis_peak_mm=float(peak[0]),chest_peak_mm=float(peak[1]),
           tilt_delta_deg=float(max(v['tilt_deg'] for v in records)),
           palm_end_mm=max(records[-1]['palm_mm']),palm_end_deg=max(records[-1]['palm_deg']),
           hold_speed=max(v['speed'] for v in hold),hold_s=len(hold)*.02)
    limits=dict(ankle_peak_mm=10.,ankle_end_mm=5.,pelvis_peak_mm=30.,chest_peak_mm=40.,
                tilt_delta_deg=5.,palm_end_mm=20.,palm_end_deg=10.,hold_speed=.20)
    checks={k:math.isfinite(m[k]) and m[k]<=v for k,v in limits.items()}
    checks['two_seconds']=len(hold)==DWELL
    return dict(values=m,checks=checks,passed=all(checks.values()))

def preview_compact(p,home):
    """Optional unloaded posture before a short step. No hand or object registration is reused after the step."""
    from copy import deepcopy
    from rsi_sim2real import paired_reach
    snap=dict(p.sense(),finger_origin=deepcopy(p.f))
    origin=p.walker.native.last.copy()
    mounts={s:a.copy() for s,a in p.walker.mounts.items()}
    frame=p.frame
    q=p.body().copy()
    points=np.array(p.current_environment)
    def preview():
        row=dict(label='view_departure',seconds=3.0)
        # Reuse the original static anchor in odometry coordinates. No replay of joint angles.
        for j,s in enumerate(SIDES,3):
            dest=home[j]@np.linalg.inv(mounts[s])
            row[s]=dict(use_measured=True,xyz=dest[:3,3].tolist(),
                        xyzw=Rotation.from_matrix(dest[:3,:3]).as_quat().tolist())
        parts=p.controller.plan([row],snap,q,None)
        stats=paired_reach.inspect([x[-1] for x in parts])
        if (not stats['feasible'] or stats['issues'] or stats['max_tilt_deg']>=20 or
                min(stats['com_margin_mm'],stats['capture_margin_mm'])<=0):
            raise ValueError('empty approach preflight '+str(stats['issues']))
        if not len(points):
            raise ValueError('missing observed walking clearance')
        tree=cKDTree(points)
        for s in SIDES:
            palms=np.stack([pair[s] for pair in parts[0][5]])
            for reach,radius in ((0.,.079),(.070,.073),(.128,.054)):
                if tree.query(palms[:,:3,3]+reach*palms[:,:3,2])[0].min()<radius+.015:
                    raise ValueError('empty approach hand sweep')
        ref=join_view(origin,mounts,parts)
        return ref,stats,view_fingerprint(ref)
    ref,stats,signature=p.during('view_departure_preview',preview)
    if (p.frame!=frame or p.latest['stale'] or not np.array_equal(p.walker.native.last,origin) or
            np.max(abs(np.subtract(snap['q_rad'],p.sense()['q_rad'])))>.015 or signature!=view_fingerprint(ref)):
        raise ValueError('stand-to-step plan stale')
    return ref,stats,signature

UPSTREAM="94afb9eba0ad8a16c1b7d0ef1fef019ca464ab2c80073625c56f13ba6996d3dd"
