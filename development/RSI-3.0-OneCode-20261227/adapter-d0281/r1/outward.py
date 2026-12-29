"""Swept clearance of an unloaded, already close digit leaving its own hip.

Never declares the start collision free. Require an outward separating motion
both in the sampled IK and in the five-point reference actually offered at A.
No new target, clearance reduction, finger command or change of support frame.
"""
import numpy as np
import mujoco as mj
from collision_shell import vertices,CLEAR


def finger_side(m,pair):
    finger,hip=(m.body(int(m.geom_bodyid[i])).name for i in pair)
    for side in ("left","right"):
        if hip not in (f"robot_1/{side}_hip_{axis}_link" for axis in ("pitch","roll","yaw")):
            continue
        if any(finger==f"robot_1/revo2_{side}/{side}_{digit}_{part}_link"
               for digit in ("index","middle","ring","pinky","little")
               for part in ("proximal","intermediate","distal","touch")):
            return side
    return None


def rigid_piece(m,geom):
    """Only solid meshes fixed to this link, not a neighbour across a joint."""
    body=int(m.geom_bodyid[geom])
    weld=int(m.body_weldid[body])
    members=np.flatnonzero((m.body_weldid[m.geom_bodyid]==weld)&
                           ((m.geom_contype!=0)|(m.geom_conaffinity!=0)))
    if geom not in members or not len(members):return ()
    if any(m.geom_type[j]!=mj.mjtGeom.mjGEOM_MESH for j in members):return ()
    return (int(geom),*(int(j) for j in members if j!=geom))


def opening_range(values):
    for i,v in enumerate(values):
        if not np.isfinite(v) or v==0. or (i and v<=values[i-1]):return None
        if v>=CLEAR:return i if i else None
    return None


def departure(robot,pair,side,poses,clear_at,ref,prefix,count):
    m=robot.m
    a,b=pair
    if finger_side(m,pair)!=side or not 0<clear_at<count<=len(poses):return None
    piece=rigid_piece(m,a)
    if not piece or any(finger_side(m,(g,b))!=side for g in piece):return None
    if any(m.geom_type[i]!=mj.mjtGeom.mjGEOM_MESH for i in pair):return None
    d=mj.MjData(m)
    d.qpos[:]=poses[0]
    mj.mj_fwdPosition(m,d)
    ends=np.zeros(6)
    initial=mj.mj_geomDistance(m,d,a,b,.006,ends)
    if not np.isfinite(initial) or initial>=0:return None
    normal=(ends[:3]-ends[3:])/initial
    chest=robot.records()["base"][:3,1]*(1 if side=="left" else -1)
    if abs(np.linalg.norm(normal)-1)>1e-5 or normal@chest<.8:return None
    # The pad and distal shell can be separate geometries of one rigid
    # segment. The support interval belongs to the whole solid. Keep the
    # signed distance check on the original pair and test EVERY vertex of
    # the union against the same hip plane until the entire piece clears.
    axes=d.geom_xmat.reshape(-1,3,3)
    axis=axes[b].T@normal
    patches=[vertices(m,g) for g in piece]
    finger=np.concatenate([patches[0]]+[
        (pts@axes[g].T+d.geom_xpos[g]-d.geom_xpos[a])@axes[a]
        for g,pts in zip(piece[1:],patches[1:])])
    pad=max(float(m.geom_margin[g]) for g in piece)
    plane=(vertices(m,b)@axis).max()+pad+m.geom_margin[b]
    def projection():
        return ((finger@axes[a].T+d.geom_xpos[a]-d.geom_xpos[b])@(axes[b]@axis))-plane
    first=prev=projection()
    pair_min=first[:len(patches[0])].min()+pad-m.geom_margin[a]
    if (not np.isfinite(first).all() or first.max()<CLEAR or
            pair_min>=0. or abs(pair_min-initial)>CLEAR):return None
    hand=robot.records()["palms"][side]
    local=(finger@axes[a].T+d.geom_xpos[a]-hand[:3,3])@hand[:3,:3]
    # Convert this exact measured, passive digit into policy marker axes.
    inv=np.linalg.inv(robot.walker.mounts[side])
    local=local@inv[:3,:3].T+inv[:3,3]
    lo=np.inf
    for step,q in enumerate(poses[1:count],1):
        d.qpos[:]=q
        mj.mj_fwdPosition(m,d)
        now=projection()
        if not np.isfinite(now).all() or np.any(now<=prev):return None
        lo=min(lo,float((now-prev).min()))
        prev=now
        if step>=clear_at and prev.min()>=CLEAR:
            clear_at=step
            break
    else:return None
    # The held anchor can differ from measured FK. Require *outward change*
    # of every marker-bound vertex relative to that anchor. Never substitute
    # a commanded anchor for the measured starting position.
    j=3 if side=="left" else 4
    baseline=None
    ref_min=np.inf
    for k in range(count):
        i=prefix+k
        row=(local@ref.rotations[i,j].T+ref.markers[i,j])@normal
        if not np.isfinite(row).all():return None
        if not k:
            baseline=last=row
            continue
        if np.any(row<=last):return None
        ref_min=min(ref_min,float((row-last).min()))
        if k>=clear_at and (first+row-baseline).min()>=CLEAR:
            return dict(links=[m.body(int(m.geom_bodyid[g])).name for g in pair],
                rigid_members=[m.body(int(m.geom_bodyid[g])).name for g in piece],
                initial_support_mm=[float(first.min()*1000),float(first.max()*1000)],
                initial_model_mm=1000*float(initial),vertices=len(first),
                ik_clear_at=clear_at,reference_departure_at=k,ik_clear_mm=1000*float(prev.min()),
                min_outward_um=1e6*lo,min_reference_outward_um=1e6*ref_min)
        last=row
    return None


def verify(robot,planner,parts):
    import field_view as fw
    if (not getattr(planner,"lateral_first",False) or planner.spread_only or
            not getattr(robot,"passive_fingers",False) or not getattr(robot,"track_palms",False)
            or robot.cfg.get("field_hand_mount",{}).get("id")!="revo2-site-20261225"
            or not planner.samples or len(planner.departure_poses)!=len(planner.samples)):return {}
    count=len(parts[0][0])
    checks={}
    ref=None
    for pair,gap in planner.samples[0].items():
        if gap>=0.:continue
        side=finger_side(robot.m,pair)
        if not side:continue
        if gap>-.005 and planner.eligible(pair):continue
        n=opening_range([row.get(pair,.005) for row in planner.samples[:count]])
        if not n:continue
        if ref is None:
            fw.check_static_digits(robot,parts)
            ref=fw.join_view(robot.walker.native.last,robot.walker.mounts,parts)
        audit=departure(robot,pair,side,planner.departure_poses,n,ref,fw.PREFIX,count)
        if audit:checks[pair]=audit
    return checks

