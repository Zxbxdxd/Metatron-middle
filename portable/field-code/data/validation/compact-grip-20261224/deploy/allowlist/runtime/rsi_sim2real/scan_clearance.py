"""Single-exposure support geometry and arm sweep costs for a proposed body view.

No object IDs, model collision pairs, measured contact forces or hidden surfaces.
Only CAD points of the robot itself and the current registered depth are used.
"""
from __future__ import annotations
import numpy as np
from .clearance import hull_samples

CELL_M=.016


def surface_observation(depth,cal,origin,readout,nearby=None):
    """Return distinct finite patches from one exposure, including a lower worktop."""
    from .worktop import edge
    planes=[]
    broad=edge(depth,cal,np.asarray(origin))
    if broad is None and nearby is None:return planes
    # A plane can span two remote patches at the same height. Keep a sparse
    # footprint of observed inliers; their bounding box is not a solid desk.
    v,u=np.nonzero(np.isfinite(depth)&(depth>.08)&(depth<2.85))
    stride=max(1,len(v)//68000)
    v,u=v[::stride],u[::stride]
    K=np.asarray(cal['K'])
    rig=np.asarray(cal['world_T_camera'])
    rays=np.stack([(u-K[0,2])/K[0,0],(v-K[1,2])/K[1,1],np.ones(len(v))],axis=1)
    pts=(rays*depth[v,u,None])@rig[:3,:3].T+rig[:3,3]
    for raw in (broad,nearby):
        if raw is None:continue
        front=np.asarray(raw['front'],float)
        centre=readout(front)
        if any(np.linalg.norm(centre-p['front'])<.02 for p in planes):continue
        surface=pts[abs(pts[:,2]-front[2])<.010,:2]-front[:2]
        if len(surface)<12:continue
        cells,n=np.unique(np.rint(surface/CELL_M).astype(int),axis=0,return_counts=True)
        cells=cells[n>=2]
        if len(cells)<8:continue
        # Remove isolated specular returns, thin rails and the fingers
        # themselves. A connected area of the plane needs actual depth
        # support across a palm-sized region. Do not fill the gaps.
        from scipy.spatial import cKDTree
        from scipy.sparse.csgraph import connected_components
        field=cKDTree(cells)
        groups=field.sparse_distance_matrix(field,2.3,output_type='coo_matrix')
        _,index=connected_components(groups,directed=False)
        cells=cells[np.bincount(index)[index]*CELL_M**2>=.020]
        if not len(cells):continue
        planes.append(dict(front=centre,forward=np.asarray(raw['forward'],float),
                           samples_xy_m=cells*CELL_M,
                           width_m=float(raw['width_m']),depth_m=float(raw['depth_m'])))
    return planes


def registered_planes(samples,bias):
    return [dict(p,front=np.asarray(p['front'],float)-np.asarray(bias,float)) for p in samples]


def arm_points(ik):
    """Fixed CAD samples only. Cache the link geometry, never a world position."""
    if hasattr(ik,'_scan_samples'):return ik._scan_samples
    m=ik.m
    groups=[]
    for side in ('left','right'):
        indices=[]
        points=[]
        for body in range(m.nbody):
            if m.body_rootid[body]!=ik.root:continue
            label=m.body(body).name.split('/')[-1]
            if not label.startswith(side+'_'):continue
            if 'wrist' not in label and 'elbow' not in label and 'revo2_' not in m.body(body).name:
                continue
            hull=hull_samples(m,body)
            if len(hull):
                indices.extend([body]*len(hull))
                points.extend(hull)
        groups.append((np.asarray(indices,int),np.asarray(points,float)))
    ik._scan_samples=groups
    return groups


def plane_bounds(samples):
    from scipy.spatial import cKDTree
    bounds=[]
    for p in samples:
        f=np.asarray(p['forward'],float)
        if f.shape!=(2,) or np.linalg.norm(f)<.8 or not np.isfinite(f).all():continue
        a=np.r_[f/np.linalg.norm(f),0.]
        b=np.r_[-a[1],a[0],0.]
        top=np.asarray(p['front'],float)
        width=float(p['width_m'])
        depth=float(p['depth_m'])
        if top.shape!=(3,) or not np.isfinite(top).all() or not (width>0. and depth>0.):continue
        axes=np.stack([a,-a,b,-b,[0.,0.,1.]])
        extents=np.array([depth,0.,.5*width,.5*width,0.])
        measured=p.get('samples_xy_m')
        region=None if measured is None else cKDTree(np.asarray(measured)+top[:2])
        bounds.append((axes,axes@top+extents,region))
    return bounds


def nearest(d,arm,bounds):
    idx,local=arm
    if not len(idx) or not bounds:return None
    xyz=d.xpos[idx]+np.einsum('nij,nj->ni',d.xmat[idx].reshape(-1,3,3),local)
    best=None
    for axes,extents,region in bounds:
        gap=xyz@axes.T-extents
        distance=gap.max(axis=1)
        if region is not None:
            close=np.nonzero(distance<.07)[0]
            if not len(close):continue
            # Only the half-diagonal of the quantization cell is supported
            # by the measurement. A nearby return is not a deep penetration.
            ranges=region.query(xyz[close,:2],distance_upper_bound=.09)[0]
            outside=ranges-CELL_M*np.sqrt(.5)
            mask=outside>0
            distance[close[mask]]=np.maximum(distance[close[mask]],outside[mask])
            if not np.isfinite(distance).any():continue
        h=int(np.argmin(distance))
        if region is not None and distance[h]>=.07:continue
        axis=int(np.argmax(gap[h]))
        if best is None or distance[h]<best[0]:
            best=(float(distance[h]),int(idx[h]),xyz[h].copy(),axes[axis])
    return best


def sweep(ik,rows,planes):
    """Inspect both arms at every requested reference knot, without touching live data."""
    bounds=plane_bounds(planes)
    if not bounds:return (None,None)
    arms=arm_points(ik)
    best=[None,None]
    for t,q in enumerate(rows):
        ik.poses(q)
        for side,part in enumerate(arms):
            near=nearest(ik.scratch,part,bounds)
            if near is not None and (best[side] is None or near[0]<best[side][0]):
                best[side]=(near[0],t,near[1],near[2],near[3])
    return tuple(best)


def clear_free_arms(ik,rows,planes,free_sides,*,gap=.02):
    """Deflect explicitly idle arms away from measured returns during a view.

    The program declares which arms are empty. Only shoulder and elbow
    references may change. Moving a grasping hand is never a fallback.
    """
    import mujoco as mj
    from .arm_clearance import BodyClearance
    from .view_balance import _shape
    free=frozenset(free_sides)
    if not free.issubset({'left','right'}):raise ValueError('unknown arm')
    if not planes or not free:return rows,{}
    n=len(rows)-1
    ramp=max(1,min(n,int(np.ceil(.48/.02))))
    weight=np.ones(n+1)
    weight[:ramp+1]=_shape(ramp)
    region=plane_bounds(planes)
    cad=arm_points(ik)
    mod=rows.copy()
    advice={}
    for a,label in enumerate(('left','right')):
        if label not in free:continue
        idx=slice(15+7*a,19+7*a)
        joints=ik.q[idx]
        active=ik.V[6:][idx]
        lo=np.minimum(0.,ik.lo[idx]-rows[0,joints])
        hi=np.maximum(0.,ik.hi[idx]-rows[0,joints])
        sign=1. if label=='left' else -1.
        links=[ik.m.body('robot_1/'+label+'_'+k+'_link').id for k in ('elbow','wrist_pitch')]
        jac=np.zeros((3,ik.m.nv))
        def lateral():
            d=ik.scratch
            side=sign*d.xmat[ik.torso].reshape(3,3)[:,1]
            return (d.xpos[links]-d.xpos[ik.torso])@side
        ik.poses(rows[0])
        initial=np.minimum(lateral(),[.14,.16])
        def evaluate(delta):
            candidate=rows[:,joints]+weight[:,None]*delta
            worst=gap
            witness=None
            all_clear=True
            for i in range(n+1):
                q=mod[i].copy()
                q[joints]=candidate[i]
                ik.poses(q)
                if np.any(lateral()<initial-.007):return None
                found=nearest(ik.scratch,cad[a],region)
                if not found:continue
                distance,b,point,direction=found
                if distance<gap:all_clear=False
                # An existing contact at t=0 may only be withdrawn from.
                # The same motion profile ramps to full clearance before
                # the bulk of the yaw change. Never demand a jump at t=0.
                if i and distance<worst:
                    worst=distance
                    witness=(i,b,point,direction)
            return worst,witness,candidate,all_clear
        delta=np.zeros(4)
        best=evaluate(delta)
        if best is None or best[1] is None:continue
        unchanged=best
        first=best[0]
        excursion_limit=.43
        initial_grad=None
        for _ in range(5):
            if best[1] is None:break
            t,b,point,direction=best[1]
            q=mod[t].copy()
            q[joints]=best[2][t]
            ik.poses(q)
            mj.mj_jac(ik.m,ik.scratch,jac,None,point,b)
            grad=direction@jac[:,active]
            if initial_grad is None:initial_grad=grad.copy()
            # Project the limiting point along the observed surface normal.
            dx=grad*min(.085,gap-best[0]+.006)/(.001+grad@grad)
            proposed=delta+np.clip(dx,-.16,.16)
            if np.linalg.norm(proposed)>excursion_limit:
                proposed*=excursion_limit/np.linalg.norm(proposed)
            proposed=np.clip(proposed,lo,hi)
            if np.linalg.norm(proposed-delta)<.001:break
            improved=False
            for fraction in (1.,.5):
                change=delta+fraction*(proposed-delta)
                alt=evaluate(change)
                if alt is not None and alt[0]>best[0]+.0004:
                    best=alt;delta=change;improved=True
                    break
            if not improved:break
        redirected=False
        if np.linalg.norm(delta)>1.e-4:
            guard=BodyClearance(ik,a,mod)
            def permits(option):
                alternative=mod.copy()
                alternative[:,joints]=option[2]
                return guard.permits(alternative)
            if not permits(best):
                # A direct retreat may drive a thumb or wrist into the torso.
                # Try outward shoulder motion, then keep the unmodified arm
                # if we cannot improve the workspace margin without self contact.
                redirected=True
                base_delta=delta.copy()
                best=unchanged
                delta=np.zeros(4)
                options=[]
                separation=guard.separation_gradient(rows[0],joints)
                if separation is not None:
                    # Separate from the body and from the observed environment
                    # together instead of retracting straight into the torso.
                    limits=np.stack([initial_grad,separation])
                    directions=limits.T@np.linalg.inv(limits@limits.T+.0002*np.eye(2))
                    for extra in (.005,.02,.04):
                        options.append(directions@np.array([gap-first+extra,.006]))
                for amount in (.05,.10,.18,.27):
                    outward=base_delta.copy()
                    outward[1]+=sign*amount
                    options.append(outward)
                for outward in options:
                    outward=np.clip(outward,lo,hi)
                    outward*=min(1.,excursion_limit/max(1.e-9,np.linalg.norm(outward)))
                    alt=evaluate(outward)
                    if alt and alt[0]>best[0]+.0004 and permits(alt):
                        delta=outward;best=alt
                        if best[3]:break
            mod[:,joints]=best[2]
        advice[label]=dict(initial_m=float(first),minimum_m=float(best[0]),
                           body_clearance_replan=redirected,
                           achieved=bool(best[3]),shift_rad=delta.tolist())
    ik.poses(rows[0])
    return mod,advice
