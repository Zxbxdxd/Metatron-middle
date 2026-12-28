"""Policy-facing facts for one-pass feedback. No frame acquisition or implicit motion.

Distances are in metres, angles in radians. Inputs are measured, nominal robot
geometry or a single registered exposure. Unknown never means successful.
"""
from __future__ import annotations
from dataclasses import dataclass, field
import math
import numpy as np


def _vector(x,n):
    v=np.asarray(x,dtype=float)
    if v.shape!=(n,) or not np.isfinite(v).all():
        raise ValueError("expected finite vector")
    return v


def assess_visibility(camera_world,intrinsics,size,point,*,radius=.035,occluders=()):
    """Project the region and test nearer measured spheres against its sight line."""
    cam=np.asarray(camera_world,float)
    k=np.asarray(intrinsics,float)
    size=_vector(size,2)
    if cam.shape!=(4,4) or k.shape!=(3,3) or not np.isfinite(cam).all() or not np.isfinite(k).all() or min(size)<=0 or min(k[0,0],k[1,1])<=0 or not 0<=radius<2:
        raise ValueError('invalid camera')
    ray=_vector(point,3)-cam[:3,3]
    z=ray@cam[:3,:3]
    angular=np.arctan2(z[:2],z[2])
    behind=z[2]<=.015
    pixel=None
    margin=-1.
    if not behind:
        pixel=(k@z)[:2]/z[2]
        lo=np.minimum(pixel,size-pixel)-np.diag(k)[:2]*radius/z[2]
        margin=float(np.min(lo/size))
    blocked=False
    for center,width in occluders:
        a=_vector(center,3)-cam[:3,3]
        f=float(a@ray)/max(1.e-9,float(ray@ray))
        if .04<f<.99 and np.linalg.norm(a-ray*f)<width+.35*f*radius:blocked=True
    state='behind' if behind else 'outside' if margin<0 else 'occluded' if blocked else 'clear'
    return dict(state=state,pixel=None if pixel is None else pixel.tolist(),
                margin=margin,offset_rad=angular.tolist(),optical_depth_m=float(z[2]))


def plan_viewpoint(*, bearing_rad=None, pitch_rad=0., previous=(), side=1, limits=(1.32,.26)):
    """Propose distinct viewing cones around a last measured bearing. No dithering."""
    limit=_vector(limits,2)
    if min(limit)<=0:raise ValueError('empty angle range')
    prior=[_vector(x,2) for x in previous]
    if bearing_rad is None:
        bearing_rad=0.
    centre=_vector([bearing_rad,pitch_rad],2)
    sign=1 if side>=0 else -1
    directions=[(0.,0.),(.46*sign,-.1),(-.48*sign,.13),(.82*sign,.10),(-.86*sign,-.15)]
    angles=[]
    for step in directions:
        candidate=np.clip(centre+step,-limit,limit)
        if all(np.linalg.norm(candidate-q)> .245 for q in prior+angles):
            angles.append(candidate)
    return [q.tolist() for q in angles]


def clear_occlusion(origin,target,hand,*,right=True,gap=.115):
    """Shortest outward clearance perpendicular to a visible ray, not toward the workpiece."""
    o,g,h=(_vector(x,3) for x in (origin,target,hand))
    ray=g-o
    if np.linalg.norm(ray)<.04 or not 0<gap<=.25:raise ValueError('invalid ray or clearance')
    lateral=np.cross([0.,0.,1.],ray)
    if np.linalg.norm(lateral)<1.e-6:raise ValueError('missing lateral direction')
    lateral/=np.linalg.norm(lateral)
    if right:lateral*=-1
    moved=np.clip(gap-(h-g)@lateral,.075,.16)
    x=h+moved*lateral
    x[2]=max(h[2]+.045,g[2]+.083)
    return x.tolist()


def relocalize(points,anchors,*,calibration=None,tolerance=.095):
    """Calibrate using only this exposure's sensor/encoder pairs or one rigid prior."""
    if not 0<tolerance<=.2:raise ValueError('bad alignment bound')
    errors=[_vector(a,3)-_vector(b,3) for a,b in anchors]
    good=[u for u in errors if max(abs(u))<=tolerance]
    if good and np.max(np.ptp(np.stack(good),axis=0))>.036:
        good=[]
    if not good and calibration is None:return dict(source='unknown',positions={},bias=None)
    offset=sum(good)/len(good) if good else _vector(calibration,3)
    return dict(source='current' if good else 'rig',bias=offset.tolist(),
                positions={k:(_vector(v,3)-offset).tolist() for k,v in points.items()})


def assess_interaction(*,opposition=None,rise_m=None,relative_error_m=None,travel_m=.07):
    """Combine visual evidence and encoder opposition without claiming a measured force."""
    for v in (opposition,rise_m,relative_error_m,travel_m):
        if v is not None and not math.isfinite(v):raise ValueError('invalid interaction')
    if travel_m<=0:raise ValueError('nonpositive travel')
    engaged=opposition is not None and opposition>=.014
    if rise_m is not None and rise_m<.32*travel_m:
        state='not_lifted'
    elif relative_error_m is not None and relative_error_m>.045:
        state='slip' if engaged else 'separated'
    elif rise_m is not None and rise_m>.55*travel_m:
        state='lift_seen'
    elif engaged:
        state='encoder_only'
    else:
        state='unknown'
    return dict(state=state,opposition=engaged,confirmed=state=='lift_seen')


def plan_recovery(*,visible=True,occluded=False,hand_seen=True,held=None,
                  contact_lost=False,reachable=True,stable=True,achieved=False):
    """A proposal only. Caller owns action choice, safety checks, and attempt budget."""
    if not stable:return 'stabilize'
    if achieved:return 'complete'
    if contact_lost:return 'reacquire_contact'
    if occluded and held is not True:return 'clear_occlusion'
    if not visible or not hand_seen:return 'reframe'
    if not reachable:return 'reposition'
    if held is False:return 'reacquire'
    return 'continue'


def assess_adjustment(previous_xy_m, remaining_xy_m, measured_delta_xy_m, *,
                      stable, fresh, gained_landmark=False, resolution_m=.05,
                      goal_uncertainty_m=.15):
    """Evidence for a *further* approach. Residuals share one horizontal frame.

    A new observation of a formerly missing workpiece can change the goal.
    Otherwise the measured motion and decreasing error must agree. Returning
    a proposal never initiates a step, a capture or a retry.
    """
    if any(type(v) is not bool for v in (stable, fresh, gained_landmark)):
        raise ValueError('expected observed support, registration and visibility flags')
    before, after, delta=(_vector(v,2) for v in
                          (previous_xy_m, remaining_xy_m, measured_delta_xy_m))
    if not (0 < resolution_m <= goal_uncertainty_m < 2.):
        raise ValueError('expected the measurement and arrival uncertainty in metres')
    old, residual, distance=(float(np.linalg.norm(a)) for a in (before, after, delta))
    gain=old-residual
    forward=float(delta @ before)/max(old,1.e-9)
    if not stable:
        why='support_not_established'
    elif distance<=resolution_m:
        why='no_material_motion'
    elif residual<=goal_uncertainty_m:
        why='within_arrival_uncertainty'
    elif not fresh:
        why='new_evidence_required'
    elif gained_landmark:
        why='new_landmark'
    elif forward<=resolution_m or gain<=resolution_m:
        why='no_measured_progress'
    elif before @ after < -.25*old*residual:
        why='would_reverse'
    else:
        why='progress_with_residual'
    return dict(reposition=why in ('new_landmark','progress_with_residual'),
                reason=why,remaining_m=residual,progress_m=gain,
                travelled_m=distance,projected_m=forward)


def support_margin(points_m, com_m, velocity_xy_m_s):
    """Signed distances to a convex support hull. A geometric estimate only.

    All inputs must be expressed in the same gravity-aligned frame. Supply
    support points on loaded feet, not every foot in a kinematic chain.
    """
    points=np.asarray(points_m,dtype=float)
    if (points.ndim!=2 or points.shape[1]!=3 or not 3<=len(points)<=256
            or not np.isfinite(points).all()):
        raise ValueError('expected finite XYZ support points')
    c=_vector(com_m,3)
    v=_vector(velocity_xy_m_s,2)
    height=float(c[2]-np.mean(points[:,2]))
    if not 0.<height<5.:raise ValueError('centre of mass must be above the support plane')
    xy=sorted(set(map(tuple,points[:,:2])))
    def hull(sequence):
        stack=[]
        for p in sequence:
            while len(stack)>=2:
                a,b=stack[-2:]
                if (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])>1.e-12:break
                stack.pop()
            stack.append(p)
        return stack[:-1]
    pts=np.array(hull(xy)+hull(reversed(xy)))
    if len(pts)<3:raise ValueError('support points are collinear')
    edges=np.roll(pts,-1,axis=0)-pts
    normals=np.column_stack((-edges[:,1],edges[:,0]))
    normals/=np.linalg.norm(normals,axis=1)[:,None]
    def margin(x):return float(np.min(np.sum(normals*(x-pts),axis=1)))
    capture=c[:2]+v*math.sqrt(height/9.81)
    return dict(com_margin_m=margin(c[:2]),capture_margin_m=margin(capture),
                capture_xy_m=capture.tolist(),height_m=height)


@dataclass
class Corrections:
    """Monotone ledger for finite, meaningful recovery actions inside one program.

    The demonstration is a soft reference. Only repetition and ungrounded
    corrections are rejected here. The caller decides whether to continue.
    """
    events:list=field(default_factory=list)
    limit:int=6
    per_goal:int=2
    used:dict=field(default_factory=dict)
    total:int=0

    def request(self,goal,action,*,at,why,limit=None):
        cap=self.per_goal if limit is None else min(self.limit,limit)
        count=self.used.get(goal,0)
        if action in ('continue','complete') or count>=cap or self.total>=self.limit:
            return None
        self.total+=1
        self.used[goal]=count+1
        tag=f'recovery_{self.total}'
        self.events.append(dict(type='recovery',id=tag,goal=goal,proposal=action,
                                evidence=why,start_s=float(at),count=count+1))
        return tag

    def result(self,tag,*,at,observed):
        row=next(v for v in self.events if v.get('id')==tag)
        if 'end_s' in row or at<row['start_s']:raise ValueError('invalid recovery interval')
        row.update(end_s=float(at),observed=observed)


def ledger(r):
    if not hasattr(r,'corrections'):r.corrections=Corrections(r.events)
    return r.corrections

