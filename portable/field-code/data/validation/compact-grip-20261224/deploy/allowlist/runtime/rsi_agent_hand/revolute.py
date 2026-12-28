"""Axial access to a small rotating part. Everything is in the observed object frame."""
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation

from . import FINGERS
from .common import require,unit
from .proposals import Proposal


def turning(request):
    return (request["grasp_type"] in ("tip_pinch","tripod") and
            request["contact_intent"].get("role")=="turn" and
            "rotation_axis_object" in request.get("continuation",{}))


def pad_axes(points,opposed):
    x=unit(points[0]-points[opposed].mean(0))
    y=points[opposed[-1]]-points[opposed[0]]
    if len(opposed)==1:y=points[2]-points[1]
    z=unit(np.cross(x,y))
    if z@points[0]>0:z=-z
    return np.array([x,np.cross(z,x),z])


def axial(hand,scene,request,anchors,specified,center,radius,hint,length):
    """Place opposing pads on the outside wall with room for the requested stroke."""
    step=request["continuation"]
    z=np.array(step["rotation_axis_object"],float)
    if z@scene.up<0:z=-z
    toward=scene.shoulder-center
    out=unit(toward-(toward@z)*z)
    if np.linalg.norm(out)<.9:out=unit(np.cross(z,np.eye(3)[abs(z).argmin()]))
    desired=step["rotation_rad"]*np.dot(z,step["rotation_axis_object"])
    profile=hand.profile
    # Form the two-dimensional section orthogonal to the registered spindle.
    # Restrict this generating family to circular patches with a known axis.
    require(radius>1e-4,"zero_turn_radius")
    opposed=sorted({FINGERS.index(a.digit) for a in anchors if a.required and a.digit in FINGERS[1:]})
    active=[0,*opposed]
    s=1 if hand.side=="right" else -1
    twists=[0.,.42,.84,-.42,1.26,-.84,.21,.63,1.05,1.47,-.21,-.63,1.68,-1.05,1.89,2.1]
    for j in range(request["budget"]["starts"]):
        q=profile.lower.copy()
        q[0]=profile.upper[0]*(.76+.05*((j//2)%3-1))
        q[1]=np.clip(.77-1.15*radius/length,.18,.8)
        for d in sorted(set(opposed+[1,2])):
            q[d+1]=np.clip(.60-.76*radius/length+.06*(d-1),.13,.78)
        if specified is not None:q=specified.copy()
        hand.fk(q)
        points=hand.pads()[0]
        A=pad_axes(points,opposed)
        az=s*twists[j%len(twists)]-.5*np.clip(desired,-1.6,1.6)
        u=Rotation.from_rotvec(az*z).apply(out)
        if j==0 and "grip_reference" in request and hint is not None:
            test=hint@A[0]
            if abs(test@z)<.98:u=unit(test-z*(test@z))
        v=np.cross(z,u)
        R=np.column_stack([u,v,z])@A
        normal={0:u}
        for d in opposed:
            # Spread the fingers along the circumference, based on the
            # measured distance between their pads, not on a fixed angle.
            lateral=(points[d]-points[opposed].mean(0))@A[1]
            sine=np.clip(lateral/(radius+.0045),-.86,.86)
            normal[d]=v*sine-u*np.sqrt(1-sine**2)
        targets={d:radius*normal[d] for d in active}
        focus=np.mean([points[d]-R.T@targets[d] for d in active],0)
        for k in range(1,5):
            if k not in active and specified is None:q[k+1]=.02
        local=deepcopy(anchors)
        for a in local:
            if not a.required or a.local is not None:continue
            d=FINGERS.index(a.digit)
            if d not in targets:continue
            if not set(a.spec)&{"point_object_m","normal_object","region"}:
                a.spec.update(point_object_m=(center+targets[d]).tolist(),normal_object=normal[d].tolist())
                a.spec.setdefault("tolerance_m",.0058)
                a.spec.setdefault("angular_tolerance_rad",.8)
        yield Proposal(request["grasp_type"],center,R,focus,q,local,hint,j,z,.34)


def opening(hand,prop,q):
    target=q.copy()
    for a in prop.anchors:
        if not a.required:continue
        if a.digit=="thumb":
            target[1]-=.15
        else:
            target[FINGERS.index(a.digit)+1]-=.13
    return np.clip(target,hand.profile.lower,hand.profile.upper)
