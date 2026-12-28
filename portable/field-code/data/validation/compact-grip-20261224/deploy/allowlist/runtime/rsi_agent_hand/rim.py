"""Two-sided access to a registered lip on a supporting plane."""
from copy import deepcopy

import numpy as np
from scipy.spatial.transform import Rotation

from . import FINGERS
from .common import Rejection,require,unit
from .proposals import Proposal,surface_ids
from .revolute import pad_axes


def edge(hand,scene,request,anchors,specified,hint,length):
    m=scene.surface.meridian
    z=np.array([0.,0.,1.])
    require(m is not None and abs(scene.up@z)>.8,"lip_profile_unknown","no_solution",
            finger="index",adjustable=["support_observation","object_region"])
    center=scene.surface.center.copy()
    center[2]=0.
    direction=scene.shoulder-center
    if request.get("object_region"):
        region=scene.surface.regions[request["object_region"]]
        direction=np.mean(region["bounds_object_m"],axis=0)-center
    if np.linalg.norm(direction[:2])<1.e-6:direction=scene.shoulder-center
    direction=unit(direction-z*(z@direction))
    opposed=sorted({FINGERS.index(a.digit) for a in anchors if a.required and a.digit in FINGERS[1:]})
    active=[0,*opposed]
    h=hand.profile
    side=1 if hand.side=="right" else -1
    yield_count=0
    # Reorder the same analytic starts per hand.  All 96 remain available.
    # The ordering contains no object poses, contact coordinates or joint seeds.
    prefix=((12, 22, 93, 87, 3, 51, 0, 57, 30, 71, 81, 37) if hand.side=="right" else (22, 37, 27, 87, 26, 60, 71, 2, 29, 11, 81, 93))
    grid=prefix+tuple(i for i in range(96) if i not in prefix)
    for trial in range(request["budget"]["starts"]):
        j=grid[trial]
        az=side*(0.,.35,-.35,.64,-.62,.16,.86,-.18)[j%8]
        u=Rotation.from_rotvec(az*z).apply(direction)
        depth=min(m.radius*.24,length*(.072,.113,.088,.056,.13)[j%5])
        section=m.at_radius(m.radius-depth)
        if section is None:continue
        levels,n=section
        gap=np.diff(levels)[0]
        if gap<.0005 or gap>length*.68:continue
        a=unit((n[1,0]-n[0,0])*u+(n[1,1]-n[0,1])*z)
        b=unit(u-a*(a@u))
        if b@u<0:b=-b
        if abs(b@u)<.18:continue
        upper=(j%4)<3
        x=a if upper else -a
        tilt=(.035,-.22,.18,-.12,.34)[(j//2)%5]
        x,b=(np.cos(tilt)*x+np.sin(tilt)*b,np.cos(tilt)*b-np.sin(tilt)*x)
        v=np.cross(b,x)
        q=np.zeros(6)
        q[0]=h.upper[0]*(.85+.035*(j%3-1))
        q[1]=np.clip(.71-.58*gap/length,.27,.75)
        q[2:]=(.47,.02,.24,.48)[(j//3)%4]
        for k in opposed:q[k+1]=np.clip(.79-.5*gap/length+.055*(k-1),.34,1.)
        if specified is not None:q=specified.copy()
        hand.fk(q)
        points=hand.pads()[0]
        A=pad_axes(points,opposed)
        R=np.column_stack([x,v,b])@A
        targets={}
        normals={}
        # Offset the opposed faces on the conical wall, using its local normal.
        centre=(m.radius-depth)*u+center+np.mean(levels)*z
        for k in active:
            face=1 if (k==0)==upper else 0
            lateral=0 if k==0 else (points[k]-points[opposed].mean(0))@A[1]
            angle=lateral/(m.radius-depth)
            offset=.32*n[face,0]*gap
            d=depth-offset
            near=m.at_radius(m.radius-d)
            if near is None:near=section;d=depth
            outward=np.cos(angle)*u+np.sin(angle)*v
            targets[k]=center+(m.radius-d)*outward+near[0][face]*z
            normals[k]=near[1][face,0]*outward+near[1][face,1]*z
        focus=np.mean([points[k]-R.T@(targets[k]-centre) for k in active],0)
        local=deepcopy(anchors)
        local=[a for a in local if a.required or a.spec.get("region") or a.spec.get("point_object_m")]
        for item in local:
            if not item.required or item.local is not None or item.digit=="palm":continue
            k=FINGERS.index(item.digit)
            if item.spec.get("surface","any")=="any":
                item.ids=surface_ids(hand,item.digit,"distal")
                item.spec["surface"]="distal"
            if not set(item.spec)&{"point_object_m","region","normal_object"}:
                item.spec.update(point_object_m=targets[k].tolist(),normal_object=normals[k].tolist())
                item.spec.setdefault("tolerance_m",.008)
                item.spec.setdefault("angular_tolerance_rad",.94)
        reserve=unit(u+.42*z)
        yield_count+=1
        yield Proposal("plate_rim",centre,R,focus,q,local,hint,trial,reserve,.23)
    if not yield_count:
        raise Rejection("no_solution","inaccessible_two_sided_rim",finger="index",adjustable=["object_region"])
