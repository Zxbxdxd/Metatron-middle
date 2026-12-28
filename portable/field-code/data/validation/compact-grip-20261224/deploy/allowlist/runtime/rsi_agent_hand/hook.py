"""Registered bar, panel aperture and one-axis hook loading checks."""
from __future__ import annotations

import numpy as np

from .common import require, scalar, unit, vector


def aperture(scene,request):
    patch=scene.surface.regions.get(request.get("object_region"))
    require(patch and "opening_m" in patch,"opening_unobserved","no_solution",
            finger="index",adjustable=["object_region"])
    gap=scalar(patch["opening_m"],"opening_m",0.,.5)
    lo,hi=np.array(patch["bounds_object_m"])
    midpoint=.5*(lo+hi)
    shaft=unit(vector(patch.get("axis_object",np.eye(3)[np.argmax(hi-lo)])))
    require(np.linalg.norm(shaft)>.99,"missing_bar_axis")
    if shaft@scene.up<0:shaft=-shaft
    nominal=vector(patch.get("approach_object",midpoint-scene.shoulder))
    forward=unit(nominal-shaft*(shaft@nominal))
    require(np.linalg.norm(forward)>.99,"end_on_hook","no_solution",adjustable=["object_region","stance"])
    cross=unit(np.cross(shaft,forward))
    radii=np.abs(np.vstack([cross,forward]))@(.5*(hi-lo))
    radius=scalar(patch.get("radius_m",float(np.min(.5*(hi-lo)))),"bar_radius",.001,.15)
    require(radius<=float(min(radii))+.0005,"bar_exceeds_bounds")
    return shaft,forward,gap,midpoint,radius


def panel(scene,request,points):
    _,direction,gap,midpoint,radius=aperture(scene,request)
    return gap+radius-((points-midpoint)@direction)


def traction(scene,request,contacts):
    axis,direction,gap,center,r=aperture(scene,request)
    fingers={}
    for row in contacts:
        n=np.array(row["normal_object"])
        if row["digit"] not in ("thumb","palm") and row["required"]:
            fingers[row["digit"]]=float(n@direction)
    require(len(fingers)>=2 and min(fingers.values())>.32,"hook_not_behind_bar","no_solution",
       finger=min(fingers,key=fingers.get,default=None),projections=fingers,adjustable=["object_region","grip_reference"])
    return dict(required_projection=fingers,bar_axis_object=axis.tolist(),draw_axis_object=(-direction).tolist(),
           opening_m=gap,radius_m=r,bar_center_m=center.tolist(),observed_panel_axis="approach_object" in
           scene.surface.regions[request["object_region"]],measured_force_N=None,draw_tested=False)


def entry(hand,scene,request,pose,q):
    """Choose an unloaded curl that can enter from the side behind the lip."""
    shaft,forward,gap,center,radius=aperture(scene,request)
    across=unit(np.cross(forward,shaft))*(1 if hand.side=="right" else -1)
    hand.fk(q)
    witness=panel(scene,request,hand.support(0)@pose[:3,:3].T+pose[:3,3]).min()
    require(witness>.0008,"insufficient_loaded_hook_aperture","no_solution",
        minimum_residual_m=float(.0008-witness),adjustable=["object_region","stance"])
    extent=radius+.043
    upper=hand.profile.upper
    best=None
    for factor in (.6,.67,.72,.76,.80,.85,.9,.95,.995):
        v=np.clip(q*factor,hand.profile.lower,upper)
        hand.fk(v)
        pts=hand.support(96)@pose[:3,:3].T+pose[:3,3]
        limit=float(panel(scene,request,pts).min())
        if limit<.0016:continue
        # Check sliding into the opening, then an independent dense check
        # reconstructs the actual two-phase wrist and finger commands.
        for dx in (limit-.0016,0.,-.004):
            delta=across*extent+dx*forward
            probes=(pts[None]+np.linspace(0.,1.,13)[:,None,None]*delta).reshape(-1,3)
            dist=scene.surface.sdf(probes,normals=False)[0].reshape(13,-1).min(1)
            if dist.min()<-.00045 or dist[-1]<.001:continue
            cost=min(.004,float(dist[2:].min()))+.22*min(limit,.005)+.006*(1.-factor)
            if best is None or cost>best[0]:best=(cost,delta,v)
    require(best is not None,"hook_entry_or_release_blocked","no_solution",finger="index",
            adjustable=["object_region","grip_reference"])
    edge=pose.copy();edge[:3,3]+=best[1]
    outside=edge.copy();outside[:3,3]-=forward*(radius+gap+.02)
    return outside,edge,best[2]
