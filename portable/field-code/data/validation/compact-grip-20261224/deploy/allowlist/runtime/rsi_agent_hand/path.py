"""Compile and independently check the commanded hand path, including release."""
import numpy as np
from scipy.spatial.transform import Rotation

from . import FINGERS,PHASES
from .catalog import active,check_timing
from .common import Rejection,frame,interpolate,rotation_distance,unit
from .fit import min_id
from .geometry import box_distance
from .proposals import surface_ids


def fail(reason, digit, gap, *, adjustable=None, **details):
    raise Rejection("no_solution", reason, finger=digit,
        minimum_residual_m=float(abs(gap)) if gap is not None else None,
        adjustable=adjustable or ["grasp_type","object_region","grip_reference"],**details)


def touch_test(spec,point,normal,direction,surface):
    if "region" in spec and not surface.contains(spec["region"],point):
        return "contact_outside_region",None
    if "point_object_m" in spec:
        error=np.linalg.norm(point-spec["point_object_m"])
        if error>spec.get("tolerance_m",.006):return "contact_position",float(error)
    tol=spec.get("angular_tolerance_rad",.65)
    for key,v in (("normal_object",normal),("distal_direction_object",direction)):
        if key in spec and (v is None or np.dot(v,spec[key])<np.cos(tol)):
            return key,None
    return None,None


def contacts_at(hand,scene,request,prop,pose,q):
    """Use the full convex mesh of every link to verify all requested contacts."""
    hand.fk(q)
    R,t=pose[:3,:3],pose[:3,3]
    cloud=hand.support(0)@R.T+t
    dist,normals=scene.surface.sdf(cloud)
    ids=hand.samples(0)[1]
    idx=min_id(dist,ids)
    if prop.family=="hook":
        from .bar import witnesses
        near,g,dirs=witnesses(scene.surface,cloud,ids,idx,dist,normals)
        cloud[idx],normals[idx]=near,dirs
    else:g=dist[idx]
    if g.min()<-.00085:
        k=g.argmin()
        fail("object_penetration",hand.parts[k],g[k],link=hand.links[k])
    _,norms,directions,_=hand.pads()
    rows=[]
    groups=[]
    region=request.get("object_region")
    for a in prop.anchors:
        k=a.ids[np.argmin(g[a.ids])]
        i=idx[k]
        gap,n=g[k],normals[i]
        point=cloud[i]-n*gap
        digit=a.digit
        if a.local is not None:
            b=hand.bodies[k]
            r=hand.data.xmat[b].reshape(3,3)
            target=R@(r@a.local["xyz"]+hand.data.xpos[b])+t
            d,normal=scene.surface.sdf(target[None])
            gap,n=d[0],normal[0]
            point=target-gap*n
            if (R@r@a.local["normal"])@n>-.5:
                fail("template_normal_incompatible",digit,gap,adjustable=["contact_template"])
        spec=a.spec
        tol=min(.0019,spec.get("tolerance_m",.0019))
        if gap>tol or gap<-.00085:
            if not a.required:continue
            fail("required_contact_gap",digit,gap,link=hand.links[k],adjustable=["point_object_m","surface","tolerance_m"])
        direction=None if digit=="palm" else R@directions[FINGERS.index(digit)]
        cos=None if digit=="palm" else float(-(R@norms[FINGERS.index(digit)])@n)
        if spec.get("surface")=="pad" and (cos is None or cos<.42 or
                min(g[hand.digits==hand.digits[k]])<gap-.0012):
            if a.required:fail("finger_side_instead_of_pad",digit,gap,pad_alignment=cos)
            continue
        reason,residual=touch_test(spec,point,n,direction,scene.surface)
        if region and not scene.surface.contains(region,point,.0002):reason="outside_requested_patch"
        if reason:
            if a.required:fail(reason,digit,residual,adjustable=["point_object_m","angular_tolerance_rad","region","tolerance_m"])
            continue
        if any(c["link"]==hand.links[k] and not a.required for c in rows):continue
        link=hand.links[k]
        permitted=[hand.links[j] for j in a.ids]
        if a.required:groups.append(permitted)
        rows.append(dict(side=hand.side,digit=digit,link=link,surface=spec.get("surface","any"),
            region=spec.get("region",region),point_object_m=point.tolist(),normal_object=n.tolist(),
            distal_direction_object=None if direction is None else direction.tolist(),pad_alignment=cos,
            active_stages=["grasp","squeeze"],required=bool(a.required),contact_group=permitted,
            tolerance_m=tol,gap_m=float(gap),expected=True))
    if prop.family!="hook":
        normals=np.array([c["normal_object"] for c in rows])
        thumb=[i for i,c in enumerate(rows) if c["digit"]=="thumb"]
        other=[i for i,c in enumerate(rows) if c["digit"] in FINGERS[1:]]
        opposition=float(-np.min(normals[thumb]@normals[other].T)) if thumb and other else -1.
        if opposition<prop.minimum_opposition:
            fail("opposition_unavailable","thumb",None,opposition=opposition)
    else:opposition=None
    return rows,groups,opposition


def preferences(hand,scene,request,rows):
    """Score satisfied preferences without promoting them to touch evidence."""
    marks=[]
    for goal in request["contact_intent"].get("preferred",[]):
        kind=goal.get("surface","any")
        indices=surface_ids(hand,goal["digit"],kind)
        matched=False
        for item in rows:
            if item["digit"]!=goal["digit"] or hand.index[item["link"]] not in indices:continue
            if kind=="pad" and (item["pad_alignment"] or 0.)<.42:continue
            violation,_=touch_test(goal,np.asarray(item["point_object_m"]),item["normal_object"],
                    item["distal_direction_object"],scene.surface)
            if not violation:
                matched=True
                break
        marks.append(matched)
    return marks


def squeeze(hand,pose,q,contacts,role, *, force_N=None):
    """PD equilibrium preload from the virtual work of competing contact normals.

    This is a *target* for an impedance controller. Actual deformation, closure
    and achieved forces depend on the payload and measured tracking.
    """
    hand.fk(q)
    rot=pose[:3,:3]
    profile=hand.profile
    kp=profile.document["controller"]["kp"]
    tau=np.zeros(6)
    others=len({c["digit"] for c in contacts if c["digit"] in FINGERS[1:]})
    nominal=force_N if force_N is not None else (4.1 if role=="stabilize" else 3.3)
    for c in contacts:
        if c["digit"]=="palm":continue
        x=rot.T@(np.array(c["point_object_m"])-pose[:3,3])
        fn=nominal if c["digit"]=="thumb" else nominal/max(1.,others**.58)
        f=-rot.T@np.asarray(c["normal_object"])*fn
        tau+=profile.active_torque(hand.jacobian(x,c["link"]).T@f)
    extra=np.clip(tau,-.55*profile.effort,.55*profile.effort)/kp
    target=np.clip(q+extra,profile.lower,profile.upper)
    target[0]=min(target[0],hand.opposition_limit())
    return target,dict(model="virtual_work_pd",nominal_thumb_N=nominal,
            planned_increment_rad=hand.named(target-q),firmware_calibration=False,measured_N=None)


def row(hand,t,q,stamp):
    return dict(position_in_object_m=t[:3,3].tolist(),
        orientation_in_object_xyzw=Rotation.from_matrix(t[:3,:3]).as_quat().tolist(),
        joints_rad=hand.named(q),time_s=float(stamp))


def stages(hand,scene,request,prop,pose,q,contacts):
    p=hand.profile
    opening=p.lower.copy()
    opening[0]=np.clip(q[0]-.48,0,.84)
    if prop.family=="power_wrap" and request["contact_intent"].get("avoid_regions"):
        # Retain opposition while extending the thumb. A fully abducted
        # thumb can enter the area reserved for the other hand.
        opening[0]=np.clip(q[0]-.18,0.,p.upper[0])
    if prop.family=="hook":opening[0]=min(.20,opening[0])
    pre=pose.copy()
    retreat=-pose[:3,0]
    if prop.family=="plate_rim":
        retreat=-pose[:3,2]
        if scene.surface.meridian is not None:
            from .revolute import opening as spread
            retreat=prop.approach
            opening=spread(hand,prop,q)
    elif prop.family=="hook":
        retreat=unit(-pose[:3,0]-.25*pose[:3,2])
    from .revolute import turning,opening as spread
    if turning(request):
        retreat=prop.approach
        opening=spread(hand,prop,q)
    pre[:3,3]+=retreat*.047
    force=1.55 if prop.family in ("tip_pinch","tripod") else None
    qs,preload=squeeze(hand,pose,q,contacts,request["contact_intent"].get("role","lift"),force_N=force)
    t1=2.
    t2=t1+max(.6,float(np.max(np.abs(q-opening)/p.speed))+.02)
    t3=t2+max(.6,float(np.max(np.abs(qs-q)/p.speed))+.02)
    entering=[row(hand,pre,opening,t1)]
    if prop.family=="hook":
        from .hook import entry
        outside,edge,opening=entry(hand,scene,request,pose,q)
        duration=max(.55,float(np.linalg.norm(outside[:3,3]-edge[:3,3]))/.25)
        entering=[row(hand,outside,opening,t1),row(hand,edge,opening,t1+duration)]
        t2=t1+duration+max(.60,float(np.linalg.norm(edge[:3,3]-pose[:3,3]))/.22)
        t3=t2+max(.6,float(np.max(np.abs(qs-q)/p.speed))+.02)
    return {"pregrasp":entering,"grasp":[row(hand,pose,q,t2)],
            "squeeze":[row(hand,pose,qs,t3)]},preload


def compile_waypoints(candidate,world,clearance,scale):
    """Keep the release's wrist-arrival gate before each finger segment."""
    points=[]
    last=0.
    for phase in PHASES:
        for index,point in enumerate(candidate[phase]):
            pose=world@frame(point)
            if phase=="pregrasp" and index==0 and clearance>0:
                raised=pose.copy()
                raised[2,3]+=clearance
                points.append(dict(world_T_hand=raised,phase="raised_approach",
                                   duration_s=3.*scale,contact_phase=False,joints_rad=point["joints_rad"]))
            duration=point["time_s"]-last
            points.append(dict(world_T_hand=pose,phase=phase if phase!="pregrasp" or index==0 else "grasp",
               duration_s=float(duration*scale),contact_phase=phase!="pregrasp" or index>0,
               joints_rad=point["joints_rad"]))
            last=point["time_s"]
    return points


def preview_path(hand,scene,request,points,contacts):
    """Follow actual order (wrist then fingers), then unload, open and withdraw."""
    check_timing(points,hand.profile)
    ci=request["contact_intent"]
    avoid=ci.get("avoid_regions",[])
    banned=[(a,surface_ids(hand,a["digit"],a.get("surface","any"))) for a in ci.get("forbidden",[])]
    active_links={k for c in contacts for k in c["contact_group"]}
    kinematics=[]
    for phase in PHASES:
        for i,row_data in enumerate(points[phase]):
            t=frame(row_data)
            q=active(hand.profile,row_data["joints_rad"])
            if kinematics:kinematics.append((phase+"/arrival",t,kinematics[-1][-1]))
            kinematics.append((phase+"/fingers",t,q))
    start=kinematics[0]
    kinematics.extend([("unload",kinematics[-1][1],active(hand.profile,points["grasp"][-1]["joints_rad"])),
                       ("open",kinematics[-1][1],start[2])])
    if request["grasp_type"]=="hook":
        from .hook import traction,panel
        mechanical=traction(scene,request,contacts)
    else:mechanical=None
    for item in reversed(points["pregrasp"]):
        kinematics.append(("withdraw",frame(item),active(hand.profile,item["joints_rad"])))
    worst={}
    samples=0
    last=kinematics[0]
    for phase,t,q in kinematics:
        previous,qt=last[1:]
        steps=max(1,int(np.ceil(max(np.linalg.norm(t[:3,3]-previous[:3,3])/.005,
                         rotation_distance(previous,t)/.065,np.max(abs(q-qt))/.08))))
        for j in range(1,steps+1):
            a=j/steps
            pose=interpolate(previous,t,a)
            drive=qt+a*(q-qt)
            pairs=hand.collision_pairs(.00001,drive=drive)
            if pairs:fail("self_collision",pairs[0][0],pairs[0][2],other=pairs[0][1],phase=phase)
            fidelity=0 if j==steps and phase in ("pregrasp/fingers","grasp/arrival","grasp/fingers","squeeze/fingers") else 56
            vertices,ids=hand.samples(fidelity)
            xyz=hand.at(vertices,ids)@pose[:3,:3].T+pose[:3,3]
            samples+=1
            if mechanical is not None:
                gap=panel(scene,request,xyz)
                w=gap.argmin()
                if gap[w]<worst.get("panel",{"gap_m":np.inf})["gap_m"]:
                    worst["panel"]=dict(gap_m=float(gap[w]),stage=phase,link=hand.links[ids[w]],fraction=a)
                if gap[w]<.0005:fail("hook_panel_intersection",hand.parts[ids[w]],gap[w],phase=phase)
            d,n=scene.surface.sdf(xyz,normals=bool(mechanical is not None or banned))
            if mechanical is not None:
                from .bar import witnesses
                near,g,dirs=witnesses(scene.surface,xyz,ids,min_id(d,ids),d,n)
                xyz=np.vstack((xyz,near))
                d=np.r_[d,g];n=np.vstack((n,dirs));ids=np.r_[ids,np.arange(len(near))]
            k=d.argmin()
            link=hand.links[ids[k]]
            bucket="preload" if phase.startswith(("squeeze","unload")) else "target"
            if d[k]<worst.get(bucket,{"gap_m":np.inf})["gap_m"]:
                worst[bucket]=dict(gap_m=float(d[k]),stage=phase,link=link,fraction=a)
            if phase.startswith("pregrasp") and d[k]<.0008:
                fail("early_contact",hand.parts[ids[k]],d[k],phase=phase,link=link)
            if d[k]<-.0009:
                if bucket!="preload" or d[k]<-.007:
                    fail("swept_target_intersection",hand.parts[ids[k]],d[k],phase=phase,link=link)
                for gi in np.unique(ids[d<-.0009]):
                    if hand.links[gi] not in active_links:
                        fail("unplanned_squeeze_contact",hand.parts[gi],d[ids==gi].min(),phase=phase,link=hand.links[gi])
            for item,gids in banned:
                for i in np.flatnonzero((d<.0008)&np.isin(ids,gids)):
                    direction=hand.pads()[2][FINGERS.index(item["digit"])] if item["digit"]!="palm" else None
                    reason,_=touch_test(item,xyz[i]-n[i]*d[i],n[i],None if direction is None else pose[:3,:3]@direction,scene.surface)
                    if not reason:fail("forbidden_contact",item["digit"],d[i],phase=phase,link=hand.links[ids[i]])
            for name in avoid:
                dist,_=box_distance(xyz,scene.surface.regions[name]["bounds_object_m"])
                if dist.min()<.0005:
                    fail("reserved_operating_zone",hand.parts[ids[dist.argmin()]],dist.min(),phase=phase,region=name)
            for name,dist,_ in scene.clearances(xyz):
                i=dist.argmin()
                if dist[i]<worst.get(name,{"gap_m":np.inf})["gap_m"]:
                    worst[name]=dict(gap_m=float(dist[i]),stage=phase,link=hand.links[ids[i]],fraction=a)
                if dist[i]<.0005:
                    fail("support_or_obstacle",hand.parts[ids[i]],dist[i],phase=phase,obstacle=name)
        last=phase,t,q
    return dict(samples=samples,worst_clearance=worst,hook=mechanical, pregrasp_checked=True, opening_checked=True,
                withdrawal_checked=True, full_body="unknown",preload_is_unloaded_command=True,
                sweep="sampled_link_hulls", unchecked=["approach_from_measured_stance","unobserved_geometry"])
