"""Surface, hand and intention to multi-start contact hypotheses."""
from dataclasses import dataclass,field
import numpy as np
from scipy.spatial.transform import Rotation
from . import FINGERS
from .common import Rejection,require,unit,vector
from .intent import DIGITS


def basis(up,forward,side):
    y=unit(up)*(1 if side=="right" else -1)
    x=unit(np.cross(y,forward))
    require(np.linalg.norm(x)>.99,"undefined_grip_axes")
    return np.column_stack([x,y,np.cross(x,y)])


def reference(scene,ref,side,direction):
    if ref is None:
        return basis(scene.up,direction,side)
    require(isinstance(ref,dict),"grip_reference")
    if "preset" in ref:
        require(ref["preset"] in ("free","backhand","forehand") and
                "palm_normal" not in ref and "wrist_to_knuckles" not in ref,"choose_one_reference")
        if ref["preset"]=="free":return None
        return basis(scene.up if ref["preset"]=="forehand" else -scene.up,direction,side)
    frame=ref.get("frame","pelvis")
    require(frame in ("pelvis","object","world") and "palm_normal" in ref and "wrist_to_knuckles" in ref,
            "two_reference_axes")
    to_world=Rotation.from_euler("z",scene.pelvis_yaw).as_matrix()
    r={"pelvis":to_world,"world":np.eye(3),"object":scene.world[:3,:3]}[frame]
    if ref.get("source_side",side)!=side:
        require(ref.get("source_side") in ("right","left"),"source_side")
        r=to_world@np.diag([1,-1,1])@to_world.T@r
    x=unit(scene.world[:3,:3].T@r@vector(ref["palm_normal"]))
    z=unit(scene.world[:3,:3].T@r@vector(ref["wrist_to_knuckles"]))
    require(np.linalg.norm(np.cross(x,z))>.1,"nonparallel_hand_axes")
    y=unit(np.cross(z,x))
    return np.column_stack((x,y,np.cross(x,y)))


def surface_ids(hand,digit,surface):
    subset=np.where(hand.digits==DIGITS.index(digit))[0]
    if surface=="pad":subset=[i for i in subset if "_touch_" in hand.links[i]]
    if surface=="distal":subset=[i for i in subset if "_touch_" in hand.links[i] or "_distal_" in hand.links[i]]
    if surface=="proximal":subset=[i for i in subset if "_proximal_" in hand.links[i]]
    return np.array(subset,int)


@dataclass
class Anchor:
    digit:str
    ids:np.ndarray
    required:bool
    weight:float
    spec:dict=field(default_factory=dict)
    local:dict|None=None


@dataclass
class Proposal:
    family:str
    center:np.ndarray
    basis:np.ndarray
    focus:np.ndarray
    q:np.ndarray
    anchors:list
    hint:np.ndarray|None
    offset_index:int
    approach:np.ndarray
    minimum_opposition:float


def assignments(hand, request):
    ci=request["contact_intent"]
    family=request["grasp_type"]
    specific=list(ci.get("required",[]))
    initial=None
    annotations=[]
    if "contact_template" in request:
        initial,annotations=hand.parse_template(request["contact_template"])
    if "contact_point_ids" in request:
        ids=request["contact_point_ids"]
        require(isinstance(ids,list) and ids and len(set(ids))==len(ids)
                and all(pid in hand.ids for pid in ids),"unmapped_hand_point_id",
                hand_contact_ids=hand.ids)
        for name in ids:
            digit=name.split(".")[0]
            specific.append(dict(digit=digit,surface="palm" if digit=="palm" else "pad"))
    banned={v["digit"] for v in ci.get("forbidden",[]) if v.get("surface","any")=="any"
            and not (set(v)&{"region","point_object_m","normal_object","distal_direction_object"})}
    named=[i["digit"] for i in specific]+[a["digit"] for a in annotations]
    selected=list(dict.fromkeys(named))
    allowed_only={a["digit"] for a in ci.get("allowed",[])}
    for item in ci.get("preferred",[]):
        if item["digit"] not in selected and item["digit"] not in banned:
            selected.append(item["digit"])
    anchors=[]
    def add(digit,required,weight,contact=None,local=None):
        spec=contact or {}
        surf=spec.get("surface","any")
        ids=surface_ids(hand,digit,surf) if local is None else np.array([hand.index[local["link"]]])
        require(len(ids)>0 and digit not in banned,"no_permitted_contact","no_solution",finger=digit,
                adjustable=["surface","forbidden"])
        anchors.append(Anchor(digit,ids,required,weight,spec,local))
    for item in specific:add(item["digit"],True,1.,item)
    for point in annotations:add(point["digit"],True,1.,local=point)
    required_count={"tip_pinch":1,"tripod":2,"power_wrap":2,"plate_rim":2,"hook":2}[family]
    # In an unconstrained power wrap, start at the two central fingers.
    # They bracket the centre of the palm and can share gravity without
    # turning a preference for the outermost finger into a hard constraint.
    default_order=("middle","ring","index","pinky") if family=="power_wrap" else FINGERS[1:]
    order=[d for d in dict.fromkeys([*selected,*default_order]) if d not in banned and d in FINGERS[1:]]
    require(len(order)>=required_count,"insufficient_available_digits","no_solution",
            adjustable=["grasp_type","forbidden"],available=order)
    if family!="hook" and "thumb" not in named:
        require("thumb" not in banned,"thumb_required_for_opposition","no_solution",finger="thumb",
                adjustable=["grasp_type","forbidden"])
        selected.insert(0,"thumb")
    needed=(["thumb"] if family!="hook" else [])+order[:required_count]
    if family in ("tip_pinch","tripod"):
        require(set(named)<=set(needed),"too_many_required_digits","no_solution",adjustable=["grasp_type"])
    extras={"power_wrap":order+["palm"],"plate_rim":order,"hook":order[:3],"tip_pinch":[],"tripod":[]}
    for digit in dict.fromkeys([*needed,*extras[family]]):
        if digit in banned or digit in named:continue
        spec=next((a for a in ci.get("preferred",[]) if a["digit"]==digit),None)
        if not spec:
            surf="pad" if family in ("tip_pinch","tripod") else ("palm" if digit=="palm" else "any")
            spec={"surface":surf,"digit":digit}
        add(digit,digit in needed,1. if digit in needed else (.42 if digit=="palm" else .75),spec)
    for item in ci.get("preferred",[]):
        if item["digit"] not in banned and not any(a.spec==item for a in anchors):
            add(item["digit"],False,.32,item)
    # Allowed contacts may assist but never replace a required digit.
    for digit in sorted(allowed_only-set(a.digit for a in anchors)-banned):
        add(digit,False,.12,next(a for a in ci["allowed"] if a["digit"]==digit))
    return anchors,initial


def proposals(hand,scene,request):
    """Interleave preferred starts with independent geometry starts.

    Keep the same budget even when a suggestion is impossible. The first
    start is neutral. Score the preference on every solution, including
    solutions that found it without the bias. A required point is never
    altered. Preserve a unique index for later explicit edits.
    """
    ci=request["contact_intent"]
    if not ci.get("preferred") and not ci.get("allowed"):
        yield from _starts(hand,scene,request)
        return
    neutral={**request,"contact_intent":{k:v for k,v in ci.items() if k not in ("preferred","allowed")}}
    unbiased=_starts(hand,scene,neutral)
    preferred=_starts(hand,scene,request)
    for i in range(request["budget"]["starts"]):
        prop=None
        if preferred is not None and i%2:
            try:prop=next(preferred,None)
            except Rejection as exc:
                if exc.status!="no_solution":raise
                preferred=None
        if prop is None:
            prop=next(unbiased,None)
        if prop is None:break
        prop.offset_index=i
        yield prop


def _starts(hand,scene,request):
    surface=scene.surface
    region=request.get("object_region")
    center,r,b=surface.section(region)
    span=b[1]-b[0]
    fam=request["grasp_type"]
    up=scene.up
    forward=center-scene.shoulder
    forward=unit(forward-up*(up@forward))
    if np.linalg.norm(forward)<.9:forward=scene.world[0,:3]
    if np.linalg.norm(np.cross(forward,up))<.1:forward=scene.world[1,:3]
    side=hand.side
    sign=1. if side=="right" else -1.
    hint=reference(scene,request.get("grip_reference"),side,forward)
    anchors,specified=assignments(hand,request)
    count=request["budget"]["starts"]
    rng=np.random.default_rng(request["seed"])
    p=hand.profile
    current=p.vector(scene.command_rad)
    hand.fk(p.lower)
    knuckles=hand.data.xpos[[hand.model.body(f"{side}_{f}_proximal_link").id for f in FINGERS[1:]]]
    root=np.mean(knuckles,0)
    pad,_,_,_=hand.pads()
    length=float(np.mean(np.linalg.norm(pad[1:]-knuckles,axis=1)))
    from .revolute import turning,axial
    if fam=="power_wrap" and region and not turning(request):
        from .top_edge import patch_for,starts
        edge=patch_for(surface,region)
        if edge:
            yield from starts(hand,scene,request,edge,anchors,specified,hint,root,length)
            return
    if turning(request):
        yield from axial(hand,scene,request,anchors,specified,center,r,hint,length)
        return
    thumb_length=float(np.linalg.norm(pad[0]-hand.data.xpos[hand.model.body(f"{side}_thumb_metacarpal_link").id]))
    initial=p.lower.copy()
    initial[0]=.75*p.upper[0]
    initial[1]=np.clip(.22+(.03-r)*7.,.07,.4)
    initial[2:]=np.clip(np.arctan2(length-r,length+r),.14,.86)
    preferred=basis(up,forward,side)
    if request.get("palm_down"):
        preferred=np.column_stack([-up,np.cross(forward,-up),forward])
    if fam=="hook":
        patch=surface.regions.get(region,{})
        opening=patch.get("opening_m")
        require(opening is not None,"opening_unobserved","no_solution",finger="index",adjustable=["object_region"])
        required=float(np.min(np.ptp(hand.meshes[hand.index[f"{side}_index_touch_link"]],axis=0))+.004)
        require(opening>=required,"hook_opening_too_small","no_solution",finger="index",
                minimum_residual_m=required-opening,adjustable=["object_region"])
        # A hooked finger must curl behind the bar. Its hinge is parallel to
        # the bar, palm opening transverse to the required pulling direction.
        from .hook import aperture
        along,forward,_,center,r=aperture(scene,request)
        preferred=basis(along,forward,side)
    if fam=="plate_rim":
        # Opposed thumb above and fingers below the outside lip.
        require(scene.support_planes,"rim_lower_clearance_unknown","no_solution",finger="index",
                adjustable=["object_region","support_observation"])
        # A broad region or a plate's complete height need not equal the
        # thickness at the lip. The meridian checks both actual face levels.
        thickness=surface.regions.get(region,{}).get("thickness_m")
        if thickness is None and surface.meridian is None:thickness=span[2]
        if thickness is not None:
            require(0<thickness<length,"rim_too_thick","no_solution",finger="thumb",
                    minimum_residual_m=float(thickness-length),adjustable=["object_region"])
        if surface.meridian is not None:
            from .rim import edge
            yield from edge(hand,scene,request,anchors,specified,hint,length)
            return
        if surface.kind=="lathe":r=surface.radius
    if fam=="power_wrap" and min(span[:2])>length*2.2 and not region:
        raise Rejection("no_solution","opening_span",finger="thumb",
                        minimum_residual_m=float(min(span[:2])-length*2.2),adjustable=["object_region","grasp_type"])
    # Azimuth relative to measured shoulder, not a saved grasp angle.
    yaw_offsets=[-.48,-.15,-.8,.16,-1.13,.44,-.62,-.27,-.96,.74]
    for j in range(count):
        az=yaw_offsets[j%len(yaw_offsets)]*sign
        if j>=len(yaw_offsets):
            az=float(rng.uniform(-1.45,1.45))
        R=Rotation.from_rotvec(az*up).as_matrix()@preferred
        if j==0 and hint is not None and "grip_reference" in request:
            R=hint.copy()
        if j==1 and "grip_reference" in request and hint is not None:
            R=Rotation.from_rotvec(az*up).as_matrix()@hint
        if j%10==9 and not request.get("palm_down"):
            R=R@np.diag([-1.,-1.,1.])
        c=center.copy()
        depth=[.99,.88,1.06,.93,1.03][j%5]
        depth=depth if j<10 else rng.uniform(.78,1.14)
        ybias=sign*length*[.03,-.02,.12,.08,-.06][j%5]
        # Reference of the grasped volume in the hand frame is derived from
        # knuckle locations, thumb reach and observed cross-section.
        focus=np.array([r+length*(.15 if j%2 else .22),ybias,root[2]*depth])
        q=initial.copy()
        if fam in ("tip_pinch","tripod"):
            focus=np.array([thumb_length*.79, sign*length*.39,root[2]+max(.55*length-r*.65,0)])
            q[0]=p.upper[0]*(.65+.05*(j%4))
            q[1]=np.clip(.63-r*9.,.12,.65)
            q[2:]=np.clip(.52-r*7.,.12,.47)
            for i,f in enumerate(FINGERS[1:],start=2):
                if not any(a.digit==f and a.required for a in anchors):q[i]=.02
            if j%3==2:
                R=np.column_stack([R[:,0],np.cross(-up,R[:,0]),-up]) if abs(R[:,0]@up)<1e-5 else R
        elif fam=="hook":
            az=(0.,-.21,.2,-.36,.39,.08,-.1)[j%7]*sign
            R=Rotation.from_rotvec(az*along).as_matrix()@preferred
            q[:2]=[.25,.04]
            q[2:]=np.clip(.82+(r-.012)*-5+.09*((j%4)-1),.48,1.15)
            focus=np.array([r+length*.22,sign*length*.16,root[2]+length*(.03+.055*((j%5)-1))])
        elif fam=="plate_rim":
            inward=unit(R[:,2]-up*(R[:,2]@up))
            if np.linalg.norm(inward)<.8:inward=forward
            if not region:
                c=center-inward*(r-min(r*.18,length*.30))
                c[2]=b[1,2]-.25*span[2]
            R=np.column_stack([up,np.cross(inward,up),inward])
            focus=np.array([length*.52,sign*length*.38,root[2]*1.05])
            q[:2]=[1.,.4]
        if specified is not None:q=specified.copy()
        elif j%7==6:q=.7*q+.3*current
        q=np.clip(q,p.lower,p.upper)
        yield Proposal(fam,c,R,focus,q,anchors,hint,j,-R[:,0],.05 if fam=="power_wrap" else .28)
