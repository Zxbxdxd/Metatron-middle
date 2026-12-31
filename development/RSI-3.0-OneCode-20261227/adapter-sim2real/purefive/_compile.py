"""Original definitions from native/chair/rsi_chair_push/motion_direct.py, with local imports."""
import numpy as np
from . import motion_reference as motion
from . import motion_binding as binding
from .motion_binding import SIDES
from .metatron_walk import Reference
from .encoder import freeze
from .planning import compile_declared

def watching_only(p,args,side):
    """A relative move may repeat the preceding observed identity as a
    tracking label. Never turn it back into a registered pose or a grip.
    """
    watch=getattr(p,"motion_last_watch",{}).get(side)
    name=args["hands"][side]["object_id"]
    if not watch or args.get("pair_id") or not getattr(p,"frame",None):return False
    if (watch["object_id"]!=name or watch["branch"]!=p.motion_branch or
        watch["after_tick"]!=p.actions or watch["frame_id"]!=p.frame or
        args.get("frame_id")!=p.frame or args["state_id"]!=binding.state_id(p) or
        getattr(p,"motion_watch",{}).get(side)!=name):return False
    if (getattr(p,"latest",None)or{}).get("stale")is not True:return False
    if any(h["mode"]in ("carry","region") or h.get("grip_id")for h in args["hands"].values()):return False
    # Only offsets relative to current measured effectors can repeat a
    # historical label. A pivot, candidate or object frame still needs its
    # proper current binding. This never dispatches anything by itself.
    allowed={"frame","delta_m","rotvec","joints_rad","interval","finger_interval"}
    for w in args["segments"]:
        for s in SIDES:
            goal=w.get(s,{})
            if set(goal)-allowed or goal.get("frame","world")not in ("world","base","chest","palm"):return False
    return True

def build(p,args,snap=None):
    if snap is None:snap=binding.snapshot(p)
    candidates={}
    continued=[]
    if args.get("pair_id"):
        pair=p.motion_pairs.get(args["pair_id"])
        if pair is None or pair["frame_id"]!=p.frame:raise ValueError("expired_pair")
    else:pair=None
    for side in SIDES:
        role=args["hands"][side]
        if role["mode"]=="move" and role.get("object_id"):
            if args.get("frame_id")!=getattr(p,"frame",None) or role["object_id"] not in snap["objects"]:
                if not watching_only(p,args,side):raise ValueError("declared_target_needs_current_registration")
                continued.append(side)
        if role["mode"] in ("carry","region"):
            h=p.motion_holds.get(side)
            if not h or h["grip_id"]!=role.get("grip_id") or h["object_id"]!=role.get("object_id") or h["frame_id"]!=p.frame:
                raise ValueError("different_grip_relation")
        for segment in args["segments"]:
            x=segment.get(side) or {}
            if x.get("candidate"):
                cid=x["candidate"]
                candidates[cid]=binding.candidate(p,cid,side)
                if role.get("object_id") and candidates[cid]["object_id"]!=role["object_id"]:
                    raise ValueError("declared_object_differs_from_candidate")
            if x.get("frame") in snap["objects"] and args.get("frame_id")!=p.frame:
                raise ValueError("explicit_object_frame_required")
        if pair:
            requested=pair["bindings"][side]
            ids={x.get(side,{}).get("candidate") for x in args["segments"]}-{None}
            if requested["source"]=="current_candidate" and ids!={requested["candidate"]}:
                raise ValueError("changed_pair_candidate")
            if requested["source"]=="free" and (ids or role["mode"] in ("carry","region")):
                raise ValueError("unbound_pair_role_changed")
            if requested["source"] in ("measured_hold","observed_relation") and (role["mode"] not in ("carry","region")
                    or role.get("grip_id")!=requested["grip_id"]):
                raise ValueError("changed_measured_side")
    if candidates and args.get("frame_id")!=p.frame:raise ValueError("missing_candidate_frame")
    line=compile_declared(motion,args,snap,candidates)
    line.observer_labels_only=continued
    return line

class NativeInput(Reference):
    def at(self,index):
        segment=int(self.segments[index])
        return segment,index-int(self.offsets[segment-1])

    def schedule(self,walking,land,swings=2):
        # R1 requires both palm-arc streams even for a grasped object. FK11
        # uses held to route only the requested input correction channels.
        self.transfers=swings if walking else 0
        self.held=self.walk_slots if walking else ()
        self.land=land if walking else self.n

def ref_for(plan):
    angles=np.unwrap(np.arctan2(plan.arr[:,0,1,0],plan.arr[:,0,0,0]))
    ref=NativeInput(plan.arr[:,:,:3,3],plan.arr[:,:,:3,:3],angles,plan.N,(),0)
    ref.walk_slots=tuple(s for s in SIDES if plan.strategy[s]["mode"] in ("carry","region"))
    ref.segments=plan.segment
    ref.offsets=tuple(k[0] for k in plan.knots)
    ref.correct=()
    ref.feedback_start={}
    ref.contact_local=np.zeros((2,3))
    ref.unified=True
    ref.transition=None
    return ref

def sealed_reference(line,floor):
    ref=ref_for(line)
    freeze(ref,floor,ref.walk_slots)
    return ref

from . import support

def current_metric(w,history):
    sample=support.read_policy_input(w)
    history.append((sample["time"],sample["com"][:2].copy()))
    if len(history)<4:return None
    dt=history[-1][0]-history[0][0]
    if dt<=0:return None
    velocity=(history[-1][1]-history[0][1])/dt
    forecast=support.forecast(sample,velocity)
    if not forecast:return None
    return dict(margin_mm=forecast["min_mm"],tilt_deg=forecast["tilt_deg"],
         projections=np.stack((sample["com"][:2],forecast["point_xy_m"])),soles=sample["soles"],
         edge_xy=forecast["edge_direction"],limiter=forecast["limiter"],
         speed_m_s=float(np.linalg.norm(velocity)),measured_feet=sample["feet"])

def adapt(line,ref,w,i,history):
    f=line.feet
    # Record the same pre-tick kinematics before, inside and after the
    # requested window. No contact signal or stance decision outside it.
    metric=current_metric(w,history)
    ref.measured_projection=np.zeros(7,dtype=float)
    if metric:
        ref.measured_projection[:]=[1.,metric["margin_mm"],metric["tilt_deg"],metric["speed_m_s"],
            *list(line.axes.T@metric["edge_xy"]),float(metric["limiter"]=="capture")]
    if f["mode"]!="adaptive" or line.chosen is not None or not any(line.orders):return None
    if not metric or not round(f["start_s"]*50)<=i<=round(f["latest_s"]*50):return None
    projected=line.landing_changes(metric["measured_feet"])
    chosen,margins=motion.support_choice(metric,projected,f,support.reserve)
    if chosen is not None:
        line.activate(chosen,i)
    return dict(tick=i,selected=chosen,predicted_mm=margins,
        evaluated_from_measured_xy_m=[x.round(7).tolist()for x in projected] if margins else [],
        reason="selected" if chosen is not None else ("no_gain" if margins else "within_requested_range"),
        **{k:metric[k] for k in ("margin_mm","tilt_deg","speed_m_s")})
