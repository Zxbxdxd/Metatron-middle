"""One time axis for every marker and each Revo2 hand. No solver or simulator."""
from __future__ import annotations
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import math

SIDES=("left","right")
HZ=50
VERSION="rsi-agent-motion/1"
ORDER=("chest","left_ankle","right_ankle","left","right")

def vec(x,n):
    a=np.asarray(x,dtype=float)
    if a.shape!=(n,) or not np.isfinite(a).all():raise ValueError("finite_vector_"+str(n))
    return a

def pose(p,R):
    T=np.eye(4);T[:3,3]=p;T[:3,:3]=R
    return T

def zaxis(angle):return Rot.from_euler("z",angle).as_matrix()
def heading(T):return math.atan2(T[1,0],T[0,0])
def level(T):return pose(T[:3,3],zaxis(heading(T)))
def rotate(v):return Rot.from_rotvec(vec(v,3)).as_matrix()

def phase(x):
    u=np.clip(x,0.,1.)
    return u**3*(10.+u*(-15.+6.*u))

def timing(t,window):
    s,e=vec(window,2)
    if not 0<=s<e<=1:raise ValueError("invalid_normalized_interval")
    return phase((t-s)/(e-s))

def interpolate(a,b,u):
    delta=Rot.from_matrix(b[:3,:3]@a[:3,:3].T).as_rotvec()
    return pose(a[:3,3]+u*(b[:3,3]-a[:3,3]),Rot.from_rotvec(delta*u).as_matrix()@a[:3,:3])

def sweep(goal,start,current,u):
    """Carry the declared local contact around a pivot while the wrist rotates independently."""
    pin=vec(goal["pivot_m"],3)
    local=vec(goal.get("contact_local_m",[0.,0.,0.]),3)
    target=start[:3,3]+start[:3,:3]@local
    along=vec(goal.get("sweep_rotvec",goal["rotvec"]),3)*u
    return (pin+rotate(along)@(target-pin)+u*vec(goal.get("delta_m",[0.,0.,0.]),3)
           -current[:3,:3]@local)

def transform(goal,start,frames,candidates,side):
    out=start.copy()
    ref=goal.get("candidate")
    if ref is not None:
        item=candidates.get(ref)
        if not item or item["side"]!=side:raise ValueError("unbound_or_wrong_hand_candidate")
        if "stage" in goal:
            out=item["poses"][goal["stage"]].copy()
    frame=goal.get("frame","world")
    C=start if frame=="palm" else frames.get(frame)
    if C is None:raise ValueError("unregistered_coordinate_frame")
    if "xyz" in goal:out[:3,3]=C[:3,:3]@vec(goal["xyz"],3)+C[:3,3]
    if "xyzw" in goal:
        q=vec(goal["xyzw"],4)
        if abs(np.linalg.norm(q)-1.)>.003:raise ValueError("unit_xyzw_required")
        out[:3,:3]=C[:3,:3]@Rot.from_quat(q).as_matrix()
    if "rotvec" in goal:
        out[:3,:3]=C[:3,:3]@rotate(goal["rotvec"])@C[:3,:3].T@out[:3,:3]
    if "pivot_m" in goal:
        if (frame!="world" or "xyz" in goal or "xyzw" in goal or ref is not None or "rotvec" not in goal):
            raise ValueError("world_pivot_and_relative_rotation_required")
        out[:3,3]=sweep(goal,start,out,1.)
    elif "sweep_rotvec" in goal or "contact_local_m" in goal:
        raise ValueError("contact_arc_requires_pivot_m")
    elif "delta_m" in goal:out[:3,3]+=C[:3,:3]@vec(goal["delta_m"],3)
    return out

def foot_candidate(option,axes):
    return np.array([axes@vec(option[k+"_m"],2) for k in SIDES])

def swing_order(option,first):
    """Zero translation is planted unless an in-place swing was expressly selected."""
    moved=tuple(k for k in SIDES if np.any(vec(option[k+"_m"],2)!=0.))
    chosen=option.get("swing")
    if chosen is None:enabled=moved
    elif chosen=="both":enabled=SIDES
    elif chosen in SIDES:enabled=(chosen,)
    elif chosen=="none":enabled=()
    else:raise ValueError("swing_expected_left_right_both_or_none")
    if set(moved)-set(enabled):
        raise ValueError("translation_given_for_fixed_foot "+",".join(sorted(set(moved)-set(enabled))))
    if len(enabled)!=2:return enabled
    if first not in SIDES:raise ValueError("two_swings_require_first")
    return (first,SIDES[1-SIDES.index(first)])

def check_goal(mode,spec,side,index):
    obj={"object_delta_m","object_rotvec"}
    fields=set(spec)
    where=f"segment {index} {side} mode={mode}"
    if mode in ("carry","region"):
        ambiguous=fields-obj-{"frame","interval"}
        if ambiguous or spec.get("frame","world")!="world":
            raise ValueError(where+" use only world object_delta_m/object_rotvec; incompatible "+
                         ",".join(sorted(ambiguous or {"frame"})))
        if not fields&obj:raise ValueError(where+" needs object_delta_m or object_rotvec")
    elif fields&obj:
        raise ValueError(where+" use palm delta_m/rotvec or bind a carried object; incompatible "+
                         ",".join(sorted(fields&obj)))
    if "stage" in fields and "candidate" not in fields:raise ValueError(where+" unbound candidate stage")
    if "joints_rad" in fields and "finger_stage" in fields:raise ValueError(where+" choose_one_finger_source")
    if "finger_interval" in fields and not fields&{"joints_rad","finger_stage"}:
        raise ValueError(where+" no finger target for interval")

def support_choice(measured,options,rule,reserve):
    """Only the supplied stance set is considered. No inferred navigation goal."""
    if measured["margin_mm"]>=rule["min_margin_mm"] and measured["tilt_deg"]<=rule["max_tilt_deg"]:
        return None,[]
    metrics=[]
    for d in options:
        groups=[a+np.r_[shift,0.] for a,shift in zip(measured["soles"],d)]
        projected=reserve(groups,measured["projections"])
        if projected is None:metrics.append(None);continue
        metrics.append(1000.*projected[0])
    gain=rule["min_gain_mm"]
    valid=[i for i,v in enumerate(metrics) if v is not None and v>=measured["margin_mm"]+gain]
    selected=max(valid,key=metrics.__getitem__) if valid else None
    return selected,metrics

class Timeline:
    """Compile caller constraints. Evaluate all slots from one shared measured origin."""
    def __init__(self,intent,snapshot,*,candidates=None):
        self.intent=intent
        self.origin=np.array(snapshot["anchor"],float)
        self.measured=np.array(snapshot["measured"],float)
        if self.origin.shape!=(5,4,4) or self.measured.shape!=self.origin.shape:raise ValueError("five_frame_origin")
        self.frames={k:np.asarray(v,float) for k,v in snapshot.get("objects",{}).items()}
        self.frames.update(world=np.eye(4),base=level(np.asarray(snapshot["base"])),chest=level(self.measured[0]))
        self.axes=self.frames["base"][:2,:2]
        self.fingers={s:vec(snapshot["fingers"][s],6) for s in SIDES}
        self.palms={s:np.array(snapshot["palms"][s]) for s in SIDES}
        self.mount={s:np.asarray(snapshot["mounts"][s]) for s in SIDES}
        self.feet=intent["feet"]
        self.apex=self.feet.get("apex_hold_fraction")
        self.hold_cue=self.feet.get("weight_hold_fraction",0.)
        if not 0.<=self.hold_cue<1. or (self.hold_cue and (
                self.feet["mode"]=="fixed" or self.feet.get("weight_lead_s",0.)<=0.
                or self.feet.get("sway_m",0.)<=0.)):
            raise ValueError("weight_hold_fraction in [0,1) needs an explicit positive weight_lead_s and sway_m during an authorized swing")
        if self.apex is not None and not 0.<=self.apex<1.:
            raise ValueError("apex_hold_fraction must be in [0,1)")
        self.strategy=intent["hands"]
        priority=intent["priority"]
        if set(priority)!={"left","right","chest","feet"} or len(priority)!=4:raise ValueError("invalid_priority")
        self.priority=priority
        self.options=[foot_candidate(v,self.axes)for v in self.feet.get("options",[])]
        self.orders=[swing_order(v,self.feet.get("first")) for v in self.feet.get("options",[])]
        max_swings=max(map(len,self.orders),default=0)
        mode=self.feet["mode"]
        if mode=="fixed" and self.options:raise ValueError("fixed_with_step")
        if mode=="specified" and len(self.options)!=1:raise ValueError("specify_one_placement")
        if mode=="adaptive" and not self.options:raise ValueError("no_authorized_placements")
        if mode!="fixed" and max_swings:
            if not all(k in self.feet for k in ("start_s","swing_s","clearance_m","sway_m")):
                raise ValueError("incomplete_step_clock")
            if max_swings>1 and self.feet.get("spacing_s",-1)<self.feet["swing_s"]:
                raise ValueError("two_swings_need_spacing_at_least_swing_s")
            if mode=="adaptive" and not all(k in self.feet for k in ("min_margin_mm","max_tilt_deg","min_gain_mm","latest_s")):
                raise ValueError("missing_adaptive_rule")
        self.chosen=None;self.start=None
        self.candidates=candidates or {}
        self.knots=[]
        self.completed=[]
        self.involved={}
        self.constraints={}
        self.C=(intent["chest"]["mode"]=="track")
        self.step_follow=float(intent["chest"].get("step_follow",float(self.C)))
        if not 0.<=self.step_follow<=1. or (not self.C and self.step_follow):
            raise ValueError("step_follow needs chest track and fraction from 0 to 1")
        if not self.C and self.feet.get("sway_m",0.)!=0.:
            raise ValueError("sway_m conflicts with world-locked chest: set sway_m=0 or choose chest track with adjustment_m")
        if self.C and "adjustment_m" not in intent["chest"]:
            raise ValueError("chest track needs adjustment_m in world xyz")
        if self.feet.get("sway_m",0.) and not np.any(vec(intent["chest"]["adjustment_m"],3)[:2]):
            raise ValueError("sway_m needs a nonzero horizontal chest allowance")
        for side in SIDES:
            role=self.strategy[side]
            m=role["mode"]
            if m in ("carry","region"):
                if not role.get("object_id") or not role.get("grip_id"):raise ValueError("unbound_carried_object")
                obj=self.frames.get(role["object_id"])
                if obj is None:raise ValueError("current_object_required")
                self.constraints[side]=dict(initial=obj.copy(),mount=np.linalg.inv(obj)@self.palms[side])
                if m=="region":
                    lo=vec(role["min_world_m"],3);hi=vec(role["max_world_m"],3)
                    if (lo>hi).any() or (obj[:3,3]<lo).any() or (obj[:3,3]>hi).any():raise ValueError("region_excludes_start")
                    self.constraints[side].update(low=lo,high=hi)
        self.N=0
        a=dict(chest=self.origin[0],**self.palms)
        fingers=self.fingers.copy()
        for j,row in enumerate(intent["segments"],1):
            if row["label"] in ("initialize","change_stance","observe_free_leaf") or row["label"].startswith("compute/"):
                raise ValueError("reserved_motion_label")
            n=round(HZ*float(row["seconds"]))
            settle=round(HZ*float(row.get("settle_s",0.)))
            if n<2 or settle<0:raise ValueError("invalid_time")
            targets=dict(a);end=dict(fingers)
            for key in ("chest",*SIDES):
                if key not in row:continue
                spec=row[key]
                role=intent["chest"] if key=="chest" else self.strategy[key]
                check_goal(role["mode"],spec,key,j)
                if role["mode"]=="world" and set(spec)-{"joints_rad","finger_stage","candidate","finger_interval"}:
                    raise ValueError(f"segment {j} {key} world lock cannot accept a new pose")
                for name in ("interval","finger_interval"):
                    if name in spec:timing(.5,spec[name])
                if "candidate" in spec:
                    self.involved.setdefault(key,set()).add(spec["candidate"])
                    if "stage" not in spec and "finger_stage" not in spec:
                        raise ValueError(f"segment {j} {key} missing_candidate_stage_or_finger_stage")
                if role["mode"] in ("carry","region"):
                    c=self.constraints[key]
                    h=a[key]@np.linalg.inv(c["mount"])
                    h[:3,3]+=vec(spec.get("object_delta_m",[0,0,0]),3)
                    if "object_rotvec" in spec:
                        h[:3,:3]=rotate(spec["object_rotvec"])@h[:3,:3]
                    if role.get("upright") and h[2,2]<c["initial"][2,2]-.00001:raise ValueError("upright_required")
                    if role["mode"]=="region" and ((h[:3,3]<c["low"]).any() or (h[:3,3]>c["high"]).any()):
                        raise ValueError("outside_declared_region")
                    targets[key]=h@c["mount"]
                else:
                    targets[key]=transform(spec,a[key],self.frames,self.candidates,key)
                if "joints_rad" in spec:end[key]=vec(spec["joints_rad"],6)
                elif "finger_stage" in spec:
                    if "candidate" not in spec:raise ValueError("finger_stage_requires_candidate")
                    end[key]=self.candidates[spec["candidate"]]["digits"][spec["finger_stage"]].copy()
                if key in SIDES and key in snapshot.get("limits",{}):
                    low,high=snapshot["limits"][key]
                    if np.any(end[key]<low) or np.any(end[key]>high):raise ValueError("finger_range")
            self.knots.append((self.N,n,settle,row,a,targets,fingers,end))
            self.N+=n+settle
            a=targets;fingers=end
        if not self.N or self.N>3000:raise ValueError("invalid_motion_duration")
        if mode!="fixed" and max_swings:
            decision=round(self.feet["start_s"]*HZ)
            late=round(self.feet.get("latest_s",self.feet["start_s"])*HZ)
            if late<decision or late+self.span>self.N:raise ValueError("step_needs_longer_timeline")
            if mode=="specified":self.chosen=0;self.start=decision
        self.arr=np.empty((self.N+1,5,4,4))
        self.digits=np.empty((self.N+1,2,6))
        self.segment=np.empty(self.N+1,int)
        self.goals={}
        self.joins={}
        for side in SIDES:
            role=self.strategy[side]
            if "join_s" not in role:continue
            if role["mode"]!="move":
                raise ValueError("join_s belongs to the requested move hand only")
            prev=snapshot.get("prior_prompt",{}).get(side)
            if prev is None:raise ValueError("no_accepted_hand_prompt")
            last=self.knots[0][3].get(side,{}).get("interval",[0.,1.])[1]
            n=min(round(role["join_s"]*HZ),int(self.knots[0][1]*last))
            if n<2:raise ValueError("join_needs_two_ticks")
            # A pivot does not displace the end of the join. Compile its
            # original arc first and replace only the initial marker residual.
            # The residual is exactly zero at n. Do not move the start of FK
            # or invent a different correction window on the caller's behalf.
            if role["tracking"]=="fk" and round(HZ*role.get("fk_start_s",0.))<n:
                raise ValueError(f"{side} schedule fk_start_s at {n/HZ:g} s or later or omit join_s")
            self.joins[side]=(np.asarray(prev).copy(),n)
        self.compile(0)

    @property
    def span(self):
        f=self.feet
        count=(len(self.orders[self.chosen]) if self.chosen is not None
               else max(map(len,self.orders),default=0))
        if not count:return 0
        return int(math.ceil(((f["spacing_s"] if count>1 else 0.)+f["swing_s"]+.32)*HZ))

    @property
    def swinging(self):
        return self.orders[self.chosen] if self.chosen is not None else ()

    def landing_changes(self,feet):
        """Displacements to the exact offered endpoints, for estimation only.

        The active ankle is drawn from the last accepted reference. Project
        its intended landing onto the measured sole, not a second translation
        of that sole. The other sole stays at its actual observation in this
        comparison. Do not change options, the clock, the origin or any curve.
        """
        actual=np.asarray(feet,float)[:,:2]
        residual=self.origin[1:3,:2,3]-actual
        return [np.array([shift[j]+residual[j] if side in order else np.zeros(2)
                          for j,side in enumerate(SIDES)])
                for order,shift in zip(self.orders,self.options)]

    def activate(self,choice,at):
        if self.feet["mode"]!="adaptive" or self.chosen is not None:raise ValueError("not_armable")
        if not round(self.feet["start_s"]*HZ)<=at<=round(self.feet["latest_s"]*HZ):raise ValueError("outside_step_window")
        self.start=at;self.chosen=choice
        self.compile(at)

    def shared_translation(self,i):
        if not self.swinging or i<self.start:return np.zeros(3)
        return np.r_[.5*self.options[self.chosen].sum(0)*phase((i-self.start)/self.span),0.]

    def step(self,i):
        if not self.swinging or i<self.start:return np.zeros((2,3)),np.zeros(3)
        f=self.feet
        t=(i-self.start)/HZ-.32
        shift=self.options[self.chosen]
        parts=np.zeros((2,3));cue=np.zeros(2)
        for slot,side in enumerate(self.swinging):
            j=SIDES.index(side)
            v=(t-(f["spacing_s"] if slot else 0.))/f["swing_s"]
            u=float(np.clip(v,0.,1.))
            parts[j,:2]=phase(u)*shift[j]
            if self.apex is None:
                parts[j,2]=f["clearance_m"]*64.*(u*(1-u))**3
            else:
                edge=(1.-self.apex)/2
                parts[j,2]=f["clearance_m"]*phase(min(u,1.-u)/edge)
            if "weight_lead_s" in f:
                lead=f["weight_lead_s"]
                elapsed=v*f["swing_s"]
                if lead>0.:
                    release=(v-self.hold_cue)/(1.-self.hold_cue) if self.hold_cue else v
                    weight=phase((elapsed+lead)/lead) if elapsed<0. else 1.-phase(release)
                else:weight=64.*(u*(1-u))**3
            else:
                a=float(np.clip(v+.12/f["swing_s"],0.,1.))
                weight=64.*(a*(1-a))**3
            cue+=self.axes[:,1]*(1 if j else -1)*weight*f["sway_m"]
        return parts,np.r_[.5*shift.sum(0)*phase((i-self.start)/self.span)+cue,0.]

    def compile(self,start):
        for number,(offset,n,settle,row,a,b,f0,f1) in enumerate(self.knots,1):
            for i in range(max(start,offset+(1 if offset else 0)),offset+n+settle+1):
                u=min(1.,(i-offset)/n)
                self.segment[i]=number
                feet,support=self.step(i)
                chest=interpolate(a["chest"],b["chest"],timing(u,row.get("chest",{}).get("interval",[0,1])))
                # Chest limits bound only the additional stance coupling.
                if self.C:
                    bound=vec(self.intent["chest"]["adjustment_m"],3)
                    cue=support
                    if self.step_follow!=1.:
                        # The region hand is coupled to feet directly. Changing
                        # the chest channel must not change that hand's path.
                        cue=cue-(1.-self.step_follow)*self.shared_translation(i)
                    chest[:3,3]+=np.clip(cue,-bound,bound)
                self.arr[i,0]=chest
                self.arr[i,1:3]=self.origin[1:3]
                self.arr[i,1:3,:3,3]+=feet
                for j,side in enumerate(SIDES):
                    spec=row.get(side,{})
                    role=self.strategy[side]
                    w=timing(u,spec.get("interval",[0.,1.]))
                    palm=interpolate(a[side],b[side],w)
                    if "pivot_m" in spec:
                        palm[:3,3]=sweep(spec,a[side],palm,w)
                    if role["mode"]=="region":
                        hold=self.constraints[side]
                        obj=interpolate(a[side]@np.linalg.inv(hold["mount"]),b[side]@np.linalg.inv(hold["mount"]),w)
                        follow=vec(role["follow_weight"],3)
                        desired=obj[:3,3]+follow*support
                        if self.priority.index(side)<self.priority.index("feet"):
                            desired=obj[:3,3]
                        obj[:3,3]=np.clip(desired,hold["low"],hold["high"])
                        palm=obj@hold["mount"]
                    if role["mode"]=="body":
                        palm=chest@np.linalg.inv(self.origin[0])@palm
                    marker=palm@self.mount[side]
                    if number==1:
                        # Use the actual last input as the join, and decay any
                        # origin difference on the same authorized interval.
                        initial=self.palms[side]@self.mount[side]
                        if side in self.joins:
                            anchor,length=self.joins[side]
                            remaining=1.-phase(i/length)
                        else:
                            anchor=self.origin[j+3]
                            remaining=1.-w
                        marker[:3,3]+=remaining*(anchor[:3,3]-initial[:3,3])
                        R=Rot.from_matrix(anchor[:3,:3]@initial[:3,:3].T)
                        marker[:3,:3]=Rot.from_rotvec(R.as_rotvec()*remaining).as_matrix()@marker[:3,:3]
                    self.arr[i,3+j]=marker
                    self.digits[i,j]=f0[side]+timing(u,spec.get("finger_interval",[0.,1.]))*(f1[side]-f0[side])
                if i==offset+n+settle:
                    self.goals[number]={s:self.arr[i,j+3]@np.linalg.inv(self.mount[s])for j,s in enumerate(SIDES)}
        if not np.isfinite(self.arr[start:]).all():raise ValueError("nonfinite_reference")
