"""Per-session OneCode tools. A/W/G can only be authorized on the native owner's terminal."""
from common import *
from reference import path_bytes
import contextlib
import hashlib
import secrets
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from chair_approach_grip.guards import registered,resistance
from geometry_preview import placement
from single_frame import SingleFrame
from resident_vision import Once
import field_view as view_tools
import standing_spread
import terminal_feedback as terminal
import grip_session

MESSAGE=HEAD.size+FRAME+ANCHOR+96
SIGNAL=5
EXPOSE=6
# Preparing a reference and waiting for a person are separate phases.
LOAD_NS=5_000_000_000
CONFIRM_NS=50_000_000_000
READBACK_S=12
FIRST_RECEIPT_S=READBACK_S+(LOAD_NS+CONFIRM_NS)//1_000_000_000

def report(*args):
    print(*args,file=sys.__stdout__,flush=True)

def public(robot,view,phase="free"):
    # The real machine has no independent simulation contact judge.
    state=robot.sense()
    state.update(control_phase=phase,kinematic_ready=bool(robot.ready),held=[])
    return inside(dict(time_s=state["time_s"],robot=state,vision=view,task=dict(id=TASK,success=False)))

def ready(robot,s):
    return bool(pose_ok(s) and np.isfinite(robot.body()).all() and
                robot.sense()["base_T"][2,2]>np.cos(np.radians(20)))

def projection_hint(bundle,s):
    """Advisory only. Never requests a frame, declares visibility or authorizes a motion."""
    import hand_view
    hands=hand_view.project(bundle,np.asarray(s["q"])[15:])
    return dict(schema="r1-after-raise/1",seq=s["seq"],mapped_ns=s["mapped"],
                source="encoder_projection",hands=hands,
                common_points={key:len(v["common_slots"]) for key,v in hands.items()},
                exposure_count=0,actual_visibility_verified=False,registration=None)

class UnissuedSpread(ValueError):
    """The native host invalidated an O before it had any authority."""
    def __init__(self,seq):
        super().__init__("spread_key_expired_on_pose_change")
        self.seq=seq

class MovedBeforeOffer(ValueError):
    """The service loaded a reference but sent no permission to the owner."""
    def __init__(self,plan,sample):
        super().__init__("站位在外展准备期间改变")
        self.plan=plan
        self.seq=sample["seq"]

def read_motion_origin(peer,plan,basis,audit):
    """Consume the native consent snapshot, separately from the motion receipts."""
    peer.settimeout(FIRST_RECEIPT_S)
    try:
        header,s=feedback(peer,retirable=plan.nonce if plan.kind==SPREAD else None)
        ensure(header[:3]==(9,plan.nonce,plan.kind) and header[4]==plan.count and
               basis["seq"]<s["seq"] and s["mapped"]<=header[5] and
               same_pose(s,basis) and np.array_equal(s["anchor"],basis["anchor"]),
               "wrong_motion_origin")
        audit["origin"]=inside(dict(key_ns=header[5],**{k:s[k] for k in
            ("seq","mapped","q","dq","root","imu","velocity","fingers","rates","anchor")}))
        return s
    except (Exception,KeyboardInterrupt) as exc:
        audit["stopped"]=site.reason(exc)
        raise
    finally:
        peer.settimeout(READBACK_S)

def collect_motion(peer,plan,audit,*,waiting_for_key=False):
    """Record each observed, post-commit receipt separately from native progress.bin."""
    rows=[]
    boundaries={}
    if plan.kind==GRIP and hasattr(plan,"parts"):
        total=0
        for label,(ref,_) in zip(PHASES,plan.parts,strict=True):
            total+=ref.n
            boundaries[total]=label
    try:
        for index in range(plan.count):
            if index==0 and waiting_for_key:
                peer.settimeout(FIRST_RECEIPT_S)
                try:
                    message,s=feedback(peer,retirable=plan.nonce if plan.kind==SPREAD else None)
                finally:
                    peer.settimeout(READBACK_S)
            else:
                message,s=feedback(peer,retirable=plan.nonce if plan.kind==SPREAD and index==0 else None)
            ensure(message[:3]==(plan.kind,plan.nonce,index) and message[4]==plan.count and
                   0<message[5]<s["mapped"] and (not rows or (s["seq"]>rows[-1]["seq"] and
                   s["mapped"]>rows[-1]["mapped"] and message[5]>audit["last_submit_ns"])),
                   "motion_receipt_order")
            rows.append(s)
            if index==0:audit["first_readback_ns"]=s["mapped"]
            audit.update(count=len(rows),last_seq=s["seq"],last_submit_ns=message[5],
                         last_readback_ns=s["mapped"])
            if len(rows) in boundaries:
                label=boundaries[len(rows)]
                audit.setdefault("completed_phases",[]).append(label)
                report("G",label,"回读完成",len(rows),"/",plan.count)
    except (Exception,KeyboardInterrupt) as exc:
        audit["stopped"]=site.reason(exc)
        if rows:
            audit["last_observation"]=inside({k:rows[-1][k] for k in
                ("seq","mapped","q","dq","imu","root","velocity","fingers","rates","anchor")})
        raise
    audit["complete"]=True
    return rows

def feedback(sk,*,retirable=None):
    raw=read_one(sk,MESSAGE)
    ensure(len(raw)==MESSAGE,"owner_event_size")
    header=HEAD.unpack_from(raw)
    retired=(header[0]==-2 and retirable is not None and
             header[1:3]==(retirable,5) and header[4:]==(0,0))
    ensure(header[0]>=0 or retired,"owner_rejected_"+str(header[2]))
    s=checked_sample(raw[HEAD.size:HEAD.size+FRAME])
    pos=HEAD.size+FRAME
    s["anchor"]=np.frombuffer(raw,"<f8",count=80,offset=pos).reshape(5,4,4).copy()
    s["commands"]=np.frombuffer(raw,"<f8",count=12,offset=pos+ANCHOR).copy()
    ensure(header[3]==s["seq"] and np.isfinite(s["anchor"]).all() and
           np.allclose(s["anchor"][:,3,:],[0,0,0,1],atol=1e-9,rtol=0),"bad_anchor")
    if retired:raise UnissuedSpread(s["seq"])
    return header,s

def new_robot(bundle,s,*,holding=False):
    r=Measured(bundle,s,commands=s["commands"] if holding else None)
    r.ready=ready(r,s)
    return r

def grip_phase_geometry(robot,goal):
    """Orientation and position are independent. Record the axes in the
    target-palm frame. Do not infer contact or alter the current reference."""
    hands=robot.sense()["hands"]
    error=robot.ops.palm_tracking(goal,hands)
    axes={}
    for side in ("left","right"):
        measured=np.asarray(hands[side]["fk"])
        relative=goal[side][:3,:3].T@measured[:3,:3]
        delta=np.degrees(Rotation.from_matrix(relative).as_rotvec())
        angles=np.degrees(np.arccos(np.clip(relative.diagonal(),-1,1)))
        axes[side]=dict(delta_rotvec_deg=delta.tolist(),palm_normal_deg=float(angles[0]),
                        finger_axis_deg=float(angles[2]),joint_gap_max_rad=float(np.max(np.abs(
                            hands[side]["command_rad"]-hands[side]["encoder_rad"]))))
    return inside(dict(seq=robot.seq,mapped_ns=robot.ns,tracking=error,axes=axes,physical_acceptance=None))

def grip_readbacks(bundle,plan,rows):
    if len(plan.parts)!=5 or len(plan.raw["paths"])!=5:raise ValueError("incomplete_grasp_paths")
    k=0
    segments=[]
    for name,(reference,digits),item in zip(PHASES,plan.parts,plan.raw["paths"],strict=True):
        k+=reference.n
        ensure(item["label"]==name and k<=len(rows),"grip_report_order")
        state=rows[k-1]
        ensure(np.allclose(state["commands"],digits[-1],rtol=0,atol=1e-6),"phase_digit_confirmation")
        robot=new_robot(bundle,state,holding=True)
        goal={side:np.asarray(v,float) for side,v in item["goal"].items()}
        segments.append(dict(phase=name,at_step=k,**grip_phase_geometry(robot,goal)))
    ensure(k==len(rows),"extra_grasp_readbacks")
    return segments

def same_pose(a,b,*,fingers=True):
    return (max(abs(a["q"]-b["q"]))<=.015 and np.linalg.norm(a["root"]-b["root"])<=.005
        and abs(np.dot(a["imu"][:4],b["imu"][:4]))>=math.cos(.01)
        and (not fingers or max(abs(a["fingers"]-b["fingers"]))<=.08))

def attach_environment(p,s,folder,view,epoch):
    from rsi_sim2real.compact_approach import sensed_path
    from rsi_sim2real.minimal import static
    from rsi_vision.insight9 import PIN
    p.prepare()
    p.frame=view["frame_id"]
    p.latest=view
    p.view={"id":p.frame,"findings":{"worktop":None}}
    p.command_count=epoch
    p.profile=PIN
    p.exposure_sequence_ns=s["mapped"]
    p.image=folder/"rgb.png"
    ensure(signature(p.image)==p.frame,"current_image_changed")
    p.p=NS(root=p.walker.base,robot_rows=p.walker.channels)
    p.ep=NS(readout=lambda v:np.asarray(v).copy())
    p.body_at_capture=p.body()
    report_data=json.loads((folder/"sensor.json").read_bytes())
    ensure(report_data.get("registered_frame")==p.frame and
           report_data.get("exposure_seq")==s["seq"] and
           all(signature(folder/k)==h for k,h in report_data["hashes"].items()),"exposure_mismatch")
    cal=json.loads((folder/"camera.json").read_bytes())
    ensure(cal["profile_sha256"]==PIN and cal["source"]=="Insight9" and cal["feedback_ns"]==s["mapped"] and
           cal["calibration_qualified"] is False and cal["field_extrinsics_qualified"] is None,"camera_identity")
    bias=report_data.get("offset",{}).get("bias")
    p.calibration=np.asarray(bias,float) if view.get("calibration")=="current" and bias is not None else None
    ensure(sensed_path(p,view,p.records()["base"])>0,"no_depth_for_sweep")
    measured,mounts,_=p.walker.measured()
    p.walker.mounts=mounts
    p.walker.native=NS(last=s["anchor"].copy(),ref=static(s["anchor"]),tracking=p.ops.Tracking(p.walker,measured))
    return p

def walk_path(robot,view,args):
    """Current registered pose, no simulated episode or injected navigation noise."""
    from rsi_sim2real.metatron_walk import heading,rz
    ensure(registered(view) and not placement(view)["aligned"],"no_stance_change_needed")
    target=np.asarray(args["xy_m"],float)
    guide=view["guidance"]
    yaw=float(args["yaw_rad"])
    axis=guide["normal_robot_xy"]
    # OneCode may shorten a diagonal or hold heading. Never overwrite its
    # requested displacement with the raw visual recommendation.
    toward=np.asarray(guide["xy_m"],float)
    ensure(target.shape==(2,) and toward.shape==(2,) and np.dot(target,toward)>0 and
           .05<=np.linalg.norm(target)<=.56 and target[0]>=.02 and abs(yaw)<=.35
           and (yaw==0. or abs(yaw-math.atan2(axis[1],axis[0]))<1.e-7),"unexpected_stance_request")
    b=robot.sense()["base_T"]
    delta=rz(heading(b))[:2,:2]@target
    w=robot.walker.preview()
    ref=w.plan(delta,yaw,(),edge=None)
    transit=None
    if "approach_palms" in args:
        from transit import project
        hands=robot.sense()["hands"]
        ensure(all(np.max(abs(h["command_rad"]))<=.15 and
                   np.max(abs(h["command_rad"]-h["encoder_rad"]))<=.085 for h in hands.values()),
               "unloaded_hands_required")
        ref,transit=project(ref,hands,args["approach_palms"],.02)
        transit["frame_id"]=view["frame_id"]
    ensure(not ref.held and ref.transfers>0 and ref.mode=="walk" and
           np.isfinite(ref.markers).all(),"not_empty_FK11")
    # Check the measured occupied cloud along the proposed free-hand path.
    # Unknown floor / occluded areas must also be checked by the operator.
    cloud=np.asarray(robot.current_environment)
    tree=cKDTree(cloud)
    margins=[]
    for j,side in enumerate(("left","right")):
        rot=ref.rotations[:,3+j]
        mount=np.linalg.inv(robot.walker.mounts[side])
        palm=ref.markers[:,3+j]+rot@mount[:3,3]
        for dist,radius in ((0.,.079),(.07,.073),(.128,.054)):
            nearest=tree.query(palm+dist*(rot@mount[:3,2]))[0]
            margins.append(float(nearest.min()-radius))
    ensure(min(margins)>=.015,"observed_walk_hand_clearance")
    return ref,dict(xy_m=target.tolist(),yaw_rad=yaw,empty_hand_clearance_m=min(margins),
                    measured_only=True,feet_clearance_requires_operator=True,transit_input=transit)

def settle_readbacks(rows, current, *, now=clock, wait=time.sleep):
    """Complete a short final dwell with fresh passive observations only.

    The committed motion rows, original dwell origin and accepted history are
    immutable. A query has no plan ID, actuator or image capability.
    """
    count=view_tools.DWELL
    ensure(len(rows)>count,"incomplete_dwell")
    tail=rows[-1-count:]
    ensure(all(b["mapped"]>a["mapped"] and b["seq"]>a["seq"] for a,b in zip(tail,tail[1:])),
           "dwell_readback_order")
    target=tail[0]["mapped"]+2_000_000_000
    last=tail[-1]
    if last["mapped"]>=target:return []
    ensure(all(np.array_equal(r["anchor"],last["anchor"]) for r in tail),"dwell_target_changed")
    extra=[]
    deadline=now()+60_000_000
    while last["mapped"]<target and now()<deadline:
        wait(max(.001,min(.010,(target-last["mapped"])*1.e-9)))
        if now()>=deadline:break
        s=current()
        ensure(s["seq"]>=last["seq"] and s["mapped"]>=last["mapped"],"dwell_time_reversed")
        if s["seq"]==last["seq"]:
            ensure(s["mapped"]==last["mapped"],"dwell_sample_redated")
            continue
        ensure(0<s["mapped"]-last["mapped"]<60_000_000 and
               np.array_equal(s["anchor"],last["anchor"]),"dwell_discontinuity")
        ensure(now()<deadline and pose_ok(s),"dwell_not_quiet_or_late")
        extra.append(s)
        last=s
    return extra

def wait_landing(last, current, *, now=clock, wait=time.sleep):
    """No second step or image. Require a quiet interval on the actual landed anchor."""
    begin=now()
    first=None
    samples=0
    s=last
    while now()-begin<10_000_000_000:
        wait(.04)
        nxt=current()
        ensure(nxt["seq"]>=s["seq"] and nxt["mapped"]>=s["mapped"] and
               np.array_equal(nxt["anchor"],last["anchor"]),"landing_reference_changed")
        if nxt["seq"]==s["seq"]:
            ensure(nxt["mapped"]==s["mapped"],"landing_retimed_sample")
            continue
        gap=nxt["mapped"]-s["mapped"]
        ensure(gap>0,"landing_clock_order")
        if gap>150_000_000:first=None
        s=nxt
        samples+=1
        if not (s.get("stationary_prompt") and pose_ok(s)):
            first=None
            continue
        if first is None:first=s["mapped"]
        if s["mapped"]-first>=500_000_000 and now()-begin<10_000_000_000:
            return s,dict(start_ns=first,end_ns=s["mapped"],seq=s["seq"],samples=samples,
                          quiet_s=(s["mapped"]-first)/1e9,foot_load_measured=False)
    raise ValueError("post_walk_not_settled")


def metrics(bundle,rows,plan,*,extra=()):
    """Use the actual post-commit readbacks. Never replay a simulated trajectory."""
    p=new_robot(bundle,rows[0]);p.prepare()
    k=p.controller.k
    start,tilt,_=view_tools.view_snapshot(k,plan.origin_body)
    trace=[]
    w=p.walker
    for j,s in enumerate((*rows,*extra)):
        d=w.data
        d.qpos[:3]=s["root"];d.qpos[3:7]=bundle[-1](s["imu"][:4]);d.qpos[w.q]=s["q"]
        d.qvel[w.v]=s["dq"]
        w.sense(d.qpos,d.qvel,s["mapped"]/1.e9)
        pos,ang,_=view_tools.view_snapshot(k,p.body())
        errors=[]
        for side in ("left","right"):
            end=plan.goal[side]
            actual=p.ops.scene.body(d,p.palms[side])
            errors.append((float(1000*np.linalg.norm(end[:3,3]-actual[:3,3])),
                float(np.degrees(Rotation.from_matrix(end[:3,:3]@actual[:3,:3].T).magnitude()))))
        trace.append(dict(index=j,seq=s["seq"],time_s=s["mapped"]/1.e9,
            xy_mm=(1000*np.linalg.norm((pos-start)[:,:2],axis=1)).tolist(),
            tilt_deg=float(abs(ang[1]-tilt[1])),palm_mm=[x[0] for x in errors],
            palm_deg=[x[1] for x in errors],speed=float(max(abs(s["dq"])))))
    summary=view_tools.view_metrics(trace[:len(rows)])
    # A later good reading cannot erase a failed end check, or a high
    # velocity in the original 100 samples. Enforce the same checks on each
    # additional observed endpoint as well.
    for j in range(len(rows),len(trace)):
        trace[j]["passive_hold"]=True
        end=view_tools.view_metrics(trace[:j+1])
        for name,flag in end["checks"].items():summary["checks"][name] &= flag
        for name,v in end["values"].items():summary["values"][name]=max(summary["values"][name],v)
    start_ns=rows[-1-view_tools.DWELL]["mapped"]
    duration_ns=(extra[-1] if extra else rows[-1])["mapped"]-start_ns
    summary["values"].update(measured_hold_s=duration_ns/1.e9,
           committed_interval_s=(rows[-1]["mapped"]-start_ns)/1.e9,passive_samples=len(extra))
    summary["checks"]["measured_dwell"]=duration_ns>=2_000_000_000
    summary["passed"]=all(summary["checks"].values())
    return summary,trace

class Service:
    motion=True
    commissioned=False
    def __init__(self,out,bundle,record,info,worker):
        self.out=out;self.bundle=bundle;self.record=record;self.info=info
        self.lease=secrets.token_hex(24)
        self.worker=worker;self.frame=0
        self.epoch=0;self.seen=set()
        self.confirmed=set()
        self.last=None;self.progress=0
        self.active=False
        self.issued=False
        self.spread_requested=bool(record.get("spread_requested"))
        self.track_palms=bool(record.get("track_palms"))
        self.to_view=bool(record.get("to_view"))
        self.full_grip=bool(record.get("full_grip"))
        ensure(not self.full_grip or (self.track_palms and self.spread_requested and not self.to_view),
               "invalid_grip_scope")
        self.measured_entry=self.to_view or self.full_grip
        self.record["entry_hand_policy"]="operator_empty_measured_shape" if self.measured_entry else "package_default"
        self.spread_offered=False
        self.spread_verified=False
        self.retired=None

    def attach(self,peer,camera,ctrl,child,actor):
        self.peer,self.camera,self.ctrl=peer,camera,ctrl
        self.child,self.actor=child,actor
        self.peer.settimeout(90)
        e,s=feedback(peer)
        ensure(e[0]==0 and e[4]>=150 and pose_ok(s),"R1_not_initialized")
        self.record["initialization"]={"policy_commits":e[4],"body_sequence":s["seq"]}
        from posture import field_reading,relative_to_anchor
        robot=new_robot(self.bundle,s)
        result=field_reading(robot)
        self.record["after_S_geometry"]=relative_to_anchor(robot,s["anchor"])
        result["relative_to_anchor"]=self.record["after_S_geometry"]
        site.save(self.out/"hands-after-S.json",result)
        self.active=True
        while self.spread_requested and not self.spread_verified:
            try:
                self.prepare_spread()
            except UnissuedSpread as decline:
                self.retire_unissued(decline)
            except MovedBeforeOffer as decline:
                self.discard_unoffered(decline)

    def discard_unoffered(self,decline):
        self.alive()
        plan=decline.plan
        ensure(not self.issued and self.spread_offered and not self.spread_verified and
               self.frame==self.epoch==0 and plan.kind==SPREAD and
               self.confirmed=={plan.key} and not (self.out/"offer-8.json").exists() and
               plan.raw["seq"]<decline.seq and not self.record.get("motion_readbacks",{}).get("8"),
               "cannot_discard_offered_spread")
        rows=self.record.setdefault("unoffered_spreads",[])
        archive=self.out/f"unoffered-O-{len(rows)+1}"
        archive.mkdir(mode=0o700)
        for name in ("spread-settle.json","spread-input.json","spread-assessment.json","spread-preview.json"):
            (self.out/name).rename(archive/name)
        rows.append(dict(folder=archive.name,preview_seq=plan.raw["seq"],seq=decline.seq,
                         plan_id=plan.key,token=plan.nonce,issued=False,count=0))
        self.confirmed.remove(plan.key)
        self.spread_offered=False
        report("外展预演期间站位改变，未请求动作。保持站立，按新的站位重新预演。")

    def retire_unissued(self,decline):
        self.alive()
        current=self.record["motion_readbacks"][str(SPREAD)]
        ensure(self.issued and self.spread_offered and
               not self.spread_verified and self.frame==self.epoch==0 and
               len(self.confirmed)==1 and not current["count"] and not current["complete"] and
               current["stopped"]==str(decline),"unverified_spread_withdrawal")
        prior=self.record.setdefault("retired_spreads",[])
        saved=self.out/("unissued-O" if not prior else f"unissued-O-{len(prior)+1}")
        saved.mkdir(mode=0o700)
        proof=json.loads((self.out/"offer-8.json").read_bytes())
        ensure(proof["token"]==current["token"] and proof["preview_seq"]<decline.seq and
               proof["plan_id"] in self.confirmed and proof["kind"]==SPREAD,
               "stale_withdrawal_message")
        for name in ("spread-settle.json","spread-input.json","spread-assessment.json",
                     "spread-preview.json","offer-8.json"):
            path=self.out/name
            ensure(path.is_file() and path.resolve()==path,"missing_original_spread_evidence")
            path.rename(saved/name)
        self.retired=self.record["retired_spread"]=dict(
            token=proof["token"],seq=decline.seq,plan_id=proof["plan_id"],readback=current,
            folder=saved.name,before_O_geometry=self.record.get("before_O_geometry"))
        prior.append(self.retired)
        del self.record["motion_readbacks"][str(SPREAD)]
        self.issued=self.spread_offered=False
        self.confirmed.remove(proof["plan_id"])
        report("旧外展计划已归档，未执行。等站稳和新提示后单按 O。")

    def prepare_spread(self):
        sample,robot=self.wait_for_spread()
        ensure(not self.retired or sample["seq"]>self.retired["seq"],"spread_reused_sample")
        prior=self.record.get("unoffered_spreads")
        ensure(not prior or sample["seq"]>prior[-1]["seq"],"spread_stale_recheck")
        robot.track_palms=self.track_palms
        robot.passive_fingers=self.measured_entry
        from posture import relative_to_anchor
        self.record["before_O_geometry"]=relative_to_anchor(robot,sample["anchor"])
        self.record["before_O_geometry"]["reference_use"]="takeover_adjustment_only"
        report("站定后按当前实测姿态预演外展。接管期间足位调整单独记录。")
        geometry=inside({k:sample[k] for k in ("seq","mapped","root","imu","q","dq","velocity",
                                                "fingers","rates","anchor")})
        site.save(self.out/"spread-input.json",geometry)
        plan=standing_spread.plan(robot,sample,assessment_log=lambda assessment:
                     site.save(self.out/"spread-assessment.json",inside(assessment)))
        if self.track_palms:
            plan.correct=terminal.HAND_XYZ
            plan.public["endpoint_policy"]=terminal.VERSION
        site.save(self.out/"spread-preview.json",inside(plan.public))
        self.offer(plan,dict(program=self.info["program_version"],preview=digest(plan.public)))
        self.dispatch(plan)
        ensure(self.spread_verified,"spread_not_confirmed")

    def wait_for_spread(self):
        ensure(self.active and self.spread_requested and not self.spread_offered and
               self.frame==self.epoch==0,"spread_wait_scope")
        settle=standing_spread.Settle()
        drift=standing_spread.JointSettle()
        deadline=clock()+50_000_000_000
        k=None
        report("正在等候站姿稳定，复查连续 2 秒的关节变化，最多等 50 秒。未取景，未请求外展。")
        try:
            while clock()<deadline:
                sample=self.current()
                robot=new_robot(self.bundle,sample)
                if k is None:
                    k=robot.prepare().k
                obs=standing_spread.support_sample(robot,k)
                support=settle.observe(obs)
                steady=drift.observe(sample,obs["quiet"])
                obs.update(joint_span_ns=drift.span_ns,window_max_range_rad=drift.excursion)
                if support and steady and clock()<deadline:
                    robot.prepare()
                    return sample,robot
                time.sleep(.05)
            last=settle.records[-1]
            raise ValueError(f"外展前未连续停稳，末次支撑余量 {last['static_margin_mm']:.2f} mm，"
                             f"双脚高度差 {last['sole_gap_mm']:.2f} mm，关节最大变化 {drift.excursion:.4f} rad，未请求外展")
        finally:
            site.save(self.out/"spread-settle.json",dict(samples=settle.records,
                      required_ms=500,joint_window_ms=2000,limit_s=50,foot_force_measured=False))

    def alive(self):
        from station import PENDING
        ensure(self.active and self.child.poll() is None and self.actor.poll() is None
               and os.isatty(0) and os.tcgetpgrp(0)==os.getpgrp() and
               not PENDING.is_symlink() and PENDING.read_text()==str(self.out)+"\n","lost_custody")

    def current(self):
        self.alive()
        token=secrets.randbits(62)+1
        write(self.peer,HEAD.pack(SIGNAL,token,0,0,0,0))
        head,s=feedback(self.peer)
        ensure(head[:2]==(SIGNAL,token) and head[5] in (0,1) and clock()-s["mapped"]<120_000_000,
               "stale_state_query")
        s["stationary_prompt"]=bool(head[5])
        return s

    def before_walk_load(self,plan,basis):
        """Keep FK11 encoding out of an outstanding first post-A/P hold.

        A non-cached hold needs the very worker that prepares FK11. The
        native owner publishes readiness only after confirming that hold.
        This method can request state, not authority, output or another shot.
        """
        ensure(plan.kind==WALK and not self.issued and plan.epoch==self.epoch==1 and self.frame==2,
               "unexpected_walk_transition")
        start=clock()
        limit=min(start+500_000_000,plan.deadline)
        count=0
        self.record["walk_load"]={"reference_ready":False}
        while clock()<limit:
            value=self.current()
            count+=1
            if value.get("stationary_prompt") is True:
                ensure(clock()<limit and pose_ok(value) and same_pose(value,basis) and
                       np.array_equal(value["anchor"],basis["anchor"]),"walk_origin_changed")
                self.record["walk_load"].update(reference_ready=True,queries=count,
                     waited_ms=(clock()-start)/1.e6,seq=value["seq"])
                return
            time.sleep(.002)
        raise ValueError("waiting_for_static_reference")

    def capture(self):
        self.alive()
        ensure(not self.to_view or self.frame<2,"view_scope_exhausted")
        ensure(not self.spread_requested or self.spread_verified,"first_view_before_spread")
        ensure(self.frame==self.epoch and self.frame<3,"repeat_observation")
        self.frame+=1
        if self.full_grip and self.frame==3:
            ensure(self.record.get("landing",{}).get("quiet_s",0)>=.5 and
                   self.record["walk_result"]["frame_invalidated"]==self.view["frame_id"] and
                   self.view["stale"] is True,"landing_required_for_new_observation")
        folder=self.out/f"frame-{self.frame}"
        trace=dict(capture_attempts=0,exposures=0,session_frame=self.frame)
        if self.frame!=1:folder.mkdir(mode=0o700)
        cam=SingleFrame(folder/"approach",trace)
        try:
            with contextlib.ExitStack() as stack:
                model=self.worker if self.frame==1 else stack.enter_context(Once(folder))
                ensure(model.proc.poll() is None,"vision_unavailable")
                write(self.peer,HEAD.pack(EXPOSE,0,self.frame,0,0,0))
                self.camera.settimeout(180)
                pair=cam.once(self.bundle,self.camera)
                self.alive()
                p,value=cam.process(self.bundle,pair,model)
                ensure(trace["synchronization"]["quiet_interval"],"motion_during_exposure")
                s=pair[0]
                s["anchor"]=self.current()["anchor"]
                ensure(value["frame_id"] not in self.seen,"duplicate_image")
                self.seen.add(value["frame_id"])
                p.ready=ready(p,s)
                self.robot=attach_environment(p,s,cam.folder,value,self.epoch)
                self.robot.track_palms=self.track_palms and self.frame==1
                self.robot.passive_fingers=self.measured_entry and self.frame==1
                site.save(folder/"planning-input.json",inside({k:s[k] for k in
                    ("seq","mapped","root","imu","q","dq","velocity","fingers","rates","anchor")}))
                self.exposure=s
                self.view=value
                self.last=public(p,value)
                seen=value.get("registration_frames") or {}
                keys=("chair","left","right")
                missing=[name for name in keys if seen.get(name)!=value["frame_id"]]
                note=dict(frame=self.frame,frame_id=value["frame_id"],exposure_seq=s["seq"],
                          paired_ids=[k for k in keys if k not in missing],missing=missing,
                          reason=value.get("reason"),registered=bool(registered(value)),quiet=bool(p.ready))
                self.record.setdefault("views",[]).append(note)
                report("实际观测",self.frame,"同帧注册",list(value.get("registration_frames",{})),
                       "静止",p.ready,"识别",value.get("reason"))
                if self.frame>1:
                    if not note["registered"]:
                        report("本帧未完成注册，缺少",missing,"。不使用旧帧或自动重拍。")
                    ensure(registered(value),"incomplete_current_registration")
                    where=placement(value)
                    note["placement"]=inside(where)
                    if self.full_grip:
                        report("椅背和双手已在同帧注册。", "已对齐，交给原包预演握持。" if where["aligned"]
                               else "交给原包判断一次换站。" if self.frame==2 else "换站后仍未对齐，不再移动。")
                    report("本帧对齐检查，距离误差与侧向偏差（毫米）",
                           np.round([1000*where["distance_error_m"],1000*where["side_m"]],1),
                           "未通过项",[k for k,v in where["checks"].items() if not v])
                return self.last
        finally:
            self.record["capture_attempts"]=self.record.get("capture_attempts",0)+trace["capture_attempts"]
            self.record["captures"]+=int(trace["exposures"] or 0)
            site.save(folder/"observation.json",inside(trace))
            if self.frame==1 and self.worker.proc is not None:
                self.worker.__exit__(None,None,None)
                self.worker.proc=None

    def preview(self,args,index):
        p,v=self.robot,self.view
        ensure(p.ready and args["observation_id"]==v["frame_id"] and not v["stale"],"preview_frame")
        if "motion" in args:
            ensure(self.frame==1 and args["motion"]=="view_ready" and index<4,"view_preview")
            raw=view_tools.preview_view(p,args["profile"])
            ref=raw["reference"]
            public_data=inside(dict(preview=True,observation_id=p.frame,motion="view_ready",
                reference_sha256=raw["sha256"],reference_ticks=ref.n+1,reference_version=view_tools.VERSION,
                prefix_ticks=PREFIX,assessment=raw["assessment"]))
            track=getattr(self,"track_palms",False)
            if track:
                public_data["assessment"]["endpoint_policy"]=terminal.VERSION
            plan=NS(kind=RAISE,raw=raw,parts=[(ref,None)],origin_body=p.body(),goal=raw["goal"],
                    correct=terminal.HAND_XYZ if track else -1)
            report("空手预演",index,"可行",acceptable(public_data["assessment"]),public_data["assessment"].get("issues"))
            departure=raw["assessment"].get("natural_departure")
            if departure and departure.get("pairs") and acceptable(public_data["assessment"]):
                report("预演中手腕和拇指逐渐离开髋部。确认双手空载、没有压靠或线缆勾挂，再按终端提示操作。")
            if "body_clearance" in raw["assessment"]["issues"]:
                report("空手路径净空未通过",departure["failure"] if departure else "检查运动中的身体间隙")
        else:
            ensure(self.frame>=2 and registered(v) and placement(v)["aligned"],"unaligned_grip")
            public_data,paths=p.preview(v,self.out/"grip-preview",native_start=self.exposure["anchor"])
            plan=None
            if paths is not None:
                parts=compile_plan(paths)
                plan=NS(kind=GRIP,raw=paths,parts=[(r,d) for r,d,_ in parts],goal=parts[-1][2],correct=-1)
                if self.full_grip:
                    proof=grip_session.evidence(self,plan)
                    self.record["grip_preview"]=proof
                    site.save(self.out/"grip-plan.json",proof)
                    report("G 绑定第",proof["frame_number"],"帧，双手五段参考拍数",dict(zip(PHASES,proof["lengths"])))
            report("五段握椅预演",public_data["assessment"])
        ensure(public_data["observation_id"]==p.frame and public_data["preview"] is True,"plan_origin")
        return public_data,plan if acceptable(public_data["assessment"]) else None

    def stance(self,args):
        ref,detail=walk_path(self.robot,self.view,args)
        start=self.exposure["anchor"][:,:3,3]
        jump=1000*np.linalg.norm(ref.markers[0]-start,axis=1)
        info=dict(frame_id=self.view["frame_id"],seq=self.exposure["seq"],requested_xy_m=args["xy_m"],
                  requested_yaw_rad=args["yaw_rad"],entry=args.get("entry"),ticks=ref.n,
                  settle_ticks=34,initial_5point_difference_mm=jump.tolist(),
                  reference_sha256=view_tools.view_fingerprint(ref),
                  observed_hand_gap_m=detail["empty_hand_clearance_m"],physical_acceptance=None)
        self.record["walk_preview"]=info
        site.save(self.out/"walk-preview.json",inside(info))
        report("前移预演，机器人局部位移（米）",args["xy_m"],"偏航（弧度）",args["yaw_rad"])
        report("上一保持参考与换站起点的左右踝位置差（毫米）",np.round(jump[1:3],1),
               "请核实当前脚位、落点和防跌行程，再决定是否换站。")
        return detail,NS(kind=WALK,parts=[(ref,None)],correct=-1)

    def offer(self,plan,binding):
        ensure(not self.issued,"plan_already_running")
        ensure(not self.to_view or plan.kind in (SPREAD,RAISE),"view_scope_only")
        if plan.kind in (SPREAD,RAISE):
            ensure(plan.correct==(terminal.HAND_XYZ if self.track_palms else -1),"unbound_hand_feedback")
            if self.track_palms:
                check=plan.public["assessment"] if plan.kind==SPREAD else plan.raw["assessment"]
                ensure(check.get("terminal_envelope",{}).get("available") is True,"missing_terminal_envelope")
                if plan.kind==RAISE:
                    ensure(check["observed_hand_gap_mm"]>=check["required_observed_hand_gap_mm"],
                           "missing_terminal_depth_clearance")
                binding=dict(binding,tracking=terminal.VERSION)
        if plan.kind==SPREAD:
            ensure(self.spread_requested and not self.spread_offered and self.frame==self.epoch==0
                   and not self.seen and not self.confirmed,"spread_order")
            self.spread_offered=True
        else:
            ensure(not self.spread_requested or self.spread_verified,"spread_incomplete")
        nonce=secrets.randbits(62)+1
        ensure(not self.retired or nonce!=self.retired["token"],"retired_token_reuse")
        blob=path_bytes(plan.kind,nonce,plan.parts,plan.correct)
        key=hashlib.sha256(blob).digest()
        count=sum(r.n for r,_ in plan.parts)+(1 if plan.kind in (RAISE,COMPACT,SPREAD) else 34 if plan.kind==WALK else 0)
        plan.key=digest(dict(**binding,path=key.hex(),nonce=nonce,lease=self.lease))
        plan.nonce=nonce;plan.count=count;plan.path_hash=key;plan.blob=blob
        plan.deadline=clock()+LOAD_NS
        plan.frame=None if plan.kind==SPREAD else self.view["frame_id"]
        plan.epoch=self.epoch
        return plan.key

    def dispatch(self,plan):
        self.alive()
        ensure(not self.to_view or plan.kind in (SPREAD,RAISE),"view_scope_only")
        if plan.kind==SPREAD:
            ensure(self.spread_requested and self.spread_offered and not self.spread_verified and
                   plan.frame is None and self.frame==self.epoch==0 and not self.confirmed and
                   plan.count==SPREAD_TICKS,"invalid_spread_request")
            basis=plan.start
        else:
            ensure(plan.frame==self.view["frame_id"] and not self.view["stale"],"stale_view")
            basis=self.exposure
        ensure(plan.key not in self.confirmed and plan.epoch==self.epoch and
               hashlib.sha256(plan.blob).digest()==plan.path_hash and clock()<plan.deadline,
               "consumed_or_stale_plan")
        self.confirmed.add(plan.key)
        if plan.kind==WALK:self.before_walk_load(plan,basis)
        self.ctrl.settimeout(4)
        load_started=clock()
        stream_send(self.ctrl,plan.blob)
        reply=stream_recv(self.ctrl)
        ensure(reply==struct.pack("<3q",plan.kind,plan.nonce,plan.count)+plan.path_hash,
               "reference_digest_mismatch")
        if plan.kind==WALK:
            self.record["walk_load"]["prepare_ms"]=(clock()-load_started)/1.e6
        fresh=self.current()
        if plan.kind==WALK:ensure(fresh.get("stationary_prompt") is True,"lost_walk_hold")
        ensure(np.array_equal(fresh["anchor"],basis["anchor"]),"preview_anchor_changed")
        if plan.kind==SPREAD and (not pose_ok(fresh) or not same_pose(fresh,basis)):
            raise MovedBeforeOffer(plan,fresh)
        ensure(pose_ok(fresh) and same_pose(fresh,basis),"preview_state_changed")
        if plan.kind==SPREAD:
            robot=new_robot(self.bundle,fresh)
            robot.passive_fingers=self.measured_entry
            try:
                standing_spread.verify_start(robot,fresh,plan)
            except standing_spread.SpreadOriginMoved:
                raise MovedBeforeOffer(plan,fresh) from None
        if plan.kind==RAISE:
            check=new_robot(self.bundle,fresh)
            check.passive_fingers=self.measured_entry
            check.prepare()
            check.frame=self.robot.frame;check.command_count=self.epoch;check.latest=self.view
            check.walker.native=NS(last=fresh["anchor"])
            view_tools.check_view_start(check,plan.raw)
            plan.origin_body=check.body()
        if plan.kind==GRIP:
            ensure(registered(self.view) and plan.raw["preview_seq"]==self.exposure["seq"],"grip_registration_lost")
            if self.full_grip:
                ensure(grip_session.evidence(self,plan)==self.record["grip_preview"] and
                       np.max(abs(plan.parts[0][1][0]-fresh["fingers"]))<=.08,
                       "grip_frame_or_fingers_changed")
        ensure(clock()<plan.deadline,"plan_expired")
        # The native owner shortens the outer bound to 50 seconds from
        # printing the prompt. Never extend an already displayed offer.
        cutoff=plan.deadline+CONFIRM_NS
        permission=dict(plan_id=plan.key,frame=plan.frame,epoch=self.epoch,kind=plan.kind,token=plan.nonce,
                        controller_sha256=self.info["program_version"],count=plan.count,
                        lengths=[r.n for r,_ in plan.parts],sha256=plan.path_hash.hex(),deadline_ns=cutoff,
                        admit_by_ns=plan.deadline,confirmation_window_ns=CONFIRM_NS)
        if plan.kind==SPREAD:
            permission.update(requested_deg=plan.public["requested_deg"],preview_seq=basis["seq"],
                              preview_digest=digest(plan.public))
        if plan.kind in (SPREAD,RAISE):
            permission["endpoint_policy"]=terminal.VERSION if self.track_palms else "nominal"
            permission["reference_sha256"]=plan.raw["sha256"]
        if plan.kind==GRIP and self.full_grip:
            permission["grip_preview"]=self.record["grip_preview"]
        site.save(self.out/f"offer-{plan.kind}.json",permission)
        self.issued=True
        audit=dict(kind=plan.kind,token=plan.nonce,planned=plan.count,count=0,complete=False)
        self.record.setdefault("motion_readbacks",{})[str(plan.kind)]=audit
        write(self.peer,HEAD.pack(plan.kind,plan.nonce,plan.count,self.frame,cutoff,
                                  basis["seq"])+proof_target(basis))
        track_origin=plan.kind in (SPREAD,RAISE)
        if track_origin:
            origin=read_motion_origin(self.peer,plan,basis,audit)
        rows=collect_motion(self.peer,plan,audit,waiting_for_key=not track_origin)
        self.issued=False
        extra=settle_readbacks(rows,self.current) if plan.kind in (SPREAD,RAISE) else []
        if track_origin:
            ensure(origin["seq"]<rows[0]["seq"] and origin["mapped"]<rows[0]["mapped"],
                   "motion_origin_order")
            actual=new_robot(self.bundle,origin)
            plan.origin_body=actual.body().copy()
            if plan.kind==SPREAD:
                plan.widths=standing_spread.widths(actual)
                plan.start_q=origin["q"].copy()
            site.save(self.out/f"origin-{plan.kind}.json",audit["origin"])
        if plan.kind==SPREAD:
            summary,trace=metrics(self.bundle,rows,plan,extra=extra)
            end=new_robot(self.bundle,extra[-1] if extra else rows[-1])
            end.passive_fingers=self.measured_entry
            result=standing_spread.verify_end(end,plan,summary)
            self.record["spread_result"]=inside(result)
            site.save(self.out/"spread-result.json",inside(dict(assessment=result,trace=trace)))
            report("外展实测，左右肩滚转变化（度）",np.round(result["values"]["measured_roll_delta_deg"],2),
                   "左右掌向外位移（毫米）",np.round(result["values"]["measured_outward_mm"],1))
            ensure(result["passed"],"外展后起姿或停稳未通过 "+str([k for k,v in result["checks"].items() if not v]))
            self.spread_verified=True
            report("外展已停稳，开始原握椅程序。等待第一次 V。")
            return
        if plan.kind==COMPACT:
            # Within the same change_stance request. Confirm the empty
            # preparation before planning FK11 from its actual end state.
            end=new_robot(self.bundle,rows[-1])
            movement=float(np.linalg.norm((end.records()["base"]-self.robot.records()["base"])[:2,3]))
            ensure(end.ready and movement<=.03,"compact_end_unsettled")
            end.current_environment=self.robot.current_environment.copy()
            end.walker.mounts=end.walker.measured()[1]
            self.exposure=rows[-1]
            self.robot=end
            receipt=dict(preview=plan.public["assessment"],frame_id=plan.frame,
                         reference_sha256=plan.public["reference_sha256"],body_translation_m=movement,
                         ticks=plan.count)
            site.save(self.out/"compact-result.json",receipt)
            return receipt
        self.epoch+=1
        stale=dict(self.view,stale=True)
        self.view=stale
        endpoint=extra[-1] if extra else rows[-1]
        if plan.kind==WALK and self.full_grip:
            report("换站提交完成，旧帧已作废。等待站定后再提示第三次 V。")
            endpoint,self.record["landing"]=wait_landing(rows[-1],self.current)
            site.save(self.out/"landing.json",self.record["landing"])
        end=new_robot(self.bundle,endpoint,holding=plan.kind==GRIP)
        result=dict(plan_id=plan.key)
        if plan.kind==RAISE:
            self.home=plan.raw["anchor"].copy()
            summary,trace=metrics(self.bundle,rows,plan,extra=extra)
            site.save(self.out/"view-audit.json",inside(dict(assessment=summary,trace=trace)))
            self.record["raise_result"]=inside(summary)
            result.update(motion="view_ready",reference_sha256=plan.raw["sha256"],assessment=summary,
                          view_ready=bool(summary["passed"] and end.ready))
            report("入镜稳定性",summary["values"],summary["checks"])
            self.view_hint("raise",extra[-1] if extra else rows[-1])
        elif plan.kind==WALK:
            from rsi_sim2real.metatron_walk import heading,rz
            b=self.robot.records()["base"];e=end.records()["base"]
            delta=rz(-heading(b))[:2,:2]@(e[:2,3]-b[:2,3])
            result.update(actual_xy_m=delta.tolist(),actual_yaw_rad=math.remainder(heading(e)-heading(b),math.tau),
                          vision_stale=True,held=[],settled_s=(endpoint["mapped"]-rows[-35]["mapped"])/1e9)
            if plan.public.get("transit_input"):result["transit_input"]=plan.public["transit_input"]
            result["entry"]=plan.public.get("entry")
            wanted=np.asarray(plan.public["xy_m"])
            info=dict(actual_xy_m=delta.tolist(),requested_xy_m=wanted.tolist(),
                      delta_xy_mm=(1000*(delta-wanted)).tolist(),actual_yaw_rad=result["actual_yaw_rad"],
                      requested_yaw_rad=plan.public["yaw_rad"],kinematic_ready=end.ready,seq=endpoint["seq"],
                      frame_invalidated=plan.frame,settled_s=result["settled_s"],align_verified=None)
            self.record["walk_result"]=info
            site.save(self.out/"walk-result.json",inside(info))
            report("前移实测，前向和侧向位移（毫米）",np.round(1000*delta,1),
                   "与请求的差（毫米）",np.round(info["delta_xy_mm"],1),"运动学停稳",bool(end.ready))
            self.view_hint("walk",endpoint)
        else:
            d=rows[-1]["commands"]
            ensure(np.allclose(d,plan.parts[-1][1][-1],rtol=0,atol=1e-6),"grip_confirmation")
            track=end.ops.palm_tracking(plan.goal,end.sense()["hands"])
            phase_data=grip_readbacks(self.bundle,plan,rows)
            result.update(preview=False,assessment=plan.public["assessment"],segments=plan.raw["segments"],
                          tracking=track)
            verdict=inside(dict(phase="grip",plan_id=plan.key,tracking=track,readbacks=phase_data,
                     encoder_resistance=resistance(inside(end.sense())),physical_acceptance=None,
                     independent_confirmation=False))
            site.save(self.out/"grip-readback.json",verdict)
            self.record["grip_resistance"]=verdict["encoder_resistance"]
            self.record["grip_tracking"]=inside(track)
            if track.get("available"):
                report("末段掌位与目标偏差（毫米 / 度）",
                       {k:(track[k]["mm"],track[k]["deg"]) for k in ("left","right")})
            report("五段提交已返回，继续原生保持。编码器阻力提示",verdict["encoder_resistance"],
                   "。现场确认双手交还和吊架承托前不得按 X。")
        self.last=public(end,stale,"grip" if plan.kind==GRIP else "free")
        self.robot=end
        return inside(result),self.last

    def view_hint(self,label,state):
        ensure(label in ("raise","walk"),"projection_stage")
        try:
            prediction=projection_hint(self.bundle,state)
            self.record["after_"+label+"_projection"]=prediction["common_points"]
            site.save(self.out/("after-"+label+"-projection.json"),inside(prediction))
            report(("抬手" if label=="raise" else "落地")+
                   "后预计同时落入 RGB 和深度视野的手壳定位点数",prediction["common_points"],
                   "仅作提示。实际可见性和椅背注册以本状态的 V 取景为准。")
        except Exception as exc:
            self.record[label+"_projection_unavailable"]=site.reason(exc)
            report("手壳投影提示不可用。继续按原包核对同帧观测。")

    def compact(self):
        ensure(self.epoch==1 and self.frame==2 and registered(self.view) and
               self.robot.ready and not placement(self.view)["aligned"],"compact_scope")
        ref,assessment,signature=view_tools.preview_compact(self.robot,self.home)
        ensure(acceptable(assessment),"compact_preflight")
        return inside(dict(assessment=assessment,reference_sha256=signature)),NS(kind=COMPACT,
                  parts=[(ref,None)],correct=-1)

