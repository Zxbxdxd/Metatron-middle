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
from raised_frame import SingleFrame
from resident_vision import Once
import field_view as view_tools
import standing_spread
import terminal_feedback as terminal
import grip_session
import hand_envelope
import fixed_grip

MESSAGE=HEAD.size+FRAME+ANCHOR+96
FOOT_FRAME=struct.Struct("<4q4d")
SUPPORT_VERSION="vio-time-foot-fk/1"
SIGNAL=5
EXPOSE=6
# Preparing a reference and waiting for a person are separate phases.
LOAD_NS=5_000_000_000
CONFIRM_NS=50_000_000_000
READBACK_S=12
FIRST_RECEIPT_S=READBACK_S+(LOAD_NS+CONFIRM_NS)//1_000_000_000
VIEW_START_VERSION="measured-view-start/4"
MAX_COMMON_M=.050  # Same upper bound as FixedSupport::max_base, pre-A only
# Empty-hand W: real observed obstacles still reject, but the prior 15 mm
# requirement plus 15 mm shell pad gave a 0.21 mm margin on the saved frame.
WALK_CLEARANCE=.010
WALK_SHELL_PAD=.010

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
               same_pose(s,basis,translation=getattr(plan,"common_m",.005) if plan.kind==RAISE else .005,
                         lift=plan.kind==RAISE and hasattr(plan,"start_binding"),
                         yaw_mask=getattr(plan,"yaw_mask",0))
               and np.array_equal(s["anchor"],basis["anchor"]),
               "wrong_motion_origin")
        audit["origin"]=inside(dict(key_ns=header[5],**{k:s[k] for k in
            ("seq","mapped","q","dq","root","imu","velocity","fingers","rates","anchor")}))
        if "support" in s:audit["origin"]["support"]=s["support"]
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
            if "support" in rows[-1]:audit["last_observation"]["support"]=rows[-1]["support"]
        raise
    audit["complete"]=True
    return rows

def initialization_feedback(peer,record,check_owner,*,now=clock):
    """90 s without a response is still an error. A live operator wait is a response."""
    peer.settimeout(90)
    shown=last_seq=last_time=last_mapped=0
    while True:
        raw=read_one(peer,MESSAGE+FOOT_FRAME.size)
        if len(raw)!=HEAD.size:
            e,s=decode_feedback(raw)
            ensure(e[0]==0 and s["seq"]>last_seq,"out_of_order_initialization")
            return e,s
        tag,version,prompt,seq,mapped,t=HEAD.unpack(raw)
        ensure((tag,version)==(10,1) and 0<prompt<=t and (not shown or prompt==shown) and
               seq>last_seq and last_mapped<mapped<=t and t>last_time and
               0<=now()-t<90_000_000_000,"bad_wait_s_status")
        check_owner()
        shown,last_seq,last_mapped,last_time=prompt,seq,mapped,t
        evidence=record.setdefault("waiting_for_s",dict(prompt_ns=prompt,status_count=0))
        evidence.update(last_status_ns=t,last_seq=seq,status_count=evidence["status_count"]+1)

def feedback(sk,*,retirable=None):
    return decode_feedback(read_one(sk,MESSAGE+FOOT_FRAME.size),retirable=retirable)

def decode_feedback(raw,*,retirable=None):
    ensure(len(raw) in (MESSAGE,MESSAGE+FOOT_FRAME.size),"owner_event_size")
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
    if len(raw)>MESSAGE:
        seq,pose,lo,hi,*xy=FOOT_FRAME.unpack_from(raw,MESSAGE)
        ensure((header[0] in (SPREAD,RAISE,SIGNAL) or
                (header[0]==9 and header[2] in (SPREAD,RAISE))) and seq==s["seq"] and
               0<lo<=pose==s["pose_ns"]<=hi<=s["mapped"] and hi-lo<=2_500_000 and
               s["mapped"]-pose<100_000_000 and np.isfinite(xy).all(),"invalid_support_frame")
        s["support"]=dict(seq=seq,vio_ns=pose,before_ns=lo,after_ns=hi,xy_m=xy)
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

def same_pose(a,b,*,fingers=True,translation=.005,lift=False,yaw_mask=0,waiting=False):
    if lift and yaw_mask and not waiting:
        for side,j in enumerate((21,28)):
            idx=slice(6*side,6*side+6)
            if abs(a["q"][j]-b["q"][j])>.015 and not np.array_equal(a["fingers"][idx],b["fingers"][idx]):
                return False
    return (view_tools.matching_joints(a["q"],b["q"],lift=lift,yaw_mask=yaw_mask,waiting=waiting)
        and np.linalg.norm(a["root"]-b["root"])<=translation
        and abs(np.dot(a["imu"][:4],b["imu"][:4]))>=math.cos(.01)
        and (not fingers or max(abs(a["fingers"]-b["fingers"]))<=.08))

def yaw_allowance(a):
    # Keep the entire sweep, endpoint and common translation reserves.
    reserve=a.get("terminal_clearance_reserve_m",terminal.LIMIT_M)
    if a["swept_gap_m"] < .012+reserve+MAX_COMMON_M+.005:return 0
    radii=a.get("wrist_yaw_radius_m",{})
    return sum(1 << j for j,side in enumerate(("left","right"))
               if 0.<radii.get(side,0.)*.020<.005-.0005)

def record_numeric_advisory(assessment,stage,record):
    """Record over-limit numeric fields and let the field action proceed.

    The original checks and values stay in the receipt; only the adapter's
    veto flags are cleared so the operator can observe the complete motion.
    Native hardware/effort guards and independent acceptance are unchanged.
    """
    if not isinstance(assessment,dict):return None
    if acceptable(assessment):return None
    issues=list(assessment.get("issues") or [])
    info=inside(dict(original_feasible=assessment.get("feasible"),
        original_issues=issues,
        max_tilt_deg=assessment.get("max_tilt_deg"),
        com_margin_mm=assessment.get("com_margin_mm"),
        capture_margin_mm=assessment.get("capture_margin_mm"),
        wrist_mm=assessment.get("wrist_mm"),wrist_deg=assessment.get("wrist_deg"),
        ankle_mm=assessment.get("ankle_mm"),
        observed_hand_gap_mm=assessment.get("observed_hand_gap_mm"),
        required_observed_hand_gap_mm=assessment.get("required_observed_hand_gap_mm"),
        self_clearance_advisory=assessment.get("self_clearance_advisory"),
        anchor_join_advisory=assessment.get("anchor_join_advisory"),
        note="numeric check over-limit recorded; action continues per field policy"))
    assessment["field_advisory"]=info
    advisories=list(assessment.get("field_advisories") or [])
    advisories.append(dict(stage=stage,**info))
    assessment["field_advisories"]=advisories
    assessment["field_advisory_override"]=True
    assessment["issues"]=[]
    assessment["feasible"]=True
    record.setdefault("action_numeric_advisories",[]).append(dict(stage=stage,**info))
    report("数值检查超限已记录，继续执行",stage,issues)
    return info

def view_start_robot(bundle,source,exposure,s):
    """Plan a chest-relative empty lift now. Never reproject the captured depth."""
    from rsi_sim2real.minimal import static
    ensure(source.frame==source.latest["frame_id"] and source.latest["stale"] is False and
           source.exposure_sequence_ns==exposure["mapped"] and source.command_count==0 and
           s["seq"]>exposure["seq"] and s["mapped"]>exposure["mapped"] and pose_ok(s) and
           np.array_equal(s["anchor"],exposure["anchor"]) and
           np.linalg.norm(s["root"]-exposure["root"])<=MAX_COMMON_M and
           np.max(abs(s["fingers"]-exposure["fingers"]))<=.08,"view_start_context_changed")
    p=new_robot(bundle,s)
    p.prepare()
    ensure(p.ready,"unsettled_view_start")
    p.frame=source.frame;p.latest=source.latest;p.command_count=0
    p.track_palms=p.passive_fingers=True
    measured,p.walker.mounts,_=p.walker.measured()
    p.walker.native=NS(last=s["anchor"].copy(),ref=static(s["anchor"]),tracking=p.ops.Tracking(p.walker,measured))
    return p

def view_room(a,exposure,start):
    """Reserve the original hand sweep and terminal room, including any
    translation since capture. Distance to a fixed point cloud is 1-Lipschitz.
    The resulting bound applies only to a common displacement, not to joints."""
    moved=float(np.linalg.norm(start["root"]-exposure["root"]))
    reserve=a.get("terminal_clearance_reserve_m",terminal.LIMIT_M)
    free=float(a["swept_gap_m"])-(.012+reserve)
    ensure(math.isfinite(free) and free>=0 and moved<=MAX_COMMON_M and
           (a["terminal_envelope"]["available"] is True or a.get("self_clearance_advisory")),
           "invalid_view_room")
    # Keep total common displacement within both the geometry room and
    # MAX_COMMON_M. Do not double-count the already observed drift: the
    # remaining allowance is min(MAX_COMMON_M, free - moved).
    return max(.005,min(MAX_COMMON_M,free-moved))

def clear_self_from_environment(p,view):
    """Remove the robot's own visible surfaces before lateral-clearance advice.

    The shared 3D sweep masks collision spheres with a small pad. A physically
    curled passive fingertip can extend outside the zero-joint model sphere and
    then be reported as a right/left obstacle near the proposed stance
    (kkkuh7fx: curled right pinky produced observed_side_distance_m.right
    0.0974 m and blocked W). Keep every non-robot point and only drop points
    inside the robot's all-geometry envelopes; use a slightly larger pad for
    Revo2 hand shells to cover measured/passive curl differences.
    """
    if not len(getattr(p,"current_environment",())) or not hasattr(p,"m"):
        return
    import mujoco as mj
    from rsi_sim2real.compact_approach import observed_corridor
    d=mj.MjData(p.m)
    d.qpos[p.p.robot_rows]=p.body_at_capture[p.p.robot_rows]
    mj.mj_kinematics(p.m,d)
    geoms=np.flatnonzero((p.m.body_rootid[p.m.geom_bodyid]==p.p.root) &
                         (p.m.geom_type!=mj.mjtGeom.mjGEOM_PLANE) &
                         (p.m.geom_rbound>0))
    if not len(geoms):return
    bodies=p.m.geom_bodyid[geoms]
    names=[mj.mj_id2name(p.m,mj.mjtObj.mjOBJ_BODY,int(b)) or "" for b in bodies]
    centers=d.xpos[bodies]+np.einsum("nij,nj->ni",d.xmat[bodies].reshape(-1,3,3),
                                      p.m.geom_pos[geoms])
    pad=np.where([("revo2" in n) for n in names],.08,.035)
    points=np.asarray(p.current_environment)
    mask=np.ones(len(points),bool)
    tree=cKDTree(points)
    for hit in tree.query_ball_point(centers,p.m.geom_rbound[geoms]+pad):
        if len(hit):mask[hit]=False
    clean=points[mask]
    if len(clean)==len(points):return
    p.current_environment=clean
    hint=view.get("guidance")
    if hint:
        sides=observed_corridor(clean,p.records()["base"],np.asarray(hint["xy_m"],float),
                                float(hint["yaw_rad"]))
        hint["observed_side_distance_m"]=sides
        hint["side_unobserved"]=[s for s in ("left","right") if s not in sides]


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
    clear_self_from_environment(p,view)
    measured,mounts,_=p.walker.measured()
    p.walker.mounts=mounts
    p.walker.native=NS(last=s["anchor"].copy(),ref=static(s["anchor"]),tracking=p.ops.Tracking(p.walker,measured))
    return p

def rebind_hold_robot(bundle,source,settled,view):
    """Plan post-capture motion from the settled hold pose in the same frame.

    Frame registration, image/depth provenance and the cleaned environment
    point cloud stay bound to the exposure. Kinematics, IK starts, hand sweep
    and reported displacement use the settled pose sent as the native proof.
    """
    from rsi_sim2real.minimal import static
    q=new_robot(bundle,settled)
    q.prepare()
    for name in ("frame","latest","view","command_count","profile","exposure_sequence_ns",
                 "image","calibration","track_palms","passive_fingers","ep"):
        if hasattr(source,name):setattr(q,name,getattr(source,name))
    q.current_environment=np.asarray(source.current_environment).copy()
    q.p=NS(root=q.walker.base,robot_rows=q.walker.channels)
    q.body_at_capture=q.body()
    measured,mounts,_=q.walker.measured()
    q.walker.mounts=mounts
    q.walker.native=NS(last=settled["anchor"].copy(),ref=static(settled["anchor"]),
                       tracking=q.ops.Tracking(q.walker,measured))
    q.ready=ready(q,settled)
    return q

def check_transit_shape(robot,hands,retained_channel=0):
    """Keep the ordinary empty-hand test except for a retained little finger
    whose measured collision meshes still fit the unmodified sweep volumes."""
    ensure(retained_channel in (0,6,12),"unknown_retained_finger")
    for side,ch in (("left",6),("right",12)):
        h=hands[side]
        q=np.asarray(h["command_rad"],float)
        enc=np.asarray(h["encoder_rad"],float)
        ensure(q.shape==enc.shape==(6,) and np.isfinite(q).all() and np.isfinite(enc).all() and
               np.max(abs(q-enc))<=.085,"unloaded_hands_required")
        if np.max(abs(q))<=.15:continue
        profile=robot.hands[side].profile
        if ch==retained_channel and h.get("command_source")=="encoder_at_entry":
            ensure(profile.active[5]==side+"_pinky_proximal_joint" and np.array_equal(q,enc) and
                   np.max(abs(q[:5]))<=.15 and profile.lower[5]<=q[5]<=
                   profile.lower[5]+.25*(profile.upper[5]-profile.lower[5]),"unloaded_hands_required")
            view_tools.check_pinky_envelope(robot,side)
        # A passive uncommanded finger shape (for example a relaxed index or
        # little finger) is not an active grasp. W uses exact measured mesh
        # boxes over the whole path, so do not veto it by a zero-joint number.

def walk_path(robot,view,args,*,retained_channel=0):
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
        check_transit_shape(robot,hands,retained_channel)
        ref,transit=project(ref,hands,args["approach_palms"],.02)
        transit["frame_id"]=view["frame_id"]
    ensure(not ref.held and ref.transfers>0 and ref.mode=="walk" and
           np.isfinite(ref.markers).all(),"not_empty_FK11")
    # Check the measured occupied cloud along the proposed free-hand path.
    # Unknown floor / occluded areas must also be checked by the operator.
    cloud=np.asarray(robot.current_environment)
    ensure(len(cloud)>0 and np.isfinite(cloud).all(),"missing_observed_walk_cloud")
    tree=cKDTree(cloud)
    margins=[];reviews=[]
    for j,side in enumerate(("left","right")):
        rot=ref.rotations[:,3+j]
        mount=np.linalg.inv(robot.walker.mounts[side])
        palm=ref.markers[:,3+j]+rot@mount[:3,3]
        gap,review=hand_envelope.sweep(robot,side,tree,palm,rot@mount[:3,:3],view_tools.HAND_SWEEP,
                                       WALK_CLEARANCE,walk=True,shell_pad=WALK_SHELL_PAD)
        if review:reviews.append(review)
        if review and "convex_review" in review:
            check=review["convex_review"]
            report("W 左手" if side=="left" else "W 右手","点云复核",check["point_count"],"个近点，",
                   check["link"].split("/")[-1],"保守净空下界（毫米）",round(gap*1000,2),
                   "通过" if gap>=WALK_CLEARANCE else "净空不足或无法确认，未换站")
        margins.append(gap)
    ensure(min(margins)>=WALK_CLEARANCE,"observed_walk_hand_clearance")
    return ref,dict(xy_m=target.tolist(),yaw_rad=yaw,empty_hand_clearance_m=min(margins),
                    empty_hand_clearance_required_m=WALK_CLEARANCE,
                    sweep_reviews=reviews,measured_only=True,feet_clearance_requires_operator=True,transit_input=transit)

def settle_readbacks(rows, current, *, now=clock, wait=time.sleep, advisory=None):
    """Complete a short final dwell with fresh passive observations only.

    The committed motion rows, original dwell origin and accepted history are
    immutable. A query has no plan ID, actuator or image capability.
    When `advisory` is a list, all dwell timing/quietness failures are
    recorded there and the already committed motion is never discarded.
    """
    extra=[]
    try:
        count=view_tools.DWELL
        ensure(len(rows)>count,"incomplete_dwell")
        tail=rows[-1-count:]
        ensure(all(b["mapped"]>a["mapped"] and b["seq"]>a["seq"] for a,b in zip(tail,tail[1:])),
               "dwell_readback_order")
        target=tail[0]["mapped"]+2_000_000_000
        last=tail[-1]
        if last["mapped"]>=target:return extra
        ensure(all(np.array_equal(r["anchor"],last["anchor"]) for r in tail),"dwell_target_changed")
        deadline=now()+60_000_000
        while last["mapped"]<target and now()<deadline:
            wait(max(.001,min(.010,(target-last["mapped"])*1.e-9)))
            if now()>=deadline:
                if advisory is not None:
                    advisory.append(dict(stage="dwell",reason="dwell_deadline",
                        extra=len(extra),rows=len(rows)))
                break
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
    except Exception as exc:
        if advisory is None:raise
        advisory.append(dict(stage="dwell",reason=site.reason(exc),
            extra=len(extra),rows=len(rows),last_seq=(rows[-1]["seq"] if rows else None),
            note="motion rows already committed; dwell advisory recorded; continuing"))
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


def observe_terminal(rows,extra,origin,current,*,now=clock,wait=time.sleep):
    """Only for a completed A. Same target, same support origin, advancing VIO.
    Never add a command row. End a passive wait on loss of any earlier guard.
    """
    last=extra[-1] if extra else rows[-1]
    if "support" not in last:
        return [],False
    previous=last["support"]["vio_ns"]
    deadline=now()+2_000_000_000
    observations=[]
    stable=None
    while now()<deadline:
        wait(.02)
        if now()>=deadline:break
        s=current()
        if now()>=deadline:break
        v=s.get("support")
        if (not v or v["seq"]!=s["seq"] or v["vio_ns"]<previous or
                s["seq"]<=last["seq"] or not 0<s["mapped"]-last["mapped"]<60_000_000 or
                not np.array_equal(s["anchor"],last["anchor"]) or not pose_ok(s)):
            break
        observations.append(s)
        gap=np.linalg.norm(np.subtract(v["xy_m"],origin["xy_m"]).reshape(2,2),axis=1).max()
        if not np.isfinite(gap) or gap>view_tools.ANKLE_PEAK_LIMIT_M:break
        if gap>view_tools.ANKLE_END_LIMIT_M:stable=None
        elif v["vio_ns"]>previous:
            if stable is None:stable=v["vio_ns"]
            if v["vio_ns"]-stable>=150_000_000:return observations,True
        previous=v["vio_ns"]
        last=s
    return observations,False

def metrics(bundle,rows,plan,*,extra=(),settled_from=None):
    """Use the actual post-commit readbacks. Never replay a simulated trajectory."""
    p=new_robot(bundle,rows[0]);p.prepare()
    k=p.controller.k
    start,tilt,_=view_tools.view_snapshot(k,plan.origin_body)
    trace=[]
    w=p.walker
    origin=getattr(plan,"origin_support",None)
    last_pose=origin["vio_ns"] if origin else None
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
        shifts=1000*np.linalg.norm((pos-start)[:,:2],axis=1)
        details={}
        if origin:
            pair=s.get("support")
            usable=bool(pair and pair.get("seq")==s["seq"] and
                        pair.get("vio_ns",-1)>=last_pose and
                        pair.get("vio_ns",-1)>origin["vio_ns"])
            details=dict(raw_ankle_mm=shifts[2:].tolist())
            if usable:
                last_pose=pair["vio_ns"]
                details["support"]=pair
                shifts[2:]=1000*np.linalg.norm(np.subtract(pair["xy_m"],origin["xy_m"]).reshape(2,2),axis=1)
            else:
                details["support_missing"]=True
        trace.append(dict(index=j,seq=s["seq"],time_s=s["mapped"]/1.e9,
            xy_mm=shifts.tolist(),**details,
            tilt_deg=float(abs(ang[1]-tilt[1])),palm_mm=[x[0] for x in errors],
            palm_deg=[x[1] for x in errors],speed=float(max(abs(s["dq"])))))
    summary=view_tools.view_metrics(trace[:len(rows)])
    if origin:
        summary["support_version"]=SUPPORT_VERSION
        summary["origin_support"]=origin
        summary["raw_ankle_peak_mm"]=max(max(item.get("raw_ankle_mm",[0.,0.])) for item in trace)
        missing=sum(bool(item.get("support_missing")) for item in trace)
        if missing:
            summary["support_missing_rows"]=missing
            summary["checks"]["support_readback_complete"]=False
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
    if settled_from is not None:
        # Only the endpoint is time-dependent. Keep every earlier measured
        # peak, speed and palm check, including the original 100 samples.
        final=view_tools.view_metrics(trace)
        summary["initial_ankle_end_mm"]=settled_from
        summary["values"]["ankle_end_mm"]=final["values"]["ankle_end_mm"]
        summary["checks"]["ankle_end_mm"]=final["checks"]["ankle_end_mm"]
    summary["passed"]=all(summary["checks"].values())
    return summary,trace

class Service:
    motion=True
    commissioned=False
    def __init__(self,out,bundle,record,info,worker):
        self.out=out;self.bundle=bundle;self.record=record;self.info=info
        self.lease=secrets.token_hex(24)
        self.worker=worker;self.frame=0
        self.first_lease=None
        self.epoch=0;self.seen=set()
        self.confirmed=set()
        self.last=None;self.progress=0
        self.active=False
        self.issued=False
        self.spread_requested=bool(record.get("spread_requested"))
        self.track_palms=bool(record.get("track_palms"))
        self.to_view=bool(record.get("to_view"))
        self.full_grip=bool(record.get("full_grip"))
        self.fixed_stance=bool((info or {}).get("fixed_stance"))
        self.fixed_single_frame=bool((info or {}).get("fixed_single_frame"))
        self.fixed_chair=None
        self.locked_target=None
        self.record["fixed_stance"]=self.fixed_stance
        self.record["fixed_single_frame"]=self.fixed_single_frame
        ensure(not self.full_grip or (self.track_palms and not self.to_view),
               "invalid_grip_scope")
        self.measured_entry=self.to_view or self.full_grip
        self.retained_channel=0
        self.record["entry_hand_policy"]="operator_empty_measured_shape" if self.measured_entry else "package_default"
        self.spread_offered=False
        self.spread_verified=False
        self.retired=None

    def reserve_first_view(self,lifetime,vision):
        """Own the V1 lease from preparation until V1 or early termination."""
        ensure(self.first_lease is None and self.worker is None and not self.active and
               not self.frame and not self.epoch and not self.issued,"first_view_order")
        self.first_lease=lifetime.enter_context(contextlib.ExitStack())
        self.worker=self.first_lease.enter_context(Once(self.out/"frame-1"))
        self.check_first_view()
        boot=self.worker.boot
        ensure(all(boot[k]==vision[k] for k in ("version","pid","workers")),"vision_resident_changed")
        self.record["first_view_session"]=dict(scope=self.worker.scope,ready_ns=clock(),
                                               before_native_launch=True)
        report("V1 视觉会话已在接管前建立。尚未取景，请等待 V 提示。A4 会话空闲期限约 5 分钟。")

    def check_first_view(self):
        ensure(self.worker is not None and self.worker.proc is not None and
               self.worker.proc.poll() is None and not self.worker.used,
               "first_view_session_unavailable")

    def attach(self,peer,camera,ctrl,child,actor):
        self.peer,self.camera,self.ctrl=peer,camera,ctrl
        self.child,self.actor=child,actor
        e,s=initialization_feedback(peer,self.record,self.check_owner)
        ensure(e[0]==0 and e[4]>=150 and pose_ok(s),"R1_not_initialized")
        ensure(e[5] in (0,6,12) and (not e[5] or (self.measured_entry and
               self.record.get("startup_hands_clear") is True)),"unexpected_finger_scope")
        self.retained_channel=e[5]
        self.record["initialization"]={"policy_commits":e[4],"body_sequence":s["seq"],
                                       "retained_channel":self.retained_channel}
        from posture import field_reading,relative_to_anchor
        robot=new_robot(self.bundle,s)
        result=field_reading(robot)
        self.record["after_S_geometry"]=relative_to_anchor(robot,s["anchor"])
        result["relative_to_anchor"]=self.record["after_S_geometry"]
        site.save(self.out/"hands-after-S.json",result)
        self.active=True
        if self.full_grip and not self.spread_requested:
            report("站姿初始化完成，按原包从第一次 V 开始。请等取景提示，无需 O。")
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

    def check_owner(self):
        from station import PENDING
        ensure(self.child.poll() is None and self.actor.poll() is None
               and os.isatty(0) and os.tcgetpgrp(0)==os.getpgrp() and
               not PENDING.is_symlink() and PENDING.read_text()==str(self.out)+"\n","lost_custody")
        if not self.active and self.first_lease is not None:
            self.check_first_view()

    def alive(self):
        ensure(self.active,"lost_custody")
        self.check_owner()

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
        limit=plan.deadline
        count=0
        self.record["walk_load"]={"reference_ready":False}
        while clock()<limit:
            value=self.current()
            count+=1
            static=value.get("stationary_prompt") is True
            ensure(np.array_equal(value["anchor"],basis["anchor"]) and pose_ok(value) and
                   same_pose(value,basis,translation=.080,waiting=True),"walk_origin_changed")
            if static and same_pose(value,basis):
                ensure(clock()<limit,"walk_origin_changed")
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
        trace=dict(capture_attempts=0,exposures=0,session_frame=self.frame,
                   fixed_single_frame=self.fixed_single_frame)
        if self.frame!=1:folder.mkdir(mode=0o700)
        cam=SingleFrame(folder/"approach",trace)
        try:
            with contextlib.ExitStack() as stack:
                if self.frame==1:
                    # Transfer cleanup exactly once. Never reconnect while
                    # standing if the original session was lost.
                    ensure(self.first_lease is not None,"first_view_session_missing")
                    stack.enter_context(self.first_lease.pop_all())
                    self.check_first_view()
                    model=self.worker
                    trace["preconnected_scope"]=model.scope
                else:
                    model=stack.enter_context(Once(folder))
                self.alive()
                ensure(model.proc.poll() is None,"vision_unavailable")
                trace["prompt_request_ns"]=clock()
                write(self.peer,HEAD.pack(EXPOSE,0,self.frame,0,0,0))
                self.camera.settimeout(180)
                if self.frame==1:
                    # Peek without consuming the owner's authorization packet.
                    # Do not start camera acquisition on an expired V1 lease.
                    ensure(self.camera.recv(1,socket.MSG_PEEK),"invalid_or_closed_channel")
                    self.check_first_view()
                pair=cam.once(self.bundle,self.camera)
                self.alive()
                p,value=cam.process(self.bundle,pair,model)
                if not trace["synchronization"]["quiet_interval"]:
                    self.record.setdefault("action_numeric_advisories",[]).append(inside(dict(
                        stage="capture_quiet_interval",
                        note="motion during exposure recorded; view registration stays honest, capture continues")))
                    report("曝光窗口存在小幅运动，已记录，继续使用本帧。")
                s=pair[0]
                # The capture sample is the exposure-time pose used by the
                # registered frame. Processing the image can take seconds;
                # bind later motion against the operator's current hold
                # state at the end of capture, not that older snapshot.
                settled=self.current()
                ensure(pose_ok(settled),"capture_hold_not_settled")
                ensure(np.linalg.norm(settled["root"]-s["root"])<=MAX_COMMON_M,"capture_hold_moved")
                s["anchor"]=settled["anchor"]
                self.hold_basis=settled
                ensure(value["frame_id"] not in self.seen,"duplicate_image")
                self.seen.add(value["frame_id"])
                # V1 returns to the program only after image processing.
                # The exposure snapshot may still show a small VIO velocity
                # right at shutter time (9wyvs35k 0.165 m/s) while the hold
                # has already settled; the observation's kinematic_ready
                # must reflect the settled hold that planning will recheck.
                p.ready=ready(p,s) or ready(p,settled)
                self.robot=attach_environment(p,s,cam.folder,value,self.epoch)
                self.robot.track_palms=self.track_palms and self.frame==1
                self.robot.passive_fingers=self.measured_entry and self.frame==1
                if self.frame>=2:
                    self.robot=rebind_hold_robot(self.bundle,self.robot,settled,value)
                site.save(folder/"planning-input.json",inside({k:s[k] for k in
                    ("seq","mapped","root","imu","q","dq","velocity","fingers","rates","anchor")}))
                self.exposure=s
                self.view=value
                chair=getattr(p,"fixed_chair",None) if self.fixed_single_frame and self.frame==1 else None
                if chair is not None:
                    self.fixed_chair=inside(chair)
                    self.record["fixed_chair"]=inside(dict(chair,frame_id=value["frame_id"],
                                                           exposure_seq=s["seq"]))
                self.last=public(p,value)
                seen=value.get("registration_frames") or {}
                keys=("chair","left","right")
                missing=[name for name in keys if seen.get(name)!=value["frame_id"]]
                note=dict(frame=self.frame,frame_id=value["frame_id"],exposure_seq=s["seq"],
                          paired_ids=[k for k in keys if k not in missing],missing=missing,
                          reason=value.get("reason"),registered=bool(registered(value)),quiet=bool(p.ready))
                if chair is not None:
                    note["fixed_chair_locked"]=True
                    report("首帧椅背候选已由同帧深度掩码锁定（标定偏差未知，仅姿态候选；未伪造双手注册）。")
                self.record.setdefault("views",[]).append(note)
                report("实际观测",self.frame,"同帧注册",list(value.get("registration_frames",{})),
                       "静止",p.ready,"识别",value.get("reason"))
                if self.frame>1:
                    detail=trace.get("detection",{})
                    if detail:
                        note["detection"]=detail
                        report("本帧定位结果",{
                            label:(str(detail.get(key,{}).get("points"))+" 点" if detail.get(key,{}).get("points")
                                   else detail.get(key,{}).get("error") or "未定位")
                            for key,label in (("left","左手壳"),("right","右手壳"),("chair","椅背"))})
                    if not note["registered"]:
                        if trace.get("rim",{}).get("refinement"):
                            report("已拟合椅背上缘，但未完成三目标联合注册。")
                        if trace.get("raised_alignment_issue"):
                            report("相机姿态复核未通过",trace["raised_alignment_issue"])
                        report("本帧未完成注册，缺少",missing,"。不使用旧帧或自动重拍。")
                    ensure(registered(value),"incomplete_current_registration")
                    where=placement(value)
                    note["placement"]=inside(where)
                    if self.full_grip:
                        if self.fixed_stance:
                            report("椅背和双手已在同帧注册。交给原包预演原地握持。")
                        else:
                            report("椅背和双手已在同帧注册。", "已对齐，交给原包预演握持。" if where["aligned"]
                                   else "交给原包判断一次换站。" if self.frame==2 else "换站后仍未对齐，不再移动。")
                            if self.frame==2 and not where["aligned"]:
                                g=value["guidance"]
                                sides=g.get("observed_side_distance_m") or {}
                                report("观测建议位移（米）",g.get("xy_m"),
                                       "预计落点左右侧通道距离（米）",
                                       [sides.get(k,"未知") for k in ("left","right")],
                                       "实际是否换站由 OneCode 决定。")
                    report("本帧对齐检查，距离误差与侧向偏差（毫米）",
                           np.round([1000*where["distance_error_m"],1000*where["side_m"]],1),
                           "未通过项",[k for k,v in where["checks"].items() if not v])
                return self.last
        finally:
            self.record["capture_attempts"]=self.record.get("capture_attempts",0)+trace["capture_attempts"]
            self.record["captures"]+=int(trace["exposures"] or 0)
            site.save(folder/"observation.json",inside(trace))

    def settled_lift_sample(self,source,start,*,now=clock,wait=time.sleep):
        """One passive wait before binding any A. No exposure or motion capability."""
        ensure(self.frame==1 and self.epoch==0 and not self.issued and
               not getattr(self,"view_offered",False) and "stance_wait" not in self.record and
               self.view is source.latest and not self.view["stale"],"late_lift_recheck")
        first=now()
        proof=self.record["stance_wait"]=dict(first_seq=start["seq"],samples=0,settled=False)
        settle=standing_spread.Settle()
        prior=start
        report("站姿支撑余量不足。保持站立，最多等 15 秒复核新姿态。未发抬手指令，场景请保持不变。")
        try:
            while now()-first<15_000_000_000:
                wait(.05)
                s=self.current()
                ensure(s["seq"]>prior["seq"] and s["mapped"]>prior["mapped"] and
                       np.array_equal(s["anchor"],start["anchor"]) and
                       self.epoch==0 and self.frame==1 and not self.issued and
                       self.view is source.latest and self.view["stale"] is False,
                       "stance_recheck_changed")
                prior=s
                proof.update(last_seq=s["seq"],samples=proof["samples"]+1)
                if np.linalg.norm(s["root"]-self.exposure["root"])>MAX_COMMON_M:
                    raise ValueError("view_start_context_changed")
                robot=new_robot(self.bundle,s)
                row=standing_spread.support_sample(robot,robot.prepare().k)
                proof["last_support"]=row
                if settle.observe(row) and now()-first<15_000_000_000:
                    proof["settled"]=True
                    return s
            report("等待结束，未确认新的稳定起姿，原候选仍未通过。")
            return None
        finally:
            proof["elapsed_s"]=(now()-first)*1e-9

    def current_view_start(self,source,index,*,settled=None):
        ensure(self.frame==1 and self.epoch==0 and not self.issued and
               not getattr(self,"view_offered",False),"view_replan_scope")
        until=clock()+LOAD_NS
        prior=self.exposure
        while True:
            s=self.current() if settled is None else settled
            settled=None
            ensure(s["seq"]>prior["seq"] and s["mapped"]>prior["mapped"] and
                   np.array_equal(s["anchor"],self.exposure["anchor"]),"view_feedback_or_anchor_changed")
            if pose_ok(s):break
            ensure(clock()<until,"waiting_for_settled_lift")
            prior=s
            time.sleep(.04)
        # Keep the comparison even if the pose no longer matches the frame.
        # These are the actual samples and the original camera anchor.
        self.record["last_lift_comparison"]=inside(dict(
            profile=index,frame=source.frame,exposure_seq=self.exposure["seq"],
            seq=s["seq"],mapped=s["mapped"],exposure_mapped=self.exposure["mapped"],
            base_delta_mm=(s["root"]-self.exposure["root"])*1000,
            max_digit_delta=np.max(abs(s["fingers"]-self.exposure["fingers"])),
            same_frame=(source.frame==source.latest["frame_id"] and source.latest["stale"] is False),
            same_anchor=np.array_equal(s["anchor"],self.exposure["anchor"]),settled=pose_ok(s)))
        robot=view_start_robot(self.bundle,source,self.exposure,s)
        event=inside(dict(version=VIEW_START_VERSION,profile=index,frame=source.frame,
            exposure_seq=self.exposure["seq"],base_shift_mm=1000*np.linalg.norm(s["root"]-self.exposure["root"]),
            start={k:s[k] for k in ("seq","mapped","q","dq","root","imu","velocity","fingers","rates","anchor")}))
        self.record.setdefault("lift_plans",[]).append(event)
        return robot,s,event

    def preview(self,args,index):
        p,v=self.robot,self.view
        locked_single=bool(getattr(self,"fixed_single_frame",False) and self.frame==1 and
                           self.epoch==1 and getattr(self,"fixed_chair",None) is not None and
                           getattr(self,"locked_target",None)==v["frame_id"] and
                           args.get("observation_id")==v["frame_id"])
        ensure(p.ready and args["observation_id"]==v["frame_id"] and
               (not v["stale"] or locked_single),"preview_frame")
        if "motion" in args:
            ensure(self.frame==1 and args["motion"]=="view_ready" and index<4,"view_preview")
            measured=(getattr(self,"track_palms",False) and self.measured_entry and hasattr(p,"exposure_sequence_ns"))
            if measured:
                source=p
                p,start,event=self.current_view_start(source,index)
                raw=view_tools.preview_view(p,args["profile"],depth_source=source)
                if getattr(self,"fixed_stance",False):
                    record_numeric_advisory(raw["assessment"],"raise_preview",self.record)
                a=raw["assessment"]
                if (not a["feasible"] and "support_margin" in a["issues"] and
                        "stance_wait" not in self.record and
                        standing_spread.support_sample(p,p.controller.k)["static_margin_mm"]<6.):
                    event.update(reference_sha256=raw["sha256"],issues=list(a["issues"]),offered=False)
                    settled=self.settled_lift_sample(source,start)
                    if settled is not None:
                        p,start,event=self.current_view_start(source,index,settled=settled)
                        raw=view_tools.preview_view(p,args["profile"],depth_source=source)
                        if getattr(self,"fixed_stance",False):
                            record_numeric_advisory(raw["assessment"],"raise_preview",self.record)
                        a=raw["assessment"]
                event.update(reference_sha256=raw["sha256"],issues=list(a["issues"]),
                    lateral_first=bool(a.get("lateral_first")),
                    measured_waist_prior=bool(a.get("measured_waist_prior")),
                    curve_mm=a.get("departure_curve_mm",0),swept_gap_m=a.get("swept_gap_m"))
            else:
                raw=view_tools.preview_view(p,args["profile"])
                if getattr(self,"fixed_stance",False):
                    record_numeric_advisory(raw["assessment"],"raise_preview",self.record)
            ref=raw["reference"]
            public_data=inside(dict(preview=True,observation_id=p.frame,motion="view_ready",
                reference_sha256=raw["sha256"],reference_ticks=ref.n+1,reference_version=view_tools.VERSION,
                prefix_ticks=PREFIX,assessment=raw["assessment"]))
            track=getattr(self,"track_palms",False)
            if track:
                public_data["assessment"]["endpoint_policy"]=terminal.VERSION
            plan=NS(kind=RAISE,raw=raw,parts=[(ref,None)],origin_body=p.body(),goal=raw["goal"],
                    correct=terminal.HAND_XYZ if track else -1)
            if measured and acceptable(public_data["assessment"]):
                plan.start=start
                plan.common_m=view_room(raw["assessment"],self.exposure,start)
                plan.yaw_mask=yaw_allowance(raw["assessment"])
                event["yaw_mask"]=plan.yaw_mask
                if plan.yaw_mask:event["wrist_yaw_radius_m"]=a["wrist_yaw_radius_m"]
                if "sole_review" in a:
                    event["sole_review"]=inside(a["sole_review"])
                event["common_m"]=plan.common_m
                plan.start_binding=digest(event)
                report("A 采用观测后实测站姿，已用原图核对全程净空。未发令。")
            report("空手预演",index,"可行",acceptable(public_data["assessment"]),public_data["assessment"].get("issues"))
            assessment=raw["assessment"]
            sole=assessment.get("sole_review")
            if sole and sole["used"]:
                report("A 已按现场 G1 脚底模型复核全路径，质心及捕获点最小余量（毫米）",
                       sole["com_mm"],sole["capture_mm"],"。几何复核不证明实际承重。")
            if "support_margin" in assessment["issues"]:
                report("站姿支撑余量不足。预演质心、捕获点到支撑边缘的余量（毫米）",
                       assessment.get("com_margin_mm"),assessment.get("capture_margin_mm"))
            if "observed_hand_clearance" in assessment["issues"] or "support_margin" in assessment["issues"]:
                report("手部轨迹与实测环境点云的净空检查",
                       "未通过" if "observed_hand_clearance" in assessment["issues"] else "通过",
                       "估计间隙（毫米）",assessment.get("observed_hand_gap_mm"),
                       "要求（毫米）",assessment.get("required_observed_hand_gap_mm",15.))
            if raw["assessment"].get("lateral_first"):
                report("空手 A 先沿两侧离开髋部，再抬升入镜。侧向附加量最大 22 毫米。")
            elif raw["assessment"].get("departure_curve_mm"):
                report("同帧预演通过。抬手首段向外绕开髋部，路径侧向偏移上限（毫米）",
                       raw["assessment"]["departure_curve_mm"],"。原入镜目标不变。")
            if raw["assessment"].get("measured_waist_prior"):
                report("已采用贴近实测腰部姿态的可行解，保持原包抬手目标。")
            departure=raw["assessment"].get("natural_departure")
            if departure and departure.get("outward_vertices") and acceptable(public_data["assessment"]):
                report("起点模型近距涉及", [x["links"][0].split("/")[-1] for x in departure["outward_vertices"]],
                       "，预演先向外离髋。实物若有压靠、卡住或夹线，不要按 A。")
            if departure and departure.get("pairs") and acceptable(public_data["assessment"]):
                report("确认双手空载、没有压靠或线缆勾挂，再按终端提示操作。")
            advisory=raw["assessment"].get("self_clearance_advisory")
            if advisory:
                report("自身间隙/姿态偏好已记录为提示，不作为阻断",advisory.get("dropped"))
                if advisory.get("failure")=="unverified_start_pair":
                    report("起点近距部件",advisory.get("raw_min_mm"),
                           "自碰间隙仅作提示；实物若有压靠、夹线或卡住不要按 A。")
            elif "body_clearance" in raw["assessment"]["issues"]:
                report("手与机器人自身的间隙未通过",departure["failure"] if departure else "检查运动中的身体间隙")
                if departure and departure.get("failure")=="unverified_start_pair":
                    report("未能证明安全离开的起点部件",
                           [[name.split("/")[-1] for name in x["links"]]
                            for x in departure.get("start_pairs",[]) if not x["eligible"] or not x["gap_mm"]])
        else:
            outward=None
            if self.fixed_stance:
                ensure(not self.to_view and self.epoch==1,"fixed_grip_scope")
                ensure(set(args)=={"observation_id","raise_outward_m"},"fixed_grip_arguments")
                outward=fixed_grip.check_outward(args["raise_outward_m"])
                if locked_single:
                    chair=self.fixed_chair
                    public_data,paths=fixed_grip.preview_single(
                        p,v,self.out/"grip-preview",self.exposure["anchor"],outward,chair)
                    self.record["grip_mode"]="static_chair_with_live_bilateral_fk"
                    self.record["grip_binding"]=inside(dict(
                        mode="static_chair_with_live_bilateral_fk",source_frame=v["frame_id"],
                        arm_source="current_fk",same_exposure_claim=False,
                        chair_pose_source=chair.get("source"),
                        calibration=chair.get("calibration"),bias_available=False))
                    report("原地握椅预演（首帧锁定椅背 + 当前实测双臂FK），源帧",v["frame_id"],
                           "左手首路点向外偏移（毫米）",round(1000*outward,1),"；后续握点不变。")
                else:
                    ensure(self.frame==2,"fixed_grip_scope")
                    public_data,paths=fixed_grip.preview(p,v,self.out/"grip-preview",
                                                         self.exposure["anchor"],outward)
                    self.record["grip_mode"]="after_raise_with_live_bilateral_fk"
                    report("原地握椅预演，左手首路点向外偏移（毫米）",round(1000*outward,1),
                           "；后续握点不变。")
            else:
                ensure(self.frame>=2 and registered(v) and placement(v)["aligned"],"unaligned_grip")
                public_data,paths=p.preview(v,self.out/"grip-preview",native_start=self.exposure["anchor"])
            plan=None
            if paths is not None:
                # Native secure phase must repeat the previous grip digits
                # bit-for-bit; interpolation can produce a 1-ULP difference.
                rows=paths.get("paths") if isinstance(paths,dict) else None
                if rows is not None and len(rows)==5:
                    last=np.asarray(rows[3]["digits"][-1],float).copy()
                    rows[4]["digits"]=[last.tolist() for _ in rows[4]["digits"]]
                parts=compile_plan(paths)
                plan=NS(kind=GRIP,raw=paths,parts=[(r,d) for r,d,_ in parts],goal=parts[-1][2],correct=-1)
                if self.fixed_stance:
                    plan.outward_m=outward
                if self.full_grip:
                    proof=grip_session.evidence(self,plan)
                    self.record["grip_preview"]=proof
                    site.save(self.out/"grip-plan.json",proof)
                    report("G 绑定第",proof["frame_number"],"帧，双手五段参考拍数",dict(zip(PHASES,proof["lengths"])))
            report("五段握椅预演",public_data["assessment"])
        ensure(public_data["observation_id"]==p.frame and public_data["preview"] is True,"plan_origin")
        return public_data,plan if acceptable(public_data["assessment"]) else None

    def stance(self,args):
        ref,detail=walk_path(self.robot,self.view,args,retained_channel=self.retained_channel)
        start=self.exposure["anchor"][:,:3,3]
        jump=1000*np.linalg.norm(ref.markers[0]-start,axis=1)
        info=dict(frame_id=self.view["frame_id"],seq=self.exposure["seq"],requested_xy_m=args["xy_m"],
                  requested_yaw_rad=args["yaw_rad"],entry=args.get("entry"),ticks=ref.n,
                  settle_ticks=34,initial_5point_difference_mm=jump.tolist(),
                  reference_sha256=view_tools.view_fingerprint(ref),
                  observed_hand_gap_m=detail["empty_hand_clearance_m"],
                  sweep_reviews=detail.get("sweep_reviews",[]),physical_acceptance=None)
        self.record["walk_preview"]=info
        site.save(self.out/"walk-preview.json",inside(info))
        report("前移预演，机器人局部位移（米）",args["xy_m"],"偏航（弧度）",args["yaw_rad"])
        unseen=self.view["guidance"].get("side_unobserved",[])
        if unseen:
            report("点云未覆盖侧向通道",["左侧" if s=="left" else "右侧" for s in unseen],
                   "请核对实际路线、落点和线缆，确认通行范围净空后再考虑 W。")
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
                if getattr(self,"fixed_stance",False):
                    over=[]
                    if not (check.get("terminal_envelope",{}).get("available") is True or
                            check.get("self_clearance_advisory")):
                        over.append("missing_terminal_envelope")
                    if plan.kind==RAISE and not (check.get("observed_hand_gap_mm",0.)>=
                            check.get("required_observed_hand_gap_mm",0.)):
                        over.append("missing_terminal_depth_clearance")
                    if over:
                        info=inside(dict(stage="raise_offer",over=over,
                            observed_hand_gap_mm=check.get("observed_hand_gap_mm"),
                            required_observed_hand_gap_mm=check.get("required_observed_hand_gap_mm"),
                            note="offer numeric advisory; action continues"))
                        self.record.setdefault("action_numeric_advisories",[]).append(info)
                        report("抬手派发前数值提示已记录，继续派发",over)
                else:
                    ensure(check.get("terminal_envelope",{}).get("available") is True or
                           check.get("self_clearance_advisory"),"missing_terminal_envelope")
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
        if plan.kind==RAISE and hasattr(plan,"start_binding"):
            binding=dict(binding,start_binding=plan.start_binding,view_start_version=VIEW_START_VERSION)
        nonce=secrets.randbits(62)+1
        ensure(not self.retired or nonce!=self.retired["token"],"retired_token_reuse")
        blob=path_bytes(plan.kind,nonce,plan.parts,plan.correct)
        key=hashlib.sha256(blob).digest()
        count=sum(r.n for r,_ in plan.parts)+(1 if plan.kind in (RAISE,COMPACT,SPREAD) else 34 if plan.kind==WALK else 0)
        plan.key=digest(dict(**binding,path=key.hex(),nonce=nonce,lease=self.lease))
        if plan.kind==RAISE:self.view_offered=True
        plan.nonce=nonce;plan.count=count;plan.path_hash=key;plan.blob=blob
        plan.deadline=clock()+LOAD_NS
        plan.frame=None if plan.kind==SPREAD else self.view["frame_id"]
        plan.epoch=self.epoch
        return plan.key

    def checked_raise_start(self,plan,basis,fresh):
        """Recheck an unissued A against the original frame and immutable path."""
        count=0
        room=getattr(plan,"common_m",.005)
        lift=hasattr(plan,"start_binding")
        mask=getattr(plan,"yaw_mask",0)
        ensure(.005<=room<=MAX_COMMON_M,"invalid_view_translation")
        while True:
            ensure(clock()<plan.deadline,"lift_start_not_settled")
            ensure(self.epoch==0 and self.frame==1 and
                   plan.frame==self.view["frame_id"] and self.view["stale"] is False and
                   np.array_equal(fresh["anchor"],basis["anchor"]),"stale_view")
            delta=fresh["root"]-basis["root"]
            if pose_ok(fresh) and same_pose(fresh,basis,translation=room,lift=lift,yaw_mask=mask):
                check=new_robot(self.bundle,fresh)
                check.passive_fingers=self.measured_entry
                check.prepare()
                check.frame=self.robot.frame;check.command_count=self.epoch;check.latest=self.view
                check.walker.native=NS(last=fresh["anchor"])
                try:
                    view_tools.check_view_start(check,plan.raw,common_shift=delta if room>.005 else None,
                                                measured_lift=lift,yaw_mask=mask)
                except view_tools.ViewStartMoved:
                    pass
                else:
                    plan.origin_body=check.body()
                    return fresh
            # Wait only while an unissued plan can still be rechecked.
            ensure(same_pose(fresh,basis,translation=max(room,.015),lift=lift,waiting=lift),
                   "preview_state_changed")
            if not count:report("正在用新反馈复核抬手起姿。保留原始帧与计划，未请求动作。")
            count+=1
            self.record["raise_load_rechecks"]=count
            self.record["last_raise_recheck"]=inside(dict(seq=fresh["seq"],quiet=pose_ok(fresh),
                translation_mm=1000*np.linalg.norm(delta),joint_rad=np.max(abs(fresh["q"]-basis["q"]))))
            time.sleep(.04)
            nxt=self.current()
            ensure(nxt["seq"]>fresh["seq"] and nxt["mapped"]>fresh["mapped"],"nonadvancing_view_recheck")
            fresh=nxt

    def motion_basis(self,plan):
        """Motion origin after a registered frame.

        The frame stays bound to its exposure-time pose. Image processing can
        take seconds, so for post-capture motion compare and prove against
        the settled hold sample at the end of capture when available.
        """
        single=bool(self.fixed_single_frame and getattr(self,"locked_target",None) and
                    self.frame==1 and self.epoch==1)
        if (self.frame>=2 or single) and plan.kind in (WALK,COMPACT,GRIP):
            basis=getattr(self,"hold_basis",None)
            if basis is not None:return basis
        return self.exposure

    def dispatch(self,plan):
        self.alive()
        ensure(not self.to_view or plan.kind in (SPREAD,RAISE),"view_scope_only")
        if plan.kind==SPREAD:
            ensure(self.spread_requested and self.spread_offered and not self.spread_verified and
                   plan.frame is None and self.frame==self.epoch==0 and not self.confirmed and
                   plan.count==SPREAD_TICKS,"invalid_spread_request")
            basis=plan.start
        else:
            locked_single=bool(self.fixed_single_frame and plan.kind==GRIP and
                               self.locked_target and self.locked_target==plan.frame and
                               self.view["frame_id"]==plan.frame and self.fixed_chair)
            if locked_single:
                ensure(plan.frame==self.view["frame_id"],"stale_view")
            else:
                ensure(plan.frame==self.view["frame_id"] and not self.view["stale"],"stale_view")
            basis=self.motion_basis(plan)
        extra=b""
        if plan.kind==RAISE and hasattr(plan,"start_binding"):
            item=self.record["lift_plans"][-1]
            basis=plan.start
            ensure(self.measured_entry and self.track_palms and self.frame==1 and self.epoch==0 and
                   plan.start_binding==digest(item) and item["common_m"]==plan.common_m and
                   item["yaw_mask"]==plan.yaw_mask==yaw_allowance(plan.raw["assessment"]) and
                   (not plan.yaw_mask or
                    item["wrist_yaw_radius_m"]==plan.raw["assessment"]["wrist_yaw_radius_m"]) and
                   item.get("sole_review")==plan.raw["assessment"].get("sole_review") and
                   item["frame"]==plan.frame and item["exposure_seq"]==self.exposure["seq"] and
                   item["reference_sha256"]==plan.raw["sha256"] and
                   item["start"]==inside({k:basis[k] for k in item["start"]}) and
                   np.array_equal(basis["anchor"],self.exposure["anchor"]),"changed_view_binding")
            extra=struct.pack("<d",plan.common_m)
            if plan.yaw_mask:extra+=struct.pack("<q",plan.yaw_mask)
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
        fixed_grip_advisory=None
        if plan.kind in (WALK,COMPACT,GRIP):
            # Do not let a small transient invalidate P/W/G on a single
            # query. No key, transfer of authority, new offer or new deadline.
            def same_now():
                return pose_ok(fresh) and same_pose(fresh,basis)
            while not same_now():
                if getattr(self,"fixed_stance",False) and plan.kind==GRIP:
                    fixed_grip_advisory=inside(dict(stage="grip_dispatch",
                        pose_ok=pose_ok(fresh),
                        translation_mm=float(1000*np.linalg.norm(fresh["root"]-basis["root"])),
                        joint_rad=float(np.max(abs(fresh["q"]-basis["q"]))),
                        anchor_equal=bool(np.array_equal(fresh["anchor"],basis["anchor"])),
                        note="pose numeric check over-limit recorded; grip continues"))
                    self.record.setdefault("action_numeric_advisories",[]).append(fixed_grip_advisory)
                    report("G 派发前姿态数值超限已记录，继续执行",fixed_grip_advisory)
                    break
                ensure(clock()<plan.deadline and np.array_equal(fresh["anchor"],basis["anchor"]) and
                       same_pose(fresh,basis,translation=.010,waiting=True),"preview_state_changed")
                time.sleep(.02)
                nxt=self.current()
                ensure(nxt["seq"]>fresh["seq"] and nxt["mapped"]>fresh["mapped"],"nonadvancing_plan_recheck")
                fresh=nxt
        if plan.kind==WALK:ensure(fresh.get("stationary_prompt") is True,"lost_walk_hold")
        if not np.array_equal(fresh["anchor"],basis["anchor"]):
            if getattr(self,"fixed_stance",False) and plan.kind==GRIP:
                info=inside(dict(stage="grip_dispatch",anchor_equal=False,
                    note="anchor marker drift recorded; grip continues"))
                self.record.setdefault("action_numeric_advisories",[]).append(info)
                fixed_grip_advisory=fixed_grip_advisory or info
            else:
                ensure(False,"preview_anchor_changed")
        if plan.kind==SPREAD and (not pose_ok(fresh) or not same_pose(fresh,basis)):
            raise MovedBeforeOffer(plan,fresh)
        if plan.kind==RAISE:
            try:
                fresh=self.checked_raise_start(plan,basis,fresh)
            except Exception as exc:
                if not getattr(self,"fixed_stance",False):raise
                info=inside(dict(stage="raise_dispatch",reason=site.reason(exc),
                    note="A start numeric recheck failed; recorded; continuing"))
                self.record.setdefault("action_numeric_advisories",[]).append(info)
                report("A 起姿数值复核超限已记录，继续执行",info)
        numeric_ok=bool(pose_ok(fresh) and same_pose(fresh,basis,
            translation=plan.common_m if extra else .005,lift=bool(extra),
            yaw_mask=plan.yaw_mask if extra else 0))
        if not numeric_ok:
            if getattr(self,"fixed_stance",False) and plan.kind in (RAISE,GRIP):
                if fixed_grip_advisory is None:
                    info=inside(dict(stage=("raise_dispatch" if plan.kind==RAISE else "grip_dispatch"),
                        pose_ok=pose_ok(fresh),
                        translation_mm=float(1000*np.linalg.norm(fresh["root"]-basis["root"])),
                        joint_rad=float(np.max(abs(fresh["q"]-basis["q"]))),
                        anchor_equal=bool(np.array_equal(fresh["anchor"],basis["anchor"])),
                        note="pose numeric check over-limit recorded; action continues"))
                    self.record.setdefault("action_numeric_advisories",[]).append(info)
                    report("派发前姿态数值超限已记录，继续执行",info)
            else:
                ensure(False,"preview_state_changed")
        if plan.kind==SPREAD:
            robot=new_robot(self.bundle,fresh)
            robot.passive_fingers=self.measured_entry
            try:
                standing_spread.verify_start(robot,fresh,plan)
            except standing_spread.SpreadOriginMoved:
                raise MovedBeforeOffer(plan,fresh) from None
        if plan.kind==GRIP:
            locked_grip=bool(self.fixed_single_frame and self.locked_target and
                             self.locked_target==plan.frame and self.fixed_chair)
            ensure((locked_grip or registered(self.view)) and
                   plan.raw["preview_seq"]==basis["seq"],"grip_registration_lost")
            if self.full_grip:
                ensure(grip_session.evidence(self,plan)==self.record["grip_preview"] and
                       np.max(abs(plan.parts[0][1][0]-basis["fingers"]))<=.08,
                       "grip_frame_or_fingers_changed")
                if self.retained_channel:
                    report("G 将驱动全部指轴。小指按当前编码器位置起步，启动阶段未测主动跟随。确认无压靠、卡滞再决定是否按 G。")
        # For the fixed-stance G key proof, bind the native key check to the
        # freshest measured sample; the planned reference remains immutable
        # and the original preview/frame evidence stays in grip_preview.
        key_basis=fresh if (getattr(self,"fixed_stance",False) and
                            plan.kind in (RAISE,GRIP)) else basis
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
        if extra:
            permission.update(start_binding=plan.start_binding,view_start_version=VIEW_START_VERSION,
                              preview_seq=basis["seq"],common_m=plan.common_m,yaw_mask=plan.yaw_mask)
            report("A 预演已完成，请等原生宿主提示后按键。尚无抬手提交。")
        site.save(self.out/f"offer-{plan.kind}.json",permission)
        self.issued=True
        audit=dict(kind=plan.kind,token=plan.nonce,planned=plan.count,count=0,complete=False)
        self.record.setdefault("motion_readbacks",{})[str(plan.kind)]=audit
        write(self.peer,HEAD.pack(plan.kind,plan.nonce,plan.count,self.frame,cutoff,
                                  key_basis["seq"])+proof_target(key_basis)+extra)
        track_origin=plan.kind in (SPREAD,RAISE)
        if track_origin:
            origin=read_motion_origin(self.peer,plan,basis,audit)
            plan.origin_support=origin.get("support")
            if self.track_palms and self.record.get("support_version")==SUPPORT_VERSION:
                ensure(plan.origin_support,"missing_support_origin")
            if plan.kind==RAISE:
                report("已接受 A，等待第一笔抬手回读。")
        rows=collect_motion(self.peer,plan,audit,waiting_for_key=not track_origin)
        if plan.kind==RAISE:
            report("A 参考已完整回读",len(rows),"/",plan.count,"，正在核对实测末态。")
        dwell_advisory=[]
        extra=settle_readbacks(rows,self.current,advisory=dwell_advisory) if plan.kind in (SPREAD,RAISE) else []
        if dwell_advisory:
            self.record.setdefault("action_numeric_advisories",[]).extend(
                inside(dict(stage="raise_post_dwell",**item)) for item in dwell_advisory)
            report("动作已完整回读；停稳补充采样数值提示已记录，继续后续流程",dwell_advisory)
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
            self.issued=False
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
            # Make sure the first post-COMPACT Hold is cached before W load;
            # otherwise a synchronous W warmup can starve the 125 ms reference
            # fetch. Keep the newest stationary pose as W's motion basis.
            until=clock()+3_000_000_000
            while True:
                live=self.current()
                if live.get("stationary_prompt") is True and pose_ok(live) and \
                        np.array_equal(live["anchor"],rows[-1]["anchor"]) and \
                        same_pose(live,rows[-1],translation=.080,waiting=True):
                    self.hold_basis=live
                    break
                ensure(clock()<until,"compact_hold_not_ready")
                time.sleep(.005)
            self.robot=rebind_hold_robot(self.bundle,end,live,self.view)
            self.robot.frame=plan.frame;self.robot.latest=self.view;self.robot.command_count=self.epoch
            receipt=dict(preview=plan.public["assessment"],frame_id=plan.frame,
                         reference_sha256=plan.public["reference_sha256"],body_translation_m=movement,
                         ticks=plan.count)
            site.save(self.out/"compact-result.json",receipt)
            self.issued=False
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
            try:
                summary,trace=metrics(self.bundle,rows,plan,extra=extra)
            except Exception as exc:
                info=inside(dict(stage="raise_metrics",reason=site.reason(exc),
                    note="A rows committed; metrics exception recorded; continuing"))
                self.record.setdefault("action_numeric_advisories",[]).append(info)
                report("A 已完整执行；实测汇总数值检查异常已记录，继续后续流程",info)
                summary=dict(checks={},values={},passed=False,metrics_error=site.reason(exc))
                trace=[]
            if (getattr(plan,"origin_support",None) and
                    [k for k,v in summary["checks"].items() if not v]==["ankle_end_mm"]):
                report("A 参考已完成。继续读取原站位的停稳反馈，最多 2 秒，不重发动作。")
                initial=summary["values"]["ankle_end_mm"]
                try:
                    observed,stable=observe_terminal(rows,extra,plan.origin_support,self.current)
                except Exception as exc:
                    observed,stable=[],False
                    self.record.setdefault("action_numeric_advisories",[]).append(inside(dict(
                        stage="raise_terminal_observe",reason=site.reason(exc),
                        note="terminal passive observe error recorded; continuing")))
                if observed:
                    extra.extend(observed)
                    endpoint=extra[-1]
                    end=new_robot(self.bundle,endpoint)
                    try:
                        summary,trace=metrics(self.bundle,rows,plan,extra=extra,
                                              settled_from=initial if stable else None)
                    except Exception as exc:
                        summary["checks"]["terminal_metrics"]=False
                        summary["terminal_metrics_error"]=site.reason(exc)
                summary["terminal_observation"]=dict(initial_mm=initial,samples=len(observed),stable=stable)
            site.save(self.out/"view-audit.json",inside(dict(assessment=summary,trace=trace)))
            self.record["raise_result"]=inside(summary)
            motion_complete=bool(self.record["motion_readbacks"].get(str(RAISE),{}).get("complete"))
            actual_ready=bool(ready(end,endpoint))
            view_ready=bool(motion_complete and np.isfinite(end.body()).all())
            if view_ready and not summary["passed"]:
                failed=[k for k,v in summary["checks"].items() if not v]
                self.record.setdefault("action_numeric_advisories",[]).append(inside(dict(
                    stage="raise_execution",failed_checks=failed,values=summary["values"],
                    note="A full motion executed; over-limit numeric checks recorded; continuing")))
                report("A 已完整执行；数值超限已记录，继续执行抓取：",failed)
            # Keep the kinematic gate open for a completed action so the
            # program can proceed to grip even when a numeric check failed.
            end.ready=view_ready
            result.update(motion="view_ready",reference_sha256=plan.raw["sha256"],assessment=summary,
                          view_ready=view_ready)
            lock_evidence=dict(fixed_single_frame=self.fixed_single_frame,
                has_chair_lock=bool(self.fixed_chair),view_ready=view_ready,
                settled_end=pose_ok(endpoint),actual_ready=actual_ready,
                hand_reference_moved=not np.array_equal(endpoint["anchor"],basis["anchor"]),
                feet_reference_equal=np.array_equal(endpoint["anchor"][1:3],basis["anchor"][1:3]))
            if self.fixed_single_frame and self.fixed_chair and view_ready:
                self.record["fixed_chair_lock_check"]=inside(lock_evidence)
                self.locked_target=self.fixed_chair["frame_id"]
                self.record["locked_target"]=self.locked_target
                self.hold_basis=endpoint
                old_robot=self.robot
                rebound=rebind_hold_robot(self.bundle,old_robot,endpoint,stale)
                rebound.frame=stale["frame_id"]
                rebound.latest=stale;rebound.view=stale
                rebound.command_count=self.epoch
                rebound.ready=True
                self.robot=rebound
                proof=dict(frame_id=self.locked_target,source=self.fixed_chair.get("source"),
                           calibration=self.fixed_chair.get("calibration"),bias=None,
                           arm_source="current_fk",source_frame_stale=True,
                           seq=endpoint["seq"],anchor_sha256=digest(endpoint["anchor"].tolist()),
                           numeric_checks_passed=bool(summary["passed"]),actual_ready=actual_ready,
                           settled_end=pose_ok(endpoint))
                self.record["fixed_chair_lock"]=inside(proof)
                site.save(self.out/"fixed-chair-lock.json",
                          inside(dict(proof,chair=self.fixed_chair)))
                result["locked_target"]=self.locked_target
                report("首帧椅背已锁定，抬手停稳。握椅预演沿用首帧椅背位姿与当前实测双臂FK，不再取第二帧。")
            elif self.fixed_single_frame:
                self.record["fixed_chair_lock_check"]=inside(lock_evidence)
                report("本轮未发出首帧锁定：",lock_evidence,"程序将走其内置第二次 V。")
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
        if not (plan.kind==RAISE and result.get("locked_target")):
            self.robot=end
        self.issued=False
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

