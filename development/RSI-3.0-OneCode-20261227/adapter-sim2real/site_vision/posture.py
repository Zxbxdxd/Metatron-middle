"""g0010 entry diagnosis from encoder and IMU rows. No camera or motor output."""
from common import *
import field_view

def stance_geometry(robot):
    """Frame-local standing diagnostic. The sole set is from the existing
    two-shoe geometric planner. This supplies neither contact nor force."""
    from rsi_sim2real import paired_reach
    k=robot.prepare().k
    soles=k.poses(robot.body())[:2]
    groups=paired_reach.soles(k,soles)
    cloud=np.vstack(groups)
    heights=[float(block[:,2].min()) for block in groups]
    com=k.scratch.subtree_com[k.root].copy()
    margin=paired_reach.support_margin(cloud,com,(0.,0.))["com_margin_m"]
    feet=k.scratch.xpos[list(k.feet)].copy()
    center=feet.mean(axis=0)
    facing=k.scratch.xmat[k.torso].reshape(3,3)[:2,0]
    facing=facing/np.linalg.norm(facing)
    offset=float((com[:2]-center[:2])@facing)
    ensure(np.isfinite([margin,*heights,offset]).all(),"invalid_stance_diagnostic")
    return dict(com_margin_mm=float(margin*1000),sole_height_difference_mm=1000*abs(heights[0]-heights[1]),
                com_forward_of_ankle_midpoint_mm=1000*offset,sole_candidates=[len(x) for x in groups],
                source="IMU + joint encoders, two-foot geometry",foot_load_measured=False,
                advisory_only=True,seq=robot.seq)

def relative_to_anchor(robot,anchor):
    five=robot.walker.measured()[0]
    delta=1000*(five[:,:3,3]-anchor[:,:3,3])
    ensure(delta.shape==(5,3) and np.isfinite(delta).all(),"invalid_anchor_observation")
    return dict(seq=robot.seq,mapped_ns=robot.ns,
                anchor="initial_R1",estimated_ankle_xy_mm=np.linalg.norm(delta[1:3,:2],axis=1).tolist(),
                delta_mm=dict(zip(("torso","left_ankle","right_ankle","left_wrist","right_wrist"),delta.tolist())),
                method="VIO + IMU + FK",foot_load_measured=False,slip_verified=None)

def model_gaps(robot):
    """Nearest arm-to-body pairs at the measured start, using the preview hulls."""
    from collision_shell import corrected_pairs
    controller=robot.prepare()
    q=robot.body()
    result={}
    for side,hull in zip(("left","right"),controller.hulls,strict=True):
        pairs=corrected_pairs(hull,q)
        if not pairs:
            # The planner only returns pairs closer than 5 mm.
            result[side]=None
            continue
        a,b=min(pairs,key=lambda k:pairs[k][1])
        names=[robot.m.body(int(robot.m.geom_bodyid[g])).name.split("/")[-1] for g in (a,b)]
        raw,estimate,source=pairs[a,b]
        gap=round(float(1000*estimate),3)
        ensure(np.isfinite(gap),"invalid_body_clearance")
        result[side]=dict(links=names,gap_mm=gap,raw_gap_mm=round(float(1000*raw),3),
            method=source or "original",unresolved=bool(estimate<=0.),
            checked=[dict(geoms=list(map(int,pair)),original_mm=float(1000*x),
                          lower_mm=float(1000*y),method=method)
                     for pair,(x,y,method) in pairs.items() if method])
    return result

def checks(robot):
    measured=robot.sense()
    five=robot.walker.measured()[0]
    chest=five[0]
    values={}
    for side,sign in (("left",1),("right",-1)):
        h=measured["hands"][side]
        p=np.asarray(h["fk"])
        relative=chest[:3,:3].T@p[:3,0]
        arm_height=p[2,3]-chest[2,3]
        across=sign*(p[:3,3]-chest[:3,3])@chest[:3,1]
        inward=-sign*relative[1]
        tests={"手指开度":max(abs(h["command_rad"]))<=.15,
               "手指跟随":max(abs(h["command_rad"]-h["encoder_rad"]))<=.085,
               "手掌高度":-.26<arm_height<-.08,"掌心向内":inward>=.8,
               "手指向下":p[2,2]<=-.8,"手掌横向位置":.12<across<.32}
        values[side]=dict(inward_cos=float(inward),inward_deg=float(np.degrees(np.arccos(np.clip(inward,-1,1)))),
            direction_torso=relative.tolist(),height_m=float(arm_height),lateral_m=float(across),
            fingers_down=float(-p[2,2]),issues=[k for k,ok in tests.items() if not ok])
    try:
        field_view.check_empty(measured,chest)
        eligible=True
    except ValueError:
        eligible=False
    ensure(eligible==all(not v["issues"] for v in values.values()),"posture_diagnostic_disagreement")
    result=dict(version="natural-inward/2",ready=eligible,sides=values,
                field_hand_mount=robot.cfg["field_hand_mount"],initial_body_gaps=model_gaps(robot),
                source="encoder_and_imu_fk",load_measured=False,physical_acceptance=None)
    try:result["stance_geometry"]=stance_geometry(robot)
    except (ValueError,ArithmeticError,RuntimeError) as exc:
        result["stance_geometry_unavailable"]=site.reason(exc)
    return result

def field_reading(robot):
    # Store the actual shape for diagnosis, with no hand-style admission test.
    readings=robot.sense()["hands"]
    result=dict(version="measured-hand-shape/1",seq=robot.seq,stamp_ns=robot.ns,
        source="encoder",measured_rad={key:np.asarray(h["encoder_rad"]).tolist()
                                        for key,h in readings.items()},
        field_hand_mount=robot.cfg["field_hand_mount"],load_measured=False,
        physical_acceptance=None)
    try:result["stance_geometry"]=stance_geometry(robot)
    except (ValueError,ArithmeticError,RuntimeError) as exc:
        result["stance_geometry_unavailable"]=site.reason(exc)
    return result

def explain(result,phase):
    print(phase,"双手反馈已读取。",flush=True)
    stance=result.get("stance_geometry")
    if stance:
        print("双脚模型静态余量",round(stance["com_margin_mm"],1),"mm，双脚底面高度差",
              round(stance["sole_height_difference_mm"],1),"mm。仅为姿态估计，未测足载。",flush=True)
        if stance["com_margin_mm"]<0 or stance["sole_height_difference_mm"]>12:
            print("模型提示起姿可能需要移脚调整。确认实际承重、独立防跌与可用行程。"
                  "如有疑问请停止，勿在带力时调整。",flush=True)

def from_lanes(bundle,lanes,*,field=False):
    body=lanes["B"][-1]
    hands=[lanes[k][-1] for k in ("L","R")]
    t=int(body[1])
    ensure(all(abs(t-int(v[1]))<40_000_000 for v in hands) and body[8]==body[9],"posture_window_unpaired")
    s=dict(seq=int(body[5]),mapped=t,imu=np.asarray(body[10:17],float),q=np.asarray(body[17::4],float),
        dq=np.asarray(body[18::4],float),fingers=np.array(hands[0][5::4]+hands[1][5::4],float),
        rates=np.array(hands[0][6::4]+hands[1][6::4],float),velocity=np.zeros(3),root=np.zeros(3))
    return (field_reading if field else checks)(Measured(bundle,s))

def before_owner(bundle,out,snapshot):
    cap=snapshot["capture"]
    ref=snapshot["files"]["states.txt"]
    path=next((f for f in out.rglob('states.txt') if f.resolve()==f and site.fingerprint(f)==ref),None)
    ensure(path is not None,"missing_posture_window")
    lanes=site.diagnose.parse(path.read_bytes(),cap["start_ns"],cap["end_ns"])
    result=from_lanes(bundle,lanes,field=True)
    site.save(out/"hands-before-S.json",result)
    explain(result,"S 前")
    return result

def passive(bundle):
    import threading,tempfile
    from station import PENDING
    with site.exclusive() as fd:
        ensure(not os.path.lexists(PENDING),"controller_active")
        wire=site.field_read.wire()
        out=Path(tempfile.mkdtemp(prefix="chair3-hand-pose-",dir=PENDING.parent))
        ready=threading.Event()
        ready.set()
        lanes,cap=site.states(fd,out,ready)
        ensure(cap["complete"] and wire==site.field_read.wire(),"missing_feedback_or_wire")
        for lane,rows in lanes.items():
            flags=site.diagnose.analyze(lane,rows)["issues"]
            ensure(not set(flags)-{"tick_gap","dequeue_gap_over_2.5ms_reference","source_gap_over_reference"},
                   "sensor_fault "+str(flags))
        result=from_lanes(bundle,lanes,field=True)
        site.save(out/"posture.json",dict(result,writer=False,captures=0))
        explain(result,"只读")
        print(out/"posture.json")
        return 0

