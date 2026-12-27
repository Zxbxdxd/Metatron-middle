"""g0010 entry diagnosis from encoder and IMU rows. No camera or motor output."""
from common import *
import field_view

def model_gaps(robot):
    """Nearest arm-to-body pairs at the measured start, using the preview hulls."""
    controller=robot.prepare()
    q=robot.body()
    result={}
    for side,hull in zip(("left","right"),controller.hulls,strict=True):
        pairs=hull.gaps(q)
        if not pairs:
            # The planner only returns pairs closer than 5 mm.
            result[side]=None
            continue
        a,b=min(pairs,key=pairs.get)
        names=[robot.m.body(int(robot.m.geom_bodyid[g])).name.split("/")[-1] for g in (a,b)]
        gap=round(float(1000*pairs[a,b]),3)
        ensure(np.isfinite(gap),"invalid_body_clearance")
        result[side]=dict(links=names,gap_mm=gap)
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
    return dict(version="natural-inward/2",ready=eligible,sides=values,
                field_hand_mount=robot.cfg["field_hand_mount"],initial_body_gaps=model_gaps(robot),
                source="encoder_and_imu_fk",load_measured=False,physical_acceptance=None)

def explain(result,phase):
    print(phase,"双手起姿核对，安装配置",result["field_hand_mount"]["id"],
          "掌心向内夹角应不超过 36.87°。",flush=True)
    for side,label in (("left","左"),("right","右")):
        v=result["sides"][side]
        normal=np.array(v["direction_torso"])
        direction=(("向前","向后"),("向左","向右"),("向上","向下"))
        axis=int(abs(normal).argmax())
        facing="朝大腿" if "掌心向内" not in v["issues"] else direction[axis][int(normal[axis]<0)]
        print(label+"掌",facing,"与向内方向夹角",round(v["inward_deg"],1),"°",
              "不符合 "+"、".join(v["issues"]) if v["issues"] else "通过",flush=True)
    if not result["ready"]:
        print("要求双臂自然垂下、手指朝下、两掌心朝各自大腿。只在控制已退出、设备可靠承托且现场流程允许时核实姿态。"
              "若实物已朝内而模型仍显示朝后，应核实手部安装标定。",flush=True)

def from_lanes(bundle,lanes):
    body=lanes["B"][-1]
    hands=[lanes[k][-1] for k in ("L","R")]
    t=int(body[1])
    ensure(all(abs(t-int(v[1]))<40_000_000 for v in hands) and body[8]==body[9],"posture_window_unpaired")
    s=dict(seq=int(body[5]),mapped=t,imu=np.asarray(body[10:17],float),q=np.asarray(body[17::4],float),
        dq=np.asarray(body[18::4],float),fingers=np.array(hands[0][5::4]+hands[1][5::4],float),
        rates=np.array(hands[0][6::4]+hands[1][6::4],float),velocity=np.zeros(3),root=np.zeros(3))
    return checks(Measured(bundle,s))

def before_owner(bundle,out,snapshot):
    cap=snapshot["capture"]
    ref=snapshot["files"]["states.txt"]
    path=next((f for f in out.rglob('states.txt') if f.resolve()==f and site.fingerprint(f)==ref),None)
    ensure(path is not None,"missing_posture_window")
    lanes=site.diagnose.parse(path.read_bytes(),cap["start_ns"],cap["end_ns"])
    result=from_lanes(bundle,lanes)
    site.save(out/"hands-before-S.json",result)
    explain(result,"S 前")
    if not result["ready"]:
        print("此时可取消本轮。若继续接管，将在停稳后复核，手位未通过不会取景或抬手。",flush=True)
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
        result=from_lanes(bundle,lanes)
        site.save(out/"posture.json",dict(result,writer=False,captures=0))
        explain(result,"只读")
        print(out/"posture.json")
        return 0 if result["ready"] else 4

