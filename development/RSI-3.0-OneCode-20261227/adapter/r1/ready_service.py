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

MESSAGE=HEAD.size+FRAME+ANCHOR+96
SIGNAL=5
EXPOSE=6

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

def feedback(sk):
    raw=read_one(sk,MESSAGE)
    ensure(len(raw)==MESSAGE,"owner_event_size")
    header=HEAD.unpack_from(raw)
    ensure(header[0]>=0,"owner_rejected_"+str(header[2]))
    s=checked_sample(raw[HEAD.size:HEAD.size+FRAME])
    pos=HEAD.size+FRAME
    s["anchor"]=np.frombuffer(raw,"<f8",count=80,offset=pos).reshape(5,4,4).copy()
    s["commands"]=np.frombuffer(raw,"<f8",count=12,offset=pos+ANCHOR).copy()
    ensure(header[3]==s["seq"] and np.isfinite(s["anchor"]).all() and
           np.allclose(s["anchor"][:,3,:],[0,0,0,1],atol=1e-9,rtol=0),"bad_anchor")
    return header,s

def new_robot(bundle,s,*,holding=False):
    r=Measured(bundle,s,commands=s["commands"] if holding else None)
    r.ready=ready(r,s)
    return r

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

def metrics(bundle,rows,plan):
    """Use the actual post-commit readbacks. Never replay a simulated trajectory."""
    p=new_robot(bundle,rows[0]);p.prepare()
    k=p.controller.k
    start,tilt,_=view_tools.view_snapshot(k,plan.origin_body)
    trace=[]
    w=p.walker
    for j,s in enumerate(rows):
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
    summary=view_tools.view_metrics(trace)
    duration=(rows[-1]["mapped"]-rows[-1-view_tools.DWELL]["mapped"])/1.e9
    summary["values"]["measured_hold_s"]=duration
    summary["checks"]["measured_dwell"]=duration>=2.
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
        self.spread_offered=False
        self.spread_verified=False

    def attach(self,peer,camera,ctrl,child,actor):
        self.peer,self.camera,self.ctrl=peer,camera,ctrl
        self.child,self.actor=child,actor
        self.peer.settimeout(90)
        e,s=feedback(peer)
        ensure(e[0]==0 and e[4]>=150 and pose_ok(s),"R1_not_initialized")
        self.record["initialization"]={"policy_commits":e[4],"body_sequence":s["seq"]}
        from posture import checks,explain
        result=checks(new_robot(self.bundle,s))
        explain(result,"S 后、V 前")
        site.save(self.out/"hands-after-S.json",result)
        ensure(result["ready"],"双手起姿不符，未取景或抬手。勿调整带力手臂，先重新承托并交还。")
        self.active=True
        if self.spread_requested:
            sample,robot=self.wait_for_spread()
            geometry=inside({k:sample[k] for k in ("seq","mapped","root","imu","q","dq","velocity",
                                                    "fingers","rates","anchor")})
            site.save(self.out/"spread-input.json",geometry)
            plan=standing_spread.plan(robot,sample,assessment_log=lambda assessment:
                         site.save(self.out/"spread-assessment.json",inside(assessment)))
            site.save(self.out/"spread-preview.json",inside(plan.public))
            self.offer(plan,dict(program=self.info["program_version"],preview=digest(plan.public)))
            self.dispatch(plan)
            ensure(self.spread_verified,"spread_not_confirmed")

    def wait_for_spread(self):
        ensure(self.active and self.spread_requested and not self.spread_offered and
               self.frame==self.epoch==0,"spread_wait_scope")
        settle=standing_spread.Settle()
        deadline=clock()+10_000_000_000
        k=None
        report("正在等候站姿与支撑几何连续稳定，最多 10 秒。未取景，未请求外展。")
        try:
            while clock()<deadline:
                sample=self.current()
                robot=new_robot(self.bundle,sample)
                if k is None:
                    k=robot.prepare().k
                obs=standing_spread.support_sample(robot,k)
                if settle.observe(obs) and clock()<deadline:
                    robot.prepare()
                    return sample,robot
                time.sleep(.05)
            last=settle.records[-1]
            raise ValueError(f"外展前未连续停稳，末次支撑余量 {last['static_margin_mm']:.2f} mm，"
                             f"双脚高度差 {last['sole_gap_mm']:.2f} mm，未请求外展")
        finally:
            site.save(self.out/"spread-settle.json",dict(samples=settle.records,
                      required_ms=500,limit_s=10,foot_force_measured=False))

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
        ensure(head[:2]==(SIGNAL,token) and clock()-s["mapped"]<120_000_000,"stale_state_query")
        return s

    def capture(self):
        self.alive()
        ensure(not self.spread_requested or self.spread_verified,"first_view_before_spread")
        ensure(self.frame==self.epoch and self.frame<3,"repeat_observation")
        self.frame+=1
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
                self.exposure=s
                self.view=value
                self.last=public(p,value)
                report("实际观测",self.frame,"同帧注册",list(value.get("registration_frames",{})),
                       "静止",p.ready,"识别",value.get("reason"))
                if self.frame>1:
                    ensure(registered(value),"incomplete_current_registration")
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
            plan=NS(kind=RAISE,raw=raw,parts=[(ref,None)],origin_body=p.body(),goal=raw["goal"],correct=-1)
            report("空手预演",index,"可行",acceptable(public_data["assessment"]),public_data["assessment"].get("issues"))
            departure=raw["assessment"].get("natural_departure")
            if index==1:
                from posture import model_gaps
                site.save(self.out/"hands-at-view.json",dict(frame=p.frame,initial_body_gaps=model_gaps(p),
                          field_hand_mount=p.cfg["field_hand_mount"]))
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
            report("五段握椅预演",public_data["assessment"])
        ensure(public_data["observation_id"]==p.frame and public_data["preview"] is True,"plan_origin")
        return public_data,plan if acceptable(public_data["assessment"]) else None

    def stance(self,args):
        ref,detail=walk_path(self.robot,self.view,args)
        report("前移预演，机器人局部位移（米）",args["xy_m"],"偏航（弧度）",args["yaw_rad"])
        return detail,NS(kind=WALK,parts=[(ref,None)],correct=-1)

    def offer(self,plan,binding):
        ensure(not self.issued,"plan_already_running")
        if plan.kind==SPREAD:
            ensure(self.spread_requested and not self.spread_offered and self.frame==self.epoch==0
                   and not self.seen and not self.confirmed,"spread_order")
            self.spread_offered=True
        else:
            ensure(not self.spread_requested or self.spread_verified,"spread_incomplete")
        nonce=secrets.randbits(62)+1
        blob=path_bytes(plan.kind,nonce,plan.parts,plan.correct)
        key=hashlib.sha256(blob).digest()
        count=sum(r.n for r,_ in plan.parts)+(1 if plan.kind in (RAISE,COMPACT,SPREAD) else 34 if plan.kind==WALK else 0)
        plan.key=digest(dict(**binding,path=key.hex(),nonce=nonce,lease=self.lease))
        plan.nonce=nonce;plan.count=count;plan.path_hash=key;plan.blob=blob
        plan.deadline=clock()+5_000_000_000
        plan.frame=None if plan.kind==SPREAD else self.view["frame_id"]
        plan.epoch=self.epoch
        return plan.key

    def dispatch(self,plan):
        self.alive()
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
        self.ctrl.settimeout(4)
        stream_send(self.ctrl,plan.blob)
        reply=stream_recv(self.ctrl)
        ensure(reply==struct.pack("<3q",plan.kind,plan.nonce,plan.count)+plan.path_hash,
               "reference_digest_mismatch")
        fresh=self.current()
        ensure(pose_ok(fresh) and same_pose(fresh,basis) and
               np.array_equal(fresh["anchor"],basis["anchor"]),"preview_state_changed")
        if plan.kind==SPREAD:
            standing_spread.verify_start(new_robot(self.bundle,fresh),fresh,plan)
        if plan.kind==RAISE:
            check=new_robot(self.bundle,fresh)
            check.prepare()
            check.frame=self.robot.frame;check.command_count=self.epoch;check.latest=self.view
            check.walker.native=NS(last=fresh["anchor"])
            view_tools.check_view_start(check,plan.raw)
            plan.origin_body=check.body()
        if plan.kind==GRIP:
            ensure(registered(self.view) and plan.raw["preview_seq"]==self.exposure["seq"],"grip_registration_lost")
        ensure(clock()<plan.deadline,"plan_expired")
        permission=dict(plan_id=plan.key,frame=plan.frame,epoch=self.epoch,kind=plan.kind,token=plan.nonce,
                        controller_sha256=self.info["program_version"],count=plan.count,
                        lengths=[r.n for r,_ in plan.parts],sha256=plan.path_hash.hex(),deadline_ns=plan.deadline)
        if plan.kind==SPREAD:
            permission.update(requested_deg=plan.public["requested_deg"],preview_seq=basis["seq"],
                              preview_digest=digest(plan.public))
        site.save(self.out/f"offer-{plan.kind}.json",permission)
        self.issued=True
        write(self.peer,HEAD.pack(plan.kind,plan.nonce,plan.count,self.frame,plan.deadline,
                                  basis["seq"])+proof_target(basis))
        rows=[]
        self.peer.settimeout(12)
        for index in range(plan.count):
            message,s=feedback(self.peer)
            ensure(message[:3]==(plan.kind,plan.nonce,index) and message[4]==plan.count and
                   s["mapped"]>message[5] and (not rows or s["seq"]>rows[-1]["seq"]),"motion_receipt_order")
            rows.append(s)
        self.issued=False
        if plan.kind==SPREAD:
            summary,trace=metrics(self.bundle,rows,plan)
            end=new_robot(self.bundle,rows[-1])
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
        end=new_robot(self.bundle,rows[-1],holding=plan.kind==GRIP)
        result=dict(plan_id=plan.key)
        if plan.kind==RAISE:
            self.home=plan.raw["anchor"].copy()
            summary,trace=metrics(self.bundle,rows,plan)
            site.save(self.out/"view-audit.json",inside(dict(assessment=summary,trace=trace)))
            result.update(motion="view_ready",reference_sha256=plan.raw["sha256"],assessment=summary,
                          view_ready=bool(summary["passed"] and end.ready))
            report("入镜稳定性",summary["values"],summary["checks"])
        elif plan.kind==WALK:
            from rsi_sim2real.metatron_walk import heading,rz
            b=self.robot.records()["base"];e=end.records()["base"]
            delta=rz(-heading(b))[:2,:2]@(e[:2,3]-b[:2,3])
            result.update(actual_xy_m=delta.tolist(),actual_yaw_rad=math.remainder(heading(e)-heading(b),math.tau),
                          vision_stale=True,held=[],settled_s=(rows[-1]["mapped"]-rows[-35]["mapped"])/1e9)
            if plan.public.get("transit_input"):result["transit_input"]=plan.public["transit_input"]
            result["entry"]=plan.public.get("entry")
            report("前移实测",result)
        else:
            d=rows[-1]["commands"]
            ensure(np.allclose(d,plan.parts[-1][1][-1],rtol=0,atol=1e-6),"grip_confirmation")
            track=end.ops.palm_tracking(plan.goal,end.sense()["hands"])
            result.update(preview=False,assessment=plan.public["assessment"],segments=plan.raw["segments"],
                          tracking=track)
            verdict=inside(dict(phase="grip",plan_id=plan.key,tracking=track,
                     encoder_resistance=resistance(inside(end.sense())),physical_acceptance=None,
                     independent_confirmation=False))
            site.save(self.out/"grip-readback.json",verdict)
            report("五段提交已返回，继续原生保持。编码器阻力提示",verdict["encoder_resistance"],
                   "。现场确认双手交还和吊架承托前不得按 X。")
        self.last=public(end,stale,"grip" if plan.kind==GRIP else "free")
        self.robot=end
        return inside(result),self.last

    def compact(self):
        ensure(self.epoch==1 and self.frame==2 and registered(self.view) and
               self.robot.ready and not placement(self.view)["aligned"],"compact_scope")
        ref,assessment,signature=view_tools.preview_compact(self.robot,self.home)
        ensure(acceptable(assessment),"compact_preflight")
        return inside(dict(assessment=assessment,reference_sha256=signature)),NS(kind=COMPACT,
                  parts=[(ref,None)],correct=-1)

