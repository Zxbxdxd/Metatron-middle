"""One short-lived resident vision lease per observation and one S0 instance per run."""
from common import *
from ready_service import Service,feedback,report,CONFIRM_NS,VIEW_START_VERSION,MAX_COMMON_M,SUPPORT_VERSION
from port import Port
import resident_vision
from reference import PROMPT_BYTES, START_PROFILE, startup_binding
import field_mount
import terminal_feedback as terminal
import subprocess as sp
import contextlib
import select
import hashlib

def verify_opening(opening):
    """Separate an already-open observation from an actual actuator cycle."""
    rows=opening["trace"]
    retained=opening.get("retained_channel",0)
    ensure(type(retained) is int and retained in (0,6,12) and
           (not retained or (opening.get("allow_rest") is True and not opening.get("already_open"))),
           "retained_channel_scope")
    mixed=opening.get("passive_during_drive",0)
    ensure(type(mixed) is int and mixed in (0,6,12) and
           (not mixed or (opening.get("allow_rest") is True and opening.get("drive_needed") is True and
            not opening["already_open"] and "observation" in opening and
            retained==(mixed if opening["verified"] else 0))),"mixed_rest_scope")
    skip=opening.get("already_open",False) or bool(retained and not mixed)
    if "observation" in opening and (opening["verified"] or opening["attempted"]):
        samples=opening["observation"]
        ensure(opening["enabled"] and 2<=len(samples)<=512 and
               opening["drive_needed"] is not skip,"opening_observation_scope")
        times=np.asarray([s["hand_ns"] for s in samples],dtype=np.int64)
        digits=np.asarray([s["q"] for s in samples],float)
        delta=np.diff(times,axis=0)
        ensure(times.shape==(len(samples),2) and digits.shape==(len(samples),12)
               and times.min()>0 and np.all((delta>0)&(delta<40_000_000))
               and np.all(np.diff([s["seq"] for s in samples])>0)
               and times[-1].min()-times[0].max()>=200_000_000
               and np.all((0<=digits)&(digits<=1)) and np.max(abs(digits-digits[0]))<=.08,
               "opening_observation_coverage")
        if skip:
            if retained:
                little=digits[:,retained-1]
                ensure(little.min()>.08 and little.max()<=.25 and np.ptp(little)<=.015 and
                       np.delete(digits,retained-1,axis=1).max()<=.08,"invalid_retained_pose")
            else:
                ensure(digits.max()<=.08,"invalid_open_pose")
            ensure(opening["verified"] and not opening["unknown"] and not rows and
                   opening["attempted"]==opening["returned"]==opening["pairs"]==
                   opening["first_ns"]==opening["last_ns"]==0 and
                   opening["checked_ns"]>=times[-1].max() and
                   np.array_equal(opening["start"],digits[0]) and np.array_equal(opening["end"],digits[-1]),
                   "opening_skip_evidence")
            return
        ensure(np.any(digits.min(axis=0)>.08) and opening["first_ns"]>=times[-1].max(),
               "unnecessary_opening_command")
        if mixed:
            axis=mixed-1
            little=digits[:,axis]
            initial=np.asarray(opening["start"],float)
            other=5 if axis==11 else 11
            ensure(little.min()>.08 and np.ptp(little)<=.015 and digits.max()<=.25 and
                   digits[:,other].max()<=.08 and np.any(np.delete(digits,axis,axis=1).min(axis=0)>.08)
                   and initial.shape==(12,) and 0<=initial.min() and initial.max()<=.25 and
                   initial[other]<=.08 and .08<initial[axis] and abs(initial[axis]-little[-1])<=.015,
                   "invalid_mixed_start")
    ensure(not skip,"invalid_opening_skip")
    ensure(len(rows)<=501 and len(rows) in (opening["pairs"],opening["pairs"]+1),"opening_rows")
    previous=np.asarray(opening["start"],float)
    seq=end=attempts=returns=0
    for i,row in enumerate(rows):
        left,right=row["begin_ns"]
        a,b=row["end_ns"]
        samples=row["hand_ns"]
        q=np.asarray(row["measured"],float)
        target=np.asarray(row["target"],float)
        ensure(seq<row["seq"] and len(samples)==2 and end<min(samples) and
               q.shape==target.shape==previous.shape==(12,) and np.all((0<=q)&(q<=1)) and
               np.all(abs(q-previous)<=.08),
               "opening_command_mismatch")
        expected=np.maximum(0,np.minimum(q,previous-.004))
        if mixed:
            ensure(.08<q[axis]<=.25 and abs(q[axis]-initial[axis])<=.015,"mixed_pose_changed")
            expected[axis]=min(q[axis],previous[axis])
        ensure(np.array_equal(target,expected),"opening_command_mismatch")
        attempts+=int(left!=0)+int(right!=0)
        returns+=int(a!=0)+int(b!=0)
        if i<opening["pairs"]:
            ensure(max(samples)<=left<=a<=right<=b and b-left<2_500_000 and b-min(samples)<40_000_000
                   and (left>=end+20_000_000 if i else left==opening["first_ns"]),"opening_pair_time")
        previous,seq,end=target,row["seq"],b
    ensure(attempts==opening["attempted"] and returns==opening["returned"],"opening_write_count")
    if opening["verified"]:
        if mixed:
            final=np.asarray(opening["end"],float)
            ensure(final.shape==(12,) and final.min()>=0 and np.delete(final,axis).max()<=.08 and
                   .08<final[axis]<=.25 and abs(final[axis]-initial[axis])<=.015,
                   "mixed_rest_final")
        commanded=np.delete(previous,mixed-1) if mixed else previous
        ensure(rows and len(rows)==opening["pairs"] and end==opening["last_ns"] and
               not opening["unknown"] and np.array_equal(previous,opening["target"]) and
               not commanded.any() and opening["checked_ns"]-end>=200_000_000,"opening_final_feedback")

def check_lift_receipt(record,data,proof,origin):
    """Bind real approval to the same exposure, measured start and accepted key."""
    item=record["lift_plans"][-1]
    sensor=item["start"]
    auth=data["lift_start"]
    delta=float(np.linalg.norm(np.subtract(origin["root"],sensor["root"])))
    from ready_service import same_pose
    baseline={k:np.asarray(sensor[k]) for k in ("q","imu","root","fingers")}
    actual={k:np.asarray(origin[k]) for k in baseline}
    ensure(proof["yaw_mask"]==item["yaw_mask"]==auth["yaw_mask"] and
           same_pose(actual,baseline,lift=True,yaw_mask=item["yaw_mask"],translation=item["common_m"]),
           "lift_origin_mismatch")
    ensure(proof["view_start_version"]==item["version"]==VIEW_START_VERSION and
           proof["start_binding"]==digest(item) and proof["reference_sha256"]==item["reference_sha256"] and
           proof["frame"]==item["frame"]==record["views"][0]["frame_id"] and
           record["views"][0]["exposure_seq"]==item["exposure_seq"]<sensor["seq"]==proof["preview_seq"]<origin["seq"]
           and .005<=item["common_m"]==proof["common_m"]==auth["room_m"]<=MAX_COMMON_M
           and delta<=item["common_m"]+1e-9 and abs(delta-auth["translation_at_key_m"])<=1e-9
           and 0<=auth["local_fk_at_key_m"]<=.010 and not item["issues"],"unbound_lift_start")

def stop_worker(proc):
    if proc.poll() is None:
        try:proc.wait(timeout=2)
        except sp.TimeoutExpired:
            proc.terminate()
            try:proc.wait(timeout=3)
            except sp.TimeoutExpired:proc.kill();proc.wait()
    else:proc.wait()

class Entry:
    def __init__(self,bundle,package,program,tools,*,spread=False,track_palms=False,to_view=False,hands_clear=False,full_grip=False):
        ensure(not full_grip or (track_palms and not to_view),"inconsistent_full_grip_scope")
        self.full_grip=full_grip
        self.fixed_stance=bool(package.get("fixed_stance"))
        self.spread=spread
        self.track_palms=track_palms
        self.to_view=to_view
        self.hands_clear=hands_clear
        self.bundle=bundle
        self.package,self.program,self.tools=package,program,tools
        self.completed=False
        self.vision_ready=False
        self.reference=None

    def warm_reference(self,stack,out,record):
        """Build only the CPU prompt encoder while the passive checks run.
        It cannot access the owner, receive a state or publish any samples."""
        ensure(self.reference is None and not record.get("preparation_only") and
               record["scope"]=="onecode","reference_start_scope")
        log=stack.enter_context((out/"reference.log").open("xb"))
        cpu,inference=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        ctrl,loader=socket.socketpair(socket.AF_UNIX,socket.SOCK_STREAM)
        for sk in (cpu,inference,ctrl,loader):stack.enter_context(sk)
        started=clock()
        actor=sp.Popen([sys.executable,"-IBu",HERE/"reference.py",str(cpu.fileno()),str(loader.fileno())],
                        pass_fds=(cpu.fileno(),loader.fileno()),stdin=sp.DEVNULL,stdout=log,stderr=log,
                        env=dict(site.ENV,CUDA_VISIBLE_DEVICES="",PYTHONNOUSERSITE="1"))
        # ExitStack is LIFO. On preflight refusal, close both channels before
        # waiting for the worker, even if serve() was never entered.
        stack.callback(stop_worker,actor)
        stack.callback(inference.close)
        stack.callback(ctrl.close)
        cpu.close();loader.close()
        self.reference=(actor,inference,ctrl)
        record["reference_warmup_ns"]=started

    def check_reference(self,record):
        ensure(self.reference is not None,"reference_not_started")
        actor,_,ctrl=self.reference
        start=clock()
        ctrl.settimeout(45)
        expected=startup_binding(record["binding"]["field_hand_mount"])
        ensure(stream_recv(ctrl)==expected and actor.poll() is None,"reference_not_ready_or_different_wrist_mount")
        record["reference_wait_ms"]=(clock()-start)/1.e6
        record["reference_ready"]=True
        record["standing_input"]=START_PROFILE
        print("接管输入",START_PROFILE,"实测历史，站立目标仅保留躯干朝向。S 只接管，等现场确认后才继续。",flush=True)

    def prepare(self,stack,fd,out,record,standby):
        ensure(not ((self.spread or self.track_palms or self.to_view or self.hands_clear or self.full_grip) and standby),"motion_in_standby")
        record["full_grip"]=self.full_grip
        record["fixed_stance"]=self.fixed_stance
        record["spread_requested"]=self.spread
        record["track_palms"]=self.track_palms
        record["to_view"]=self.to_view
        if self.track_palms:record["tracking_version"]=terminal.VERSION
        self.out,self.record,self.standby=out,record,standby
        self.stack=stack
        self.record.update(controller_mode="R1-direct-pose",gait="FK11",support_input="kinematic-feedback/1",
            view_start_version=VIEW_START_VERSION,support_version=SUPPORT_VERSION,
            operator_scope="feet_bearing_fall_arrest",capture_attempts=0,task_acceptance=None,
            physical_acceptance=None,calibration_qualified=False,automatic_action_retries=0)
        if standby:return
        self.check_reference(record)
        self.first=out/"frame-1"
        self.first.mkdir(mode=0o700)
        print("每次 V 只取该状态的一对 RGB-D。不同状态各用一次视觉会话，复用已加载的模型。",flush=True)
        # Both model readiness and the first transport handshake precede
        # native launch. The camera still belongs to the explicit V event.
        vision=resident_vision.control("start")
        ensure(vision["running"] and not vision["busy"] and vision["resource"]["available"],
               "vision_not_ready")
        record["vision_preflight"]={key:vision[key] for key in ("version","pid","workers","reused")}
        self.service=Service(out,self.bundle,record,self.package,None)
        self.service.reserve_first_view(stack,vision)
        self.vision_ready=True
        self.port=Port(out,self.service,self.program,self.tools)

    def serve(self,args,fds,env):
        import prepare
        with contextlib.ExitStack() as life:
            def channel(kind=socket.SOCK_SEQPACKET):
                a,b=socket.socketpair(socket.AF_UNIX,kind)
                life.enter_context(a);life.enter_context(b)
                return a,b
            peer,events=channel()
            camera,sync=channel()
            if self.standby:
                _,inference=channel()
            else:
                ensure(self.record.get("reference_ready") and self.reference is not None,"missing_prepared_reference")
                actor,inference,ctrl=self.reference
                ensure(self.vision_ready and actor.poll() is None,"session_not_ready")
                self.service.check_first_view()
            ensure(prepare.foreground(),"operator_terminal_required")
            extra=(events.fileno(),sync.fileno(),inference.fileno())
            if self.spread:
                ensure(args[1]=="--feet" and not self.standby,"spread_scope")
                args[1]="--feet-spread-5"
            if self.track_palms:
                ensure(args[1] in ("--feet","--feet-spread-5") and not self.standby,"tracking_scope")
                args[1]+="-track"
            if self.to_view:
                ensure(not self.standby and args[1].startswith("--feet"),"view_scope")
                args[1]+="-to-view"
            if self.hands_clear:
                ensure(self.record.get("startup_hands_clear") is True and not self.standby and
                       args[1].startswith("--feet"),"unauthorized_startup_hand_open")
                if self.full_grip or self.to_view:args[1]+="-measured"
                args[1]+="-open"
            child=sp.Popen([*args,*map(str,extra)],env=env,pass_fds=(*fds,*extra))
            for channel_end in (events,sync,inference):channel_end.close()
            if self.standby:return child.wait(timeout=85)
            try:
                self.service.attach(peer,camera,ctrl,child,actor)
                result=self.port.run()
                self.record["onecode"]=result
                self.completed=self.service.epoch>=2 and self.port.dispatched=="complete"
                if self.to_view and self.service.frame==2:
                    self.record["view_scope_complete"]=bool(self.port.blocked=="operator_scope_ends_at_second_view" and
                        len(self.record.get("views",[]))==2 and self.record["views"][1]["registered"] and
                        self.record["views"][1]["quiet"] and self.record.get("captures")==2 and
                        self.service.epoch==1 and not self.service.issued)
                site.save(self.out/"onecode-result.json",result)
                report("实际工具调用", " → ".join(result["tools"]))
                if self.record.get("view_scope_complete"):
                    report("已到本轮指定的第二次 V，入镜及同帧注册已记录。不会申请换站或握椅。")
                else:
                    report("程序返回",result.get("blocked") or result.get("outcome") or result.get("status"))
                if self.completed:
                    report("已收到五段握持回读。保持阶段不再取景、推行或松手。尚无独立接触验收。")
            except (Exception,KeyboardInterrupt) as exc:
                self.record["tool_error"]=site.reason(exc)
                if self.record["tool_error"] in ("invalid_or_closed_channel","private_stream_closed"):
                    report("宿主通信已中断，不能确认主动支撑，按现场处置流程保护设备。等待核对原生退出记录。")
                else:
                    report("任务已锁定",self.record["tool_error"])
            finally:
                self.service.active=False
                peer.close();camera.close()
                if child.poll() is None and self.record.get("tool_error") not in (
                        "invalid_or_closed_channel","private_stream_closed"):
                    report("任务程序已返回，宿主仍在运行。先核实支撑，确认吊架已重新承托全重、椅子已固定、双手安全交还后按 X 退出。")
                while child.poll() is None:
                    try:child.wait()
                    except KeyboardInterrupt:continue
                ctrl.close()
            return child.returncode

    def audit(self,m):
        data=json.loads((self.out/"task.json").read_bytes())
        opening=data["startup_open"]
        ensure(opening["enabled"] is self.hands_clear and 0<=opening["returned"]<=opening["attempted"]
               and opening["attempted"]-opening["returned"] in (0,1)
               and (not opening["attempted"] or (self.hands_clear and not self.standby and
                    data["hand_writers_created"] and (self.out/"open-hands.intent").is_file())),
               "opening_scope")
        ensure(opening["allow_rest"] is (self.hands_clear and (self.to_view or self.full_grip)),
               "unexpected_measured_hand_scope")
        if "initialization" in self.record:
            ensure(opening["retained_channel"]==self.record["initialization"]["retained_channel"],
                   "hand_shape_binding")
        if opening["already_open"] or (opening["retained_channel"] and not opening.get("passive_during_drive")):
            ensure(self.hands_clear and not self.standby and not (self.out/"open-hands.intent").exists()
                   and not (self.to_view and data["hand_writers_created"])
                   and (not m["prompt_ns"] or opening["checked_ns"]<m["prompt_ns"]),"opening_skip_scope")
        elif opening["verified"]:
            ensure(self.hands_clear and not opening["unknown"] and opening["attempted"]==opening["returned"]
                   and opening["returned"]==2*opening["pairs"]>0 and
                   0<opening["first_ns"]<=opening["last_ns"]<opening["checked_ns"] and
                   len(opening["end"])==len(opening["target"])==12 and
                   all(0<=q<=.08 for j,q in enumerate(opening["end"],1) if j!=opening["retained_channel"]) and
                   (not m["prompt_ns"] or opening["checked_ns"]<m["prompt_ns"]),"opening_readback")
        ensure(not (self.hands_clear and m["key_S_ns"]) or opening["verified"],"opening_before_S")
        verify_opening(opening)
        self.record["startup_open"]={k:v for k,v in opening.items() if k not in ("trace","observation")}
        if self.hands_clear:site.save(self.out/"opening.json",opening)
        ensure(data["schema"]=="rsi3-r1-field/1" and data["physical_acceptance"] is None and
               m["mode"]=="R1-FK11" and data["finger_returns"]+opening["returned"]+
                   opening.get("straighten_returned",0)==m["finger_writes"] and
               (data["finger_unknown"] or opening["unknown"])==m["finger_unknown"],"r1_audit_identity")
        def log(name):
            blob=(self.out/name).read_bytes()
            ensure(len(blob)%HEAD.size==0,"torn_ledger")
            return list(HEAD.iter_unpack(blob))
        history=log("progress.bin");hands=log("hands.bin")
        n=data["counts"]
        permitted=data["motion_keys_ns"]
        shots=data["capture_keys_ns"]
        ensure(data["track_palms"] is self.track_palms,"tracking_owner_mismatch")
        ensure(data["to_view"] is self.to_view,"view_owner_mismatch")
        retired=self.record.get("retired_spreads",[])
        ensure(data["withdrawn_tokens"]==[item["token"] for item in retired] and
               len(set(data["withdrawn_tokens"]))==len(retired),"withdrawn_plan_count")
        for i,item in enumerate(retired,1):
            directory="unissued-O" if i==1 else f"unissued-O-{i}"
            evidence=json.loads((self.out/directory/"offer-8.json").read_bytes())
            ensure(item["folder"]==directory and evidence["kind"]==SPREAD and
                   item["token"]==evidence["token"]!=data["nonces"][SPREAD] and
                   item["plan_id"]==evidence["plan_id"] and not item["readback"]["count"] and
                   not item["readback"]["complete"] and item["seq"]>evidence["preview_seq"],
                   "withdrawn_plan_mismatch")
        for i,item in enumerate(self.record.get("unoffered_spreads",[]),1):
            ensure(item["folder"]==f"unoffered-O-{i}" and not item["issued"] and not item["count"] and
                   item["token"]!=data["nonces"][SPREAD] and item["seq"]>item["preview_seq"] and
                   not (self.out/item["folder"]/"offer-8.json").exists(),"unexpected_offer")
        if data["retired_spread"]:
            ensure(retired and self.record["retired_spread"]==retired[-1],"retired_order")
            archived=json.loads((self.out/retired[-1]["folder"]/"offer-8.json").read_bytes())
            info=self.record["retired_spread"]
            ensure(self.spread and data["retired_spread"]==archived["token"]==info["token"]
                   and archived["plan_id"]==info["plan_id"] and not info["readback"]["count"]
                   and archived["preview_seq"]<data["retired_seq"]==info["seq"]
                   and 0<m["key_S_ns"]<data["retired_ns"]<=m["end_ns"]
                   and data["retired_spread"]!=data["nonces"][SPREAD]
                   and (not permitted[SPREAD] or permitted[SPREAD]>data["retired_ns"]),
                   "retired_spread_mismatch")
        else:ensure("retired_spread" not in self.record,"unexpected_replacement")
        if self.to_view:
            ensure(not any(permitted[k] or n[k] for k in (COMPACT,WALK,GRIP)) and not shots[2]
                   and not hands and not data["finger_attempts"] and
                   (not data["hand_writers_created"] or self.hands_clear),
                   "unexpected_motion_after_second_view")
        if self.track_palms:
            for k,monitor,review in zip((SPREAD,RAISE),data["fixed_support"],data["reviewed_terminal"],strict=True):
                radius=terminal.SPREAD_LIMIT_M if k==SPREAD else terminal.LIMIT_M
                rate=terminal.SPREAD_RATE_M if k==SPREAD else terminal.RATE_M
                ensure(monitor["kind"]==(k if permitted[k] else 0) and 0<=monitor["samples"]<=n[k]
                       and max(review["max_mm"])<=1000*radius+1e-5 and
                       max(review["max_step_mm"])<=1000*rate+1e-5,"tracking_evidence")
                complete=self.record.get("motion_readbacks",{}).get(str(k),{}).get("complete")
                ensure(0<=monitor["confirmed"]<=monitor["checks"]<=n[k] and
                       (not complete or (monitor["checks"]==monitor["confirmed"] and
                                         monitor["samples"]==monitor["paired_samples"]==n[k] and not monitor["reason"])),
                       "support_review_count")
                if monitor["reason"]:
                    report("原地任务保护",monitor["reason"],"已完成回读的峰值（骨盆、胸部、左踝、右踝，毫米）",
                           np.round(monitor["peak_mm"],2))
                    if "last_sync_mm" in monitor:
                        report("含未通过的采样，双踝同步水平峰值（毫米）",round(monitor["aligned_peak_mm"],2),
                               "最近一次同步值",round(monitor["last_sync_mm"],2) if monitor["last_sync_mm"]>=0 else "不可用",
                               "两踝相对变化",round(monitor["last_relative_mm"],2))
                if monitor.get("peak_rechecks"):
                    report("孤立踝位越界的同一拍复核，恢复次数 / 复核次数",
                           monitor["peak_recovered"],"/",monitor["peak_rechecks"])
        ensure(len(n)==len(permitted)==len(data["nonces"])==9 and data["spread_required"] is self.spread
               and data["spread_done"] is (n[SPREAD]==SPREAD_TICKS) and n[SPREAD]<=SPREAD_TICKS
               and (self.spread or not (permitted[SPREAD] or n[SPREAD])),"spread_scope_mismatch")
        if self.spread and any(shots):
            ensure(data["spread_done"] and 0<permitted[SPREAD]<shots[0] and
                   self.record.get("spread_result",{}).get("passed") is True,"unverified_preparation")
        ensure(len(history)==sum(n) and n[0]==0 and n[3]==sum(data["grip_phases"]) and
               sum(v>0 for v in shots)==self.record["capture_attempts"],"event_count")
        if self.standby:
            ensure(not any(shots+permitted+n) and not hands and not history,"standby_dispatch")
        steps=[0]*9
        ph=0;first=0;seq=0
        approved={}
        for kind in (SPREAD,RAISE,COMPACT,WALK,GRIP):
            shown=data["motion_prompts_ns"][kind]
            expires=data["motion_deadlines_ns"][kind]
            if shown:
                ensure(m["key_S_ns"]<shown<=m["end_ns"] and expires-shown==CONFIRM_NS,
                       "motion_confirmation_duration")
            else:
                ensure(not expires and not permitted[kind],"missing_operator_prompt")
            if permitted[kind]:
                proof=json.loads((self.out/f"offer-{kind}.json").read_bytes())
                ensure(proof["kind"]==kind and proof["token"]==data["nonces"][kind] and
                   proof["controller_sha256"]==self.program.version and
                   proof["confirmation_window_ns"]==CONFIRM_NS and
                   0<m["key_S_ns"]<shown<=permitted[kind]<expires<=proof["deadline_ns"] and
                   proof["deadline_ns"]==proof["admit_by_ns"]+CONFIRM_NS and
                   n[kind]<=proof["count"],"operator_authorization")
                if kind in (SPREAD,RAISE):
                    baseline=self.record.get("motion_readbacks",{}).get(str(kind),{}).get("origin")
                    ensure(baseline and baseline["seq"]==data["start_sequences"][kind] and
                           baseline["key_ns"]==permitted[kind] and baseline["mapped"]<=permitted[kind],
                           "movement_start_sample")
                    if self.track_palms:
                        ensure(data["fixed_support"][0 if kind==SPREAD else 1]["origin"]==baseline["seq"],
                               "different_support_origin")
                    expected=terminal.VERSION if self.track_palms else "nominal"
                    ensure(proof["endpoint_policy"]==expected,"tracking_authorization_mismatch")
                    if kind==RAISE and self.track_palms and (self.full_grip or self.to_view):
                        check_lift_receipt(self.record,data,proof,baseline)
                if kind==SPREAD:
                    ensure(proof["count"]==SPREAD_TICKS and proof["requested_deg"]==[5,-5] and
                           proof["frame"] is None and proof["epoch"]==0,"spread_approval")
                approved[kind]=proof
        for k,nonce,i,identity,observed,stamp in history:
            order=[0,SPREAD,RAISE,COMPACT,WALK,GRIP]
            if k==SPREAD and shots[0]:ensure(stamp<shots[0],"spread_after_view")
            ensure(k in approved and order.index(k)>=order.index(ph) and steps[k]==i and nonce==data["nonces"][k] and
                   permitted[k]<stamp<=m["last_return_ns"] and identity>seq and observed>=identity,
                   "invalid_task_history")
            ph=k;steps[k]+=1;seq=identity
        ensure(n==steps,"receipt_phase_counts")
        # A key, a returned command, and the following sensor observation
        # are three different facts. A late or lost readback stays missing.
        for label,readback in self.record.get("motion_readbacks",{}).items():
            kind=int(label)
            ensure(kind in (SPREAD,RAISE,COMPACT,WALK,GRIP) and readback["kind"]==kind and
                   0<=readback["count"]<=n[kind]<=readback["planned"] and
                   readback["complete"]==(readback["count"]==readback["planned"]),"motion_readback_count")
            if readback["count"]:
                last=[row for row in history if row[0]==kind][readback["count"]-1]
                ensure(readback["token"]==last[1] and readback["last_submit_ns"]==last[-1] and
                       readback["last_seq"]>last[4] and readback["last_readback_ns"]>last[-1],
                       "motion_readback_identity")
            if kind in (SPREAD,RAISE) and self.track_palms:
                monitor=data["fixed_support"][0 if kind==SPREAD else 1]
                ensure(monitor["samples"]>=readback["count"],"unreviewed_fixed_support")
        import hand_audit
        last_body=None
        if data["finger_attempts"]>2*n[GRIP]:
            from field_host import TRACE
            with (self.out/"writes.bin").open("rb") as f:
                while raw:=f.read(TRACE.size):
                    row=TRACE.unpack(raw)
                    if row[0]==1 and row[12]==1 and row[11]<=m["last_return_ns"]:
                        last_body=(row[1],row[11])
        digits=hand_audit.verify(data,hands,[r for r in history if r[0]==GRIP],
                                 approved.get(GRIP),last_body=last_body)
        self.record["finger_delivery"]=digits
        if self.full_grip:
            from grip_session import summarize
            summary=summarize(self.record,data,m,approved.get(GRIP),digits)
            self.record["grip_execution"]=summary
            site.save(self.out/"grip-execution.json",summary)
        if data["angle_fault"]:report("角度保护分支",data["angle_fault"])
        self.record.update(reference_verified=digits["verified"] and not m["unknown"],
                           hand_delivery_unknown=m["finger_unknown"],motion_counts=n)
        return data

