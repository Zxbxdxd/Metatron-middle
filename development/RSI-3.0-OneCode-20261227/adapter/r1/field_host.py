"""R1 owner process, original custody, R2 clock and measured-input guards."""
from __future__ import annotations
from pathlib import Path
import contextlib
import fcntl
import json
import os
import struct
import subprocess as sp
import sys
import tempfile
import time
import numpy as np

HERE=Path(__file__).resolve().parent
SHARED=HERE.parent/"g0001_field"
sys.path[:0]=[str(SHARED),str(HERE.parent/"runtime3")]
import preflight as shared
from preflight import site,meta,ensure
import prepare
import run_custody

GPU="GPU-54a39c9d-2093-b4e2-5b9e-ba9206d29bee"
GPU_LOCK=site.LAB/"vision"/(GPU+".lock")
PENDING=site.ROOT/"data/hardware/g0001-owner-unreconciled"
TRACE=struct.Struct("<13q87d87f4x7d")
POLICY=struct.Struct("<7q116d")
clock=time.monotonic_ns


def verify(binary):
    import field_mount
    import site_support
    meta.checked()
    import local_verify
    local_verify.verify_list(HERE/"runtime.sha256")
    ensure(site.fingerprint(site.METATRON/"robot.xml")==site_support.MODEL_SHA,
           "geometry_changed")
    ensure(binary==HERE/"r1-owner" and binary.resolve()==binary,"host_identity")
    cfg=json.loads((site.METATRON/"robot37.json").read_bytes())
    ensure(cfg["graph_sha256"]==site.GRAPH and len(set(cfg["joint_names"]))==29,"s0_graph")
    symbols=sp.check_output(["/usr/bin/nm","-D",binary],text=True,env=site.ENV)
    tx=any(k in symbols for k in ("dds_write","DataWriter","dds_create_writer","dds_create_publisher"))
    ensure(tx and "MotionSwitcher" not in symbols,"native_output_scope")
    links=sp.check_output(["/usr/bin/ldd",binary],text=True,env=site.ENV)
    ensure(not any(k in links for k in ("not found","ROBO_sim_ws","live20","position-gpu")),"runtime_drift")
    for name,folder in (("libnvinfer.so.10","data/hardware/ws2-import/runtime"),
        ("libcudart.so.12","data/hardware/ws2-import/runtime"),("libddsc.so.0","data/unitree/sdk2/lib"),
        ("libddscxx.so.0","data/unitree/sdk2/lib"),
        ("libmujoco.so.3.3.6","data/validation/rsi-compact-20261224/sim-deps/mujoco")):
        matches=[r.split()[2] for r in links.splitlines() if r.split()[:2]==[name,"=>"]]
        ensure(len(matches)==1 and Path(matches[0]).resolve()==(site.ROOT/folder/name).resolve(),"library_"+name)
    return dict(host=site.fingerprint(binary),source=site.fingerprint(HERE/"runtime.sha256"),
                field_hand_mount=field_mount.installed(),verified_manifests=list(local_verify.CHECKS),
                graph=cfg["graph_sha256"],fk=cfg["fk_sha256"],plan=cfg["plan_sha256"],gpu=GPU,
                history="on_command_accepted",motor_writer=tx)


def audit(out,m,live):
    ensure(m["schema"]=="rsi3-s0-native/1" and m["no_tx"] is (not live) and m["finger_writes"]>=0
           and m["history_commits"]==m["accepted"] and m["physical_acceptance"] is None,"receipt_scope")
    def rows(name,fmt):
        file=out/name
        ensure(file.resolve()==file and file.is_file() and file.stat().st_size%fmt.size==0,"truncated_"+name)
        with file.open("rb") as f:
            while b:=f.read(fmt.size):yield fmt.unpack(b)
    proposals={}
    uncommitted={}
    last=0
    for r in rows("policy.bin",POLICY):
        seq,mapped,req,done,received,decision,status=r[:7]
        ensure(seq>last and 0<mapped<=req<=done<=received<=decision and status in (0,1,2,3)
               and np.isfinite(r[7:]).all(),"invalid_proposal")
        if status==2:
            ensure(live and decision-mapped<20_000_000,"wrong_submission_time")
            proposals[seq]=(decision,np.asarray(r[36:],dtype="<f4").tobytes())
        elif status==3:
            ensure(live and m["unknown"] and not uncommitted,"invalid_unconfirmed_proposal")
            uncommitted[seq]=np.asarray(r[36:],dtype="<f4").tobytes()
        last=seq
    count=[0,0,0,0]
    previous=0
    target=None
    lastseq=0
    tail=None
    total=(out/"writes.bin").stat().st_size//TRACE.size
    for index,r in enumerate(rows("writes.bin",TRACE),1):
        kind,seq,state,tick,stamp,mapped,ready,left,right,pose,beg,end,ok=r[:13]
        if m["unknown"] and index==total:
            ensure(live and kind in (1,2,3) and ok in (0,1) and beg>=previous and
                   (end>=beg if ok else end==0) and 0<mapped<=ready<=beg and
                   np.isfinite(r[13:]).all(),"invalid_unknown_tail")
            wire=np.asarray(r[100:187],dtype="<f4")
            matched=None
            if kind==1:
                ensure(not count[3] and state>lastseq and seq not in proposals,"unknown_sequence")
                proposal=uncommitted.pop(seq,None)
                if proposal is not None:
                    ensure(proposal==wire.tobytes(),"unknown_proposal_changed")
                    matched=True
            elif kind==2:
                ensure(not count[3] and state>lastseq and seq==count[1] and target==wire.tobytes(),"unknown_hold_changed")
            else:
                ensure(seq==0 and not np.any(wire[:58]) and np.all(wire[58:]==8),"unknown_damping_changed")
            tail=dict(row=index,kind=kind,proposal=seq,feedback_seq=state,write_returned=bool(ok),
                      begin_ns=beg,end_ns=end,proposal_matches=matched,delivery_unknown=True,committed=False)
            continue
        ensure(live and kind in (1,2,3) and ok==1 and end>=beg>=previous and
               0<mapped<=ready<=beg and np.isfinite(r[13:]).all(),"uncertain_write")
        wire=np.asarray(r[100:187],dtype="<f4")
        if kind==3:
            ensure(seq==0 and not np.any(wire[:58]) and np.all(wire[58:]==8),"wrong_damping")
        else:
            ensure(not count[3] and state>lastseq and end-mapped<8_000_000 and end-min(left,right)<40_000_000
                   and end-pose<120_000_000 and end-(previous or m["key_S_ns"])<20_000_000,"wire_time")
            if kind==1:
                ensure(proposals.pop(seq,None)==(end,wire.tobytes()),"accepted_wire_changed")
                target=wire.tobytes()
            else:
                ensure(target and seq==count[1] and wire.tobytes()==target,"wrong_hold")
            lastseq=state
        previous=end
        count[kind]+=1
    ensure(not proposals and not uncommitted and m["unknown"] is (tail is not None)
           and count[1]==m["accepted"] and count[2]==m["hold_packets"],"incomplete_accounting")
    for name,base,extra in (("body",sum(count[1:3]),bool(tail and tail["kind"]!=3)),
                            ("damping",count[3],bool(tail and tail["kind"]==3))):
        ensure(base+int(extra)==m[name+"_attempts"] and
               base+int(extra and tail["write_returned"])==m[name+"_returned"],"incomplete_"+name)
    if count[1]:
        proof=json.loads((out/"permission.json").read_bytes())
        ensure(proof==dict(scope="r1_feet",key="S",key_ns=m["key_S_ns"],prompt_ns=m["prompt_ns"])
               and 0<m["prompt_ns"]<=m["key_S_ns"]<=m["first_return_ns"],"operator_permission")
    result=dict(verified=tail is None and not m["finger_unknown"],accepted=count[1],holds=count[2],damping=count[3],physical_acceptance=None,
                files={k:site.fingerprint(out/k) for k in ("policy.bin","writes.bin","native.json")})
    if (out/"writer-time.json").is_file():
        measured=json.loads((out/"writer-time.json").read_bytes())
        ensure(measured["schema"]=="rsi3-writer-times/1" and measured["calls"]==m["body_attempts"],
               "writer_record_count")
        if tail and tail["kind"]!=3:
            last_call=measured["last"]
            ensure(not last_call["within_window"] and last_call["seq"]==tail["feedback_seq"] and
                   last_call["row"]==tail["row"] and last_call["returned"]==tail["write_returned"] and
                   last_call["api_end_ns"]==tail["end_ns"],"writer_unknown_not_accounted")
        result["files"]["writer-time.json"]=site.fingerprint(out/"writer-time.json")
    if (out/"owner-timing.json").is_file():
        pace=json.loads((out/"owner-timing.json").read_bytes())
        expected=total+(out/"policy.bin").stat().st_size//POLICY.size
        ensure(pace["schema"]=="r1-owner-timing/1" and pace["queued"]==pace["written"]==expected
               and 0<=pace["peak_pending"]<=2048,"owner_journal_count")
        result["files"]["owner-timing.json"]=site.fingerprint(out/"owner-timing.json")
    if tail:
        result.update(verified_prefix=sum(count),unknown_tail=tail)
    return result


def invoke(out,fd,lock,live,standby=False,entry=None):
    owner=live or standby
    cmd=site.vio_command()
    ensure(cmd[-1].count("timeout -k 2s 10s ")==1,"vio_reader")
    cmd[-1]=cmd[-1].replace("timeout -k 2s 10s ","")
    with site.POSE.open("rb") as src,(out/"vio.log").open("xb") as err:
        vio=sp.Popen(cmd,stdin=src,stdout=sp.PIPE,stderr=err,env=site.ENV)
        try:
            desc=vio.stdout.fileno()
            args=[HERE/("owner" if owner else "listen"),"--standby" if standby else ("--feet" if live else "--listen"),
                  str(fd),str(lock),str(desc),str(out)]
            if entry is not None:
                ensure(owner and (live!=standby),"view_process_scope")
                args[0]=HERE/"r1-owner"
                return entry.serve(args,(fd,lock,desc),dict(site.ENV,CUDA_VISIBLE_DEVICES=GPU,CUDA_CACHE_DISABLE="1"))
            return sp.run(args,pass_fds=(fd,lock,desc),stdin=None if owner else sp.DEVNULL,
                       env=dict(site.ENV,CUDA_VISIBLE_DEVICES=GPU,CUDA_CACHE_DISABLE="1"),
                       timeout=None if live else 85).returncode
        finally:
            if vio.poll() is None:vio.terminate()
            try:vio.wait(timeout=5)
            except sp.TimeoutExpired:
                vio.kill();vio.wait()
            vio.stdout.close()


def station_snapshot(fd,out,wire,maintenance,record,*,vision=False):
    """Keep the original reference window immutable. Only re-observe an
    isolated timing diagnostic before entry, never a sensor or control fault.
    No sender, claim, repair or prior output is allowed in this step.
    """
    first=shared.collect(fd,out,wire,rig=not vision,diagnose_vio_source=maintenance)
    site.save(out/"before.json",first)
    if first["decision"]["blockers"]!=["body_source_gap_over_reference"]:
        return first
    body=first["streams"]["body"]
    if (not first["pairing"]["full"] or body["source"]["max_ms"]>=8 or
        body["publisher_conflict_rows"] or body["flagged_rows"] or
        set(body["issues"])-{"dequeue_gap_over_2.5ms_reference","source_gap_over_reference","tick_gap"}):
        return first
    print("记录本体采样间隔变化，接管前自动重新核实一次。",flush=True)
    record["events"].append("passive_source_recheck")
    refreshed=out/"source-recheck"
    refreshed.mkdir()
    ensure(site.field_read.wire()==wire and not os.path.lexists(PENDING),"owner_or_wire_changed")
    latest=shared.collect(fd,refreshed,wire,rig=not vision,diagnose_vio_source=maintenance)
    site.save(refreshed/"summary.json",latest)
    return latest


def run(action,*,login=False,hands_clear=False,package=None,entry=None,prepare_only=False):
    os.umask(0o077)
    ensure(entry is not None and action in ("onecode","onecode-standby") and
           entry.hands_clear is hands_clear and (not hands_clear or (action=="onecode" and not prepare_only)),
           "r1_only")
    live=action=="onecode"
    ensure(not prepare_only or (live and not entry.spread and not entry.track_palms and not entry.to_view),
           "preparation_only_scope")
    standby=action in ("standby","onecode-standby")
    maintenance=action in ("prepare","stand","onecode")
    ensure((entry is not None)==(action in ("onecode","onecode-standby")),"entry_scope")
    ensure(action in ("onecode","onecode-standby") and
           not (login and standby),"station_scope")
    if action!="listen" or login:ensure(prepare.foreground(),"operator_terminal_required")
    if live or standby:ensure(not os.getenv("SSH_CLIENT") and not os.getenv("SSH_CONNECTION"),"local_terminal_required")
    binding=verify(HERE/"r1-owner")
    import local_verify
    out=Path(tempfile.mkdtemp(prefix="chair3-preflight-s0-",dir=site.ROOT/"data/hardware"))
    print("RSI 3.0 · R1 + FK11 ·","prepare" if prepare_only else action,out,flush=True)
    record=dict(schema="rsi3-station/1",scope=action,preparation_only=prepare_only,started_ns=clock(),events=[],binding=binding,
                requested_route=("prepare" if prepare_only else "standby" if standby else
                                 "full_grip" if entry.full_grip else "to_view" if entry.to_view else "onecode"),
                launch_ns=local_verify.LAUNCH_NS,
                physical_acceptance=None,captures=0,mode_changes=0,program=package,closed=None,
                operator_reported_full_rig=bool(hands_clear),startup_hands_clear=bool(hands_clear),automatic_action_retries=0)
    rc=3
    try:
        with contextlib.ExitStack() as stack:
            deadline=clock()+30_000_000_000
            while True:
                try:
                    fd=stack.enter_context(site.exclusive())
                    break
                except BlockingIOError:
                    ensure(clock()<deadline and not os.path.lexists(PENDING),"operator_lock_busy")
                    if "operator_wait" not in record["events"]:
                        record["events"].append("operator_wait")
                        print("正在等候操作锁，不抢占其他控制器。",flush=True)
                    time.sleep(.2)
            if maintenance:
                run_custody.collect_abandoned(PENDING,GPU_LOCK,record)
            ensure(not os.path.lexists(PENDING),"pending_owner_review")
            if maintenance:
                run_custody.check_previous(PENDING.parent,record,prepare.foreground)
            if standby:
                ensure(not list(PENDING.parent.glob("chair3-preflight-s0-*/next-start-review.json")),
                       "pending_operator_review")
            if maintenance:prepare.ensure_network(record["events"])
            wire=record["wire"]=site.field_read.wire()
            if login:prepare.ensure_login(True,record["events"],out)
            site.ssh_check()
            if live:
                import reboot
                reboot.before_services(fd,out,wire,record)
                if not prepare_only:
                    entry.warm_reference(stack,out,record)
            record["preflight_begin_ns"]=clock()
            from resident_services import inputs
            sources = (inputs(shared,record,vision=bool(entry and live),release_vio=live)
                       if maintenance else contextlib.nullcontext())
            with sources:
                first=station_snapshot(fd,out,wire,maintenance,record,vision=bool(entry and live))
                import console
                if live and reboot.incomplete_discovery(first):
                    import dependencies
                    record["events"].append("post_boot_endpoint_recheck")
                    print("首次命令计数和端点发现不一致。仅重新观测一次，尚未恢复服务或接管。",flush=True)
                    first,_=dependencies.collect_again(first,fd,out/"endpoint-recheck",record)
                console.display(first)
                state=first
                if maintenance:
                    import reboot_recovery
                    if any(name in first["decision"]["eligible_repairs"] for name in ("hands","camera","vio")):
                        if hands_clear:
                            print("检测到手部/VIO/相机依赖缺失或退化，按本轮 --hands-clear 自动核查并按需重启一次，"
                                  "手指可能在 S 前初始化；复查通过后本流程继续。",flush=True)
                        else:
                            print("确认手部维护时请输入 M 并回车。若出现 [sudo] 提示，仅在本机终端输入机载密码。"
                                  "手指可能在 S 前初始化，复查通过后本流程会继续。",flush=True)
                    state,_=reboot_recovery.recover(first,fd,out,record)
                    if state is not first:console.display(state)
                record["dependencies_ok"]=state["decision"]["dependencies_ok"]
            record["preflight_end_ns"]=clock()
            ensure(record["dependencies_ok"] and state["pairing"]["full"] and
                   set(state["onboard"]["bound"])=={"left","right"} and
                   not any(v["samples"] for v in state["activity"].values()),"not_ready "+str(state["decision"]["blockers"]))
            ensure(site.field_read.wire()==wire and meta.query_mode(fd)==dict(name="",form="0",idle=True),
                   "mode_or_wire_changed")
            if prepare_only:
                record["preparation_completed"]=True
                print("现场依赖已复核，仅准备模式结束。未建立运动发布端，未取景。",flush=True)
                rc=0
            else:
                if live:
                    from posture import before_owner
                    record["pre_S_posture"]=before_owner(entry.bundle,out,state)
                if entry:
                    entry.prepare(stack,fd,out,record,standby)
                with GPU_LOCK.open("rb") as gpu:
                    deadline=clock()+30_000_000_000
                    while True:
                        try:
                            fcntl.flock(gpu,fcntl.LOCK_EX|fcntl.LOCK_NB)
                            break
                        except BlockingIOError:
                            ensure(clock()<deadline,"controller_gpu_lock_busy")
                            if "gpu_wait" not in record["events"]:
                                record["events"].append("gpu_wait")
                                print("正在等候本机策略 GPU 锁，不影响其他计算。",flush=True)
                            time.sleep(.2)
                    ensure(not os.path.lexists(PENDING) and site.field_read.wire()==wire and
                           meta.query_mode(fd)==dict(name="",form="0",idle=True),"mode_or_owner_changed")
                    res=sp.check_output(["/usr/bin/nvidia-smi","-i",GPU,
                        "--query-gpu=uuid,name,memory.free","--format=csv,noheader,nounits"],
                        text=True,timeout=10,env=site.ENV)
                    uid,model,free=map(str.strip,res.split(","))
                    ensure(uid==GPU and model=="NVIDIA GeForce RTX 5070 Ti Laptop GPU" and int(free)>2048,
                           "gpu_binding_or_capacity")
                    if live:
                        ensure(prepare.foreground(),"terminal_required")
                        gpu_stat=os.fstat(gpu.fileno())
                        record["gpu_lock_identity"]=[gpu_stat.st_dev,gpu_stat.st_ino]
                        run_custody.start(stack,PENDING,GPU_LOCK,out,record)
                    record["events"].append("native_started")
                    record["native_launch_ns"]=clock()
                    result=invoke(out,fd,gpu.fileno(),live,standby,entry)
                    record["native_exit"]=result
                    m=record["native"]=json.loads((out/"native.json").read_bytes())
                    if (out/"feedback.json").is_file():
                        record["native_feedback"]=json.loads((out/"feedback.json").read_bytes())
                    if (out/"submission.json").is_file():
                        record["submission"]=json.loads((out/"submission.json").read_bytes())
                    verified=record["audit"]=audit(out,m,live or standby)
                    if entry:
                        verified["r1_execution"]=entry.audit(m)
                        verified["finger_delivery"]=record["finger_delivery"]
                        start_hand=record["startup_open"]
                        if start_hand["attempted"] and (not start_hand["verified"] or not m["key_S_ns"]):
                            verified["verified"]=False
                            record["startup_hand_review"]=True
                        if not record["finger_delivery"]["verified"]:verified["verified"]=False
                        for name in ("submission.json","feedback-tail.csv","task.json","progress.bin",
                                     "opening.json","open-hands.intent","origin-8.json","origin-1.json",
                                     "takeover-sample.json","hands-before-S.json","hands-after-S.json",
                                     "spread-input.json","spread-settle.json","spread-assessment.json",
                                     "hands.bin","spread-preview.json","spread-result.json","view-audit.json",
                                     "after-raise-projection.json","compact-result.json","grip-readback.json",
                                     "walk-preview.json","walk-result.json","after-walk-projection.json",
                                     "grip-plan.json","grip-execution.json","landing.json","onecode-result.json",
                                     "offer-8.json","offer-1.json","offer-7.json","offer-2.json","offer-3.json"):
                            if (out/name).is_file():
                                ensure((out/name).resolve()==out/name,"evidence_path_changed")
                                verified["files"][name]=site.fingerprint(out/name)
                        for number in (1,2,3):
                            for item in ("planning-input.json","observation.json","approach/sensor.json",
                                         "approach/camera.json"):
                                name=f"frame-{number}/"+item
                                path=out/name
                                if path.is_file():
                                    ensure(path.resolve()==path,"view_evidence_path_changed")
                                    verified["files"][name]=site.fingerprint(path)
                        for event in record.get("retired_spreads",[])+record.get("unoffered_spreads",[]):
                            retired=out/event["folder"]
                            files=["spread-input.json","spread-settle.json","spread-assessment.json","spread-preview.json"]
                            if event.get("issued",True):files.append("offer-8.json")
                            for item in files:
                                path=retired/item
                                ensure(path.resolve()==path and path.is_file(),"withdrawn_evidence")
                                verified["files"][retired.name+"/"+item]=site.fingerprint(path)
                    site.save(out/"return-audit.json",verified)
                    record["write_audit_complete"]=True
                    if not verified["verified"]:
                        result=3
                        if record.get("startup_hand_review"):
                            status="张手反馈已确认，未接管本体" if start_hand["verified"] else "张手未完成"
                            print(status+"。保留复位记录，请按现场流程确认交还。",m["reason"],flush=True)
                        else:
                            print("存在未知写入或不完整的双手提交，已保留可核对前缀。",m["reason"],flush=True)
                    if standby:
                        record["standby_verified"]=bool(result==0 and m["standby_only"] and
                            m["reason"]=="native_standby_no_authority" and m["prompt_ns"] and
                            m["waited_ns"]>=5_000_000_000 and m["body_matches"]>=2 and
                            not m["key_S_ns"] and not m["requests"] and not m["body_attempts"] and
                            not m["damping_attempts"] and not (out/"permission.json").exists() and
                            all((out/name).stat().st_size==0 for name in ("policy.bin","writes.bin")))
                        if not record["standby_verified"]:result=3
                    rc=0 if result==0 else 3
                    if live and rc==0 and entry.to_view and record.get("view_scope_complete"):
                        print("已按范围完成入镜和同帧注册且已正常退出。未换站、未握椅。",flush=True)
                    elif live and rc==0 and not record.get("onecode",{}).get("physical_success"):
                        rc=4
                        if entry.completed:
                            print("控制已交还。五段已提交，未取得独立握稳判定。")
                        else:
                            print("本轮已退出，未完成握椅。",record.get("tool_error") or
                                  record.get("onecode",{}).get("blocked") or record.get("onecode",{}).get("outcome"))
    except (Exception,KeyboardInterrupt) as e:
        rc=3
        record["fault"]=site.reason(e)
        print("S0 停止",record["fault"],file=sys.stderr)
    finally:
        if live and record.get("closed") is False:
            rc=3
            print("尚不能证明本进程的写端已退出或锁已换人，保留原锁。",PENDING)
        if record.get("handover_review_required"):rc=3
        record.update(exit=rc,ended_ns=clock(),possible_service_finger_initialization="hands_requested" in record["events"])
        if record.get("preflight_end_ns"):
            timing=record["startup_ms"]={"local_checks":(record["started_ns"]-record["launch_ns"])/1.e6,
                "operator_and_link":(record["preflight_begin_ns"]-record["started_ns"])/1.e6,
                "preflight":(record["preflight_end_ns"]-record["preflight_begin_ns"])/1.e6}
            if (record.get("native") or {}).get("prompt_ns"):
                timing["to_S_including_operator"]=(record["native"]["prompt_ns"]-record["launch_ns"])/1.e6
                timing["native_start"]=(record["native"]["prompt_ns"]-record["native_launch_ns"])/1.e6
        site.save(out/"receipt.json",record)
        if live:
            try:
                import receipt_report
                summary=receipt_report.analyze(out)
                site.save(out/"session-report.json",summary)
                for line in receipt_report.explain(summary):print(line,flush=True)
            except Exception as error:
                print("本轮摘要生成失败，保留原始回执。",site.reason(error),flush=True)
        print("回执",out/"receipt.json",flush=True)
    # Outside the owner, SSH/GPU contexts and exclusive locks. Never wait
    # to stop/record an unsafe condition, or consume X from a live owner.
    if live and not prepare_only:
        from result_screen import wait_for_x
        try:wait_for_x(record)
        except (Exception,KeyboardInterrupt) as exc:
            print("结果屏幕已断开，原始回执和退出状态不变。",site.reason(exc),flush=True)
    return rc
