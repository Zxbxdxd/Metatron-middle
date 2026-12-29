"""g0001 console to private field worker, live inputs only. No playback argument."""
from __future__ import annotations
from pathlib import Path
from contextlib import contextmanager,ExitStack
import gc
import json
import os
import signal
import socket
import struct
import subprocess as sp
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
from policy import HERE,Owner,Engine,ensure,assets,clock,site,np,ROOT
from field_wire import ACK,REQUEST,proposal
import preflight as p
import prepare

DRY,ACTOR,HOLD,VIEW,GRIP,GIVEN,LOAD,ALIGN = (1<<i for i in range(8))
PREFETCH=256
STANDBY=512
FORECAST_READY=1024
DROP_FORECAST=2048
SURVEY=8192
STREAM=16384
FRAME = 148*8


def decode(data,*,exposure=False):
    ensure(len(data)==FRAME,"incomplete_sensor_frame")
    seq,tick,mode,ns,source,mapped,ready,left,right,pose,vio_rx,flags = struct.unpack_from("<12q",data)
    t = clock()
    ensure(seq>0 and source>0 and 0<mapped<=ns<=ready<=t and 0<pose<=vio_rx<=ns and
           0<min(left,right)<=max(left,right)<=ns and 0<=mode<=255 and
           (flags==VIEW if exposure else flags in (DRY,STANDBY,ACTOR,ACTOR|HOLD,ACTOR|PREFETCH,ACTOR|HOLD|PREFETCH,
                                                   FORECAST_READY,DROP_FORECAST,SURVEY,STREAM)),
           "invalid_field_frame")
    arr = np.frombuffer(data,"<f8",offset=96)
    ensure(np.isfinite(arr).all(),"non_finite_sensor")
    return dict(seq=seq,tick=tick,mode=mode,ns=ns,source=source,mapped=mapped,ready=ready,flags=flags,
        left_ns=left,right_ns=right,pose_ns=pose,vio_rx_ns=vio_rx,
        q=arr[:29],dq=arr[29:58],tau=arr[58:87],imu=arr[87:94],root=arr[94:97],
        velocity=arr[97:100],fingers=arr[100:112],rates=arr[112:124],current=arr[124:136])


def actor(peer,graph,bundle,out,scope):
    from rsi_sim2real.compact_approach import ConfinedApproach
    from grip_lane import NativeLane
    template=ConfinedApproach(bundle[1],bundle[2],runtime=(None,bundle[3]))
    prepared=NativeLane(Owner(bundle,graph)) if scope in ("rig","prompt","standby") else None
    lane = None
    last_dry=0
    first=None
    standby=bytearray()
    survey=bytearray()
    observer=Owner(bundle,graph) if scope=="stream" else None
    stream_count=0
    forecast=None
    dropped=[]
    forecast_seq=0
    def state_bytes(data):
        return data[:88]+data[96:]  # exclude only the IPC flags word
    gc.collect()
    gc.disable()
    try:
        with (out/"cold.bin").open("xb") as evidence:
            while True:
                data = peer.recv(8192)
                if not data:
                    break
                if len(data)==32:
                    code,cycles,seq,drops=struct.unpack("<4q",data)
                    ensure(code==4096 and scope=="rig" and lane is not None and lane.inflight is None
                           and lane.owner.cursor==cycles>0 and lane.owner.last_seq==seq
                           and len(dropped)==drops,"unexpected_terminal_receipt")
                    if lane.owner.forecast is not None:
                        lane.owner.cancel_prediction()
                    forecast=None
                    break
                if len(data)==ACK:
                    ensure(lane is not None and forecast is None,"unexpected_motor_return")
                    if not lane.receive(data):
                        break
                    continue
                received=clock()
                s = decode(data)
                if scope=="stream":
                    ensure(s["flags"]==STREAM and lane is None and observer is not None,"stream_only")
                    start,finish=observer.unsubmitted_s0(s)
                    reply=struct.pack("<5q",s["seq"],received,start,finish,clock())
                    ensure(peer.send(reply)==len(reply),"stream_reply")
                    stream_count+=1
                    continue
                if s["flags"]==FORECAST_READY:
                    ensure(scope=="rig" and lane is not None and lane.cursor is None and
                           lane.inflight is None and forecast is None and s["seq"]>forecast_seq,
                           "unexpected_forecast")
                    owner=lane.owner
                    ensure(owner.cursor>0 and owner.partial==8 and owner.pending is None and
                           owner.native.stats["committed"]==owner.cursor,"uncommitted_s0")
                    if owner.forecast is None:
                        owner.precompute(s,committed=True)
                    ensure(owner.forecast==(s["seq"],0) and graph.precomputed is not None,"forecast_identity")
                    forecast_seq=s["seq"]
                    forecast=(state_bytes(data),owner.cursor)
                    reply=struct.pack("<3q",forecast_seq,owner.cursor,clock())
                    ensure(peer.send(reply)==len(reply),"short_readiness")
                    continue
                if s["flags"]==DROP_FORECAST:
                    ensure(scope=="rig" and lane is not None and lane.inflight is None and
                           forecast==(state_bytes(data),lane.owner.cursor) and
                           lane.owner.forecast==(s["seq"],0),"cannot_discard_submitted_action")
                    lane.owner.cancel_prediction()
                    dropped.append(dict(seq=s["seq"],completed=lane.owner.cursor,at_ns=clock()))
                    forecast=None
                    continue
                if s["flags"]&PREFETCH:
                    ensure(scope=="rig" and lane is not None and forecast is None,"orphan_prefetch")
                    if s["flags"]&HOLD:
                        lane.stop()
                    lane.precompute(s)
                    continue
                if s["flags"] in (DRY,STANDBY,SURVEY):
                    ensure(lane is None and s["seq"]>last_dry and
                           (s["flags"]==DRY or (s["flags"]==STANDBY and scope in ("rig","prompt","standby"))
                            or (s["flags"]==SURVEY and scope=="r2")),"invalid_dry_request")
                    last_dry=s["seq"]
                    # Same encoder, graph and serialization as first hold. The
                    # diagnostic owner cannot accept an ACK or enter live control.
                    warm=Owner(bundle,graph,cold_template=template)
                    request=NativeLane(warm).propose(s)
                    ensure(peer.send(request)==len(request),"short_warm_response")
                    if s["flags"]==DRY:
                        evidence.write(struct.pack("<2q",received,clock())+data+request)
                    elif s["flags"]==SURVEY:
                        survey.extend(struct.pack("<4q",received,graph.request_ns,graph.reply_ns,clock())+data+request)
                    else:
                        standby.extend(struct.pack("<5q",s["seq"],received,graph.request_ns,graph.reply_ns,clock()))
                else:
                    ensure(scope=="rig" and s["flags"]&ACTOR,"invalid_rig_acl")
                    if lane is None:
                        ensure(s["seq"]>last_dry and prepared.owner.native is None and
                               graph.precomputed is None,"dirty_takeover")
                        lane=prepared
                        first=dict(seq=s["seq"],source_mapped_ns=s["mapped"],received_ns=received)
                    else:
                        ensure(forecast==(state_bytes(data),lane.owner.cursor),"unmatched_forecast_release")
                        forecast=None
                    if s["flags"]&HOLD:
                        lane.stop()
                    ensure(lane.cursor is None,"rig_only")
                    msg=lane.propose(s)
                    if first["seq"]==s["seq"]:
                        first.update(graph_request_ns=graph.request_ns,graph_reply_ns=graph.reply_ns,
                                     proposal_ns=clock())
                    ensure(peer.send(msg)==len(msg),"short_policy_response")
                    if first["seq"]==s["seq"]:
                        first["sent_ns"]=clock()
    finally:
        gc.enable()
        if observer is not None:
            site.save(out/"stream-actor.json",dict(queries=stream_count,instances=1,
                committed=observer.cursor,history_entries=len(observer.actor.yesterday),
                policy="S0",inputs=len(observer.actor.inputs),issued_targets=0,
                native_substeps=observer.native.stats["substeps"] if observer.native is not None else 0))
        if survey:
            with (out/"r2-first.bin").open("xb") as save:
                save.write(survey)
        if standby:
            (out/"standby-timing.bin").write_bytes(standby)
        if first is not None:
            site.save(out/"first-policy.json",first)
        if lane is not None:
            site.save(out/"forecast-drops.json",dict(dropped=dropped,pending=forecast is not None))
            lane.owner.archive(out)


@contextmanager
def actor_cores(graph):
    # The DDS worker already inherited the whole allowed mask. Partition only
    # our two policy threads, never reserve CPUs or change a system policy.
    previous=os.sched_getaffinity(0)
    cpu=previous & {1,5}
    gpu=os.sched_getaffinity(graph.process.pid) & {6,7}
    separated=False
    try:
        if len(cpu)==len(gpu)==2:
            os.sched_setaffinity(graph.process.pid,gpu)
            os.sched_setaffinity(0,cpu)
            separated=True
        graph.meta["worker_cpus"]=dict(actor=sorted(os.sched_getaffinity(0)),
            engine=sorted(os.sched_getaffinity(graph.process.pid)),separated=separated)
        yield
    finally:
        if separated:os.sched_setaffinity(0,previous)


def bridge(fd,out,scope,graph,bundle,*,capture=None):
    ensure(scope in ("listen","r2","stream","rig","prompt","standby","view") and (scope=="view")==bool(capture),"unknown_scope")
    binary=HERE/("owner" if scope in ("rig","prompt","standby") else "listen")
    ensure(site.fingerprint(site.POSE)=="cf36f11d2422c875c8ac00c0d9af1eca45071b047b24724df5abd3e1befda00f",
           "unexpected_VIO_consumer")
    cmd=site.vio_command()
    ensure(cmd[-1].count("timeout -k 2s 10s ")==1,"VIO_command_changed")
    cmd[-1]=cmd[-1].replace("timeout -k 2s 10s ","")
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    with parent,child,site.POSE.open("rb") as script,(out/"vio.log").open("xb") as err:
        os.environ.pop("CYCLONEDDS_URI",None)
        violet=sp.Popen(cmd,stdin=script,stdout=sp.PIPE,stderr=err,env=site.ENV)
        try:
            args=[binary,"--"+scope,str(child.fileno()),str(fd),str(violet.stdout.fileno()),out]
            host=sp.Popen(args,pass_fds=(child.fileno(),fd,violet.stdout.fileno()),
                          stdin=None if scope in ("rig","prompt","standby") else sp.DEVNULL,env=site.ENV)
            child.close()
            try:
                if scope=="view":
                    parent.settimeout(25.)
                    pair=capture.once(bundle,parent)
                else:
                    with actor_cores(graph):
                        actor(parent,graph,bundle,out,scope)
            finally:
                parent.close()
                host.wait(timeout=12)
            if scope=="view":
                ensure(host.returncode==0,"exposure_pair_rejected")
                return pair
            return host.returncode
        finally:
            if violet.poll() is None:
                violet.terminate()
            try:
                violet.wait(timeout=5)
            except sp.TimeoutExpired:
                violet.kill();violet.wait()


PENDING=site.ROOT/"data/hardware/g0001-owner-unreconciled"


def interlock(out):
    with PENDING.open("x") as f:
        f.write(str(out)+"\n")
        f.flush()
        os.fsync(f.fileno())
    return PENDING.stat().st_ino


def reconcile(out,ino,m):
    same_intent(out,ino)
    ensure(m["finger_attempts"]==m["left_returned"]==m["right_returned"]==0 and not m["grip_authorized"],
           "unexpected_rig_hand_activity")
    clean=(m["body_attempts"]==m["body_returned"]==0 and not m["damping_attempts"])
    normal=(m["operator_X"] and m["reason"]=="operator_exit" and
            m["body_attempts"]==m["body_returned"] and m["damping_returned"]==m["damping_attempts"]==20)
    if m["unknown"] or not (clean or normal):
        return False
    PENDING.rename(out/"intent.closed")
    return True


def same_intent(out,ino):
    ensure(PENDING.is_file() and not PENDING.is_symlink() and PENDING.stat().st_ino==ino and
           PENDING.stat().st_nlink==1 and PENDING.stat().st_uid==os.getuid() and
           PENDING.read_text()==str(out)+"\n" and not os.path.lexists(out/"intent.closed"),
           "owner_lock_drift")


def offer_exit_review(out,ino,m,checked):
    """Optional manual close after a known timing stop. Never restart the owner."""
    from returns import audit,RELEASE
    import select
    import termios
    if (m.get("release_clock")!=RELEASE or m["reason"] not in
            {"rig_release_deadline","expired_before_dispatch","native_actor_late",
             "expired_policy_request","expired_policy_sample"} or m["unknown"] or m["operator_X"] or
            not 0<m["body_attempts"]==m["body_returned"]==checked["returned_by_dds"] or
            m["damping_attempts"]!=20 or m["damping_returned"]!=20 or checked["damping_returns"]!=20 or
            not checked["verified"] or checked["late"] or checked["unreturned"] or
            checked["unconfirmed_proposal_prefix"] or not prepare.foreground()):
        return False
    same_intent(out,ino)
    actor=json.loads((out/"actor.json").read_bytes())
    native=json.loads((out/"minimal.json").read_bytes())
    ensure(native["committed"]==actor["complete_cycles"]==m["cycles_complete"] and
           native["substeps"]==m["body_returned"]-m["hold_returned"] and m["phase"]==m["step"]==0,
           "inconsistent_native_returns")
    print("本轮已停止。",m["reason"],"本体写入返回",m["body_returned"],
          "完整策略拍",m["cycles_complete"],"阻尼返回 20/20。程序无法判断现场是否已交还。")
    print("仅当操作员已确认控制退出、设备静止、吊架独立承托全重、无其他控制器且监护到位，"
          "输入 C 并回车归档本轮。保留中断结果，随后程序退出，不重发动作。其他输入或超时保留锁。",
          flush=True)
    termios.tcflush(0,termios.TCIFLUSH)
    start=clock()
    if not select.select([0],[],[],60)[0] or sys.stdin.readline()!="C\n":
        return False
    if not prepare.foreground() or clock()-start>=60_000_000_000:
        return False
    ensure(json.loads((out/"owner.json").read_bytes())==m and
           json.loads((out/"return-audit.json").read_bytes())==checked==audit(out,m),"exit_receipt_changed")
    note=dict(schema="g0001-operator-reconciliation/1",reason=m["reason"],scope="rig",
              operator_report=["exit_confirmed","stationary","fully_suspended","no_other_controller","supervised"],
              operator_authorized_manual_archive=True,reviewed_ns=clock(),retry=False,
              physical_acceptance=None,audit=checked,lock_inode=ino)
    with (out/"operator-reconciliation.json").open("x") as f:
        f.write(site.diagnose.encode(note))
        f.flush()
        os.fsync(f.fileno())
    same_intent(out,ino)
    PENDING.rename(out/"intent.closed")
    print("已按现场确认归档本次中断。程序结束。",flush=True)
    return True


def local_wire(events):
    """Let an existing, transient IPv4 assignment finish before any SSH or DDS.
    Never activate a profile, re-open a field session or replace a wrong route."""
    end=clock()+4_000_000_000
    while True:
        try:
            return site.field_read.wire()
        except ValueError as exc:
            if "not enough values to unpack" not in str(exc):
                raise
            if not events or events[-1]!="awaiting_local_address":
                events.append("awaiting_local_address")
            ensure(clock()<end,"G1_local_IPv4_or_direct_route_missing")
            time.sleep(.1)


@contextmanager
def operator_session(report):
    """Only wait to enter a new session. Never retry any operation inside the lock."""
    start=clock()
    with ExitStack() as stack:
        while True:
            try:
                fd=stack.enter_context(site.exclusive())
                break
            except BlockingIOError:
                if os.path.lexists(PENDING) or clock()-start>=30_000_000_000:
                    raise
                if "awaiting_operator_lock" not in report["events"]:
                    report["events"].append("awaiting_operator_lock")
                    print("另一现场进程持有操作锁，最多等候 30 秒，不抢锁、不结束其他进程。",flush=True)
                time.sleep(.2)
        report["operator_lock_wait_ns"]=clock()-start
        yield fd


def run(scope,login=False,hands_clear=False):
    os.umask(0o077)
    ensure(not hands_clear or scope=="rig","hands_clear_scope")
    ensure(scope in ("listen","r2","stream") or (scope in ("rig","prompt","standby") and prepare.foreground()),"foreground_terminal_required")
    ensure(scope not in ("prompt","standby") or not (login or hands_clear),"prompt_no_maintenance")
    binding=p.verify()
    bundle=assets.resolve()
    out=site.folder()
    print("g0001",scope,out,flush=True)
    report=dict(schema="g0001-host/1",scope=scope,program=p.PROGRAM,task=p.TASK,
        captured=0,mode_changes=0,physical_acceptance=None,started_ns=clock(),events=[],
        source_sha256=site.fingerprint(HERE.parent/"SOURCE.sha256"))
    report["verified"]=binding
    report["hands_clear_this_run"]=hands_clear
    if hands_clear:
        print("本轮已授权按需重启手服务一次，S 前手指可能初始化。保持吊架独立全承重、双手上电空载、"
              "全范围净空、监护及急停就位。S 仍单独确认本体接管。",flush=True)
    rc=3
    ino=None
    try:
        with operator_session(report) as fd:
            if scope in ("rig","r2","stream","prompt","standby"):
                ensure(not PENDING.exists() and not PENDING.is_symlink(),"unreconciled_owner_see_"+str(PENDING))
            if scope=="rig":
                prepare.ensure_network(report["events"])
            report["wire"]=local_wire(report["events"])
            if login:
                ensure(prepare.foreground(),"foreground_login_required")
                prepare.ensure_login(True,report["events"],out)
            site.ssh_check()
            report["events"].append("local_mux_checked")
            if scope in ("rig","r2","stream","prompt","standby"):
                import console
                first=p.collect(fd,out,report["wire"],rig=True,diagnose_vio_source=scope=="rig")
                site.save(out/"before.json",first)
                console.display(first)
                snap=first
                if scope=="rig":
                    import dependencies
                    snap,_=dependencies.recover(first,fd,out,report,hands_clear=hands_clear)
                report["dependency_check"]=dict(blockers=snap["decision"]["blockers"],
                    pairing=snap["pairing"],vio=snap["vio"],alignment=snap.get("vio_alignment"))
                if snap is not first:
                    console.display(snap)
                blockers=snap["decision"]["blockers"]
                # The rig scope has no visual task, image capture or A4 GPU lease.
                ensure(not blockers and snap["decision"]["dependencies_ok"] and
                       (snap.get("pairing") or {}).get("full"),"dependencies_not_ready "+str(blockers))
                ensure(set(snap["onboard"]["bound"])=={"left","right"} and
                       snap["mode_detail"]["idle"] and not any(v["samples"] for v in snap["activity"].values()),
                       "handover_or_binding_changed")
                if scope=="rig":
                    print("吊架模式只做 29 轴接管和保持。保持独立全承重、净空、监护和急停。"
                          "正在准备本机策略，请等待接管提示。",flush=True)
                elif scope=="prompt":
                    print("仅注册本体发布端核对匹配。S 禁用，提示后退出，不发控制或阻尼。",flush=True)
                elif scope=="standby":
                    print("仅核对完整待命窗口。S 禁用，等待结束自动退出，不发控制或阻尼。",flush=True)
                else:
                    print("R2 只读联调。仅用无写端程序和实时反馈，不接受 S，不生成写入回执。",flush=True)
            with Engine.active(out) as graph:
                report["controller"]=graph.meta
                report["events"].append("query_mode")
                report["mode"]=p.meta.query_mode(fd)
                ensure(report["mode"]["idle"] and report["mode"]["form"]=="0","mode_occupied")
                ensure(site.field_read.wire()==report["wire"],"wire_changed_during_start")
                if scope=="rig":
                    ensure(site.field_read.wire()==report["wire"] and prepare.foreground(),"wire_or_terminal_changed")
                    # This is only a crash interlock. The native foreground
                    # owner records permission after an actual single S key.
                    ino=interlock(out)
                report["events"].append("starting_host")
                rc=bridge(fd,out,scope,graph,bundle)
                if scope in ("prompt","standby"):
                    from returns import audit
                    m=json.loads((out/"owner.json").read_bytes())
                    checked=audit(out,m)
                    report["return_audit"]=checked
                    site.save(out/"return-audit.json",checked)
                    ensure(m["prompt_only"] and checked["verified"] and
                           not any(m[k] for k in ("key_S_ns","operator_S_ns","body_attempts",
                               "finger_attempts","damping_attempts","cycles_complete","unknown")) and
                           not (out/"permission.json").exists() and
                           all(not (out/name).exists() or (out/name).stat().st_size==0
                               for name in ("submissions.bin","proposals.bin","damping.bin")),
                           "unexpected_prompt_output")
                    reason="standby_window_complete_no_authority" if scope=="standby" else "prompt_reached_no_authority"
                    report["prompt_verified"]=bool(rc==0 and m["reason"]==reason
                        and m["body_matches_at_prompt"]>=2 and m["prompt_ns"]>0 and m["standby_count"]>0)
                    if not report["prompt_verified"]:rc=3
                    if scope=="standby":
                        report["standby_verified"]=bool(report["prompt_verified"] and m["standby_verify_only"]
                            and m["standby_valid_ns"]==5_000_000_000 and m["standby_pauses"]==m["standby_resumed"]
                            and m["standby_end_ns"]-m["first_prompt_ns"]>=m["standby_valid_ns"])
                        if not report["standby_verified"]:rc=3
                if scope=="stream":
                    measured=json.loads((out/"stream-actor.json").read_bytes())
                    observed=json.loads((out/"owner.json").read_bytes())
                    report["stream"]=measured
                    ensure(measured["committed"]==measured["history_entries"]==measured["issued_targets"]==
                           measured["native_substeps"]==observed["body_attempts"]==observed["finger_attempts"]==
                           observed["damping_attempts"]==0 and measured["instances"]==1 and
                           measured["inputs"]==37 and (rc or measured["queries"]==observed["stream_queries"]),
                           "stream_accounting")
                if ino is not None:
                    status=json.loads((out/"owner.json").read_bytes())
                    from returns import audit
                    checked=audit(out,status)
                    report["return_audit"]=checked
                    site.save(out/"return-audit.json",checked)
                    ensure(checked["verified"],"return_audit_incomplete")
                    report["closed"]=reconcile(out,ino,status)
                    if not report["closed"]:
                        rc=3
            # The sender and GPU worker have both exited. Keep the operator
            # lock until the operator has either closed this stop or declined.
            if ino is not None and not report["closed"]:
                if offer_exit_review(out,ino,status,checked):
                    report["closed"]=True
                    report["events"].append("operator_closed_interrupted_run")
    except BaseException as exc:
        rc=3
        report["fault"]=site.reason(exc)
        if scope in ("stream","r2","listen"):
            import traceback
            report["fault_context"]=[dict(file=Path(t.filename).name,line=t.lineno,method=t.name)
                                      for t in traceback.extract_tb(exc.__traceback__)[-6:]]
        print("现场宿主停止",report["fault"],file=sys.stderr,flush=True)
    finally:
        if (out/"owner.json").exists():
            report["owner"]=json.loads((out/"owner.json").read_bytes())
            if ino is not None and "return_audit" not in report:
                # Preserve evidence even if the actor or post-write check failed.
                # A manual reconciliation is still required in this branch.
                try:
                    from returns import audit
                    report["return_audit"]=audit(out,report["owner"])
                except Exception as error:
                    report["return_audit_error"]=site.reason(error)
            if (out/"first-policy.json").is_file():
                report["first_policy"]=json.loads((out/"first-policy.json").read_bytes())
            explain(report["owner"],report.get("first_policy"))
            result=report.get("return_audit",{})
            if result.get("native_history_verified"):
                print("S0 已核对原生子步",result["native_substeps_checked"],
                      "额外保持写入",result["hold_packets"],"未派发预计算丢弃",result["discarded_forecasts"],
                      "最后未完成子步数",result["partial_steps"])
                if result.get("measured_cycle_hz") is not None:
                    print("完整策略拍实测 %.2f Hz，写入间隔 P50/P95/P99（ms）"%result["measured_cycle_hz"],
                          [round(v,3) for v in result["return_gap_ms_p50_p95_p99"]])
                print("关节实测相对起点最大变化 %.5f rad，躯干倾角峰值 %.2f°"%
                      (result["measured_q_peak_from_start_rad"],report["owner"]["peak_measured_torso_deg"]))
        if ino is not None and not report.get("closed"):
            print("现场结果待对账，禁止自动重试。请保持现场防护并核对",out,flush=True)
        report["possible_service_finger_initialization"]="hands_requested" in report["events"]
        if (out/"engine.log").exists():
            report["engine_evidence"]=site.fingerprint(out/"engine.log")
        report.update(exit=rc,ended_ns=clock())
        site.save(out/"receipt.json",report)
        print("回执",out/"receipt.json",flush=True)
    return rc


def explain(m,first=None):
    if "body_packets" in m:
        counts={label:m[k] for label,k in (("本体","body_packets"),("左手","left_packets"),
                ("右手","right_packets"),("VIO","vio_accepted"))}
        print("原生接收计数",counts)
        missing=[k for k,v in counts.items() if not v]
        if missing and not m["scheduled"]:
            print("同步开始前未取得有效反馈",", ".join(missing),"。本轮未进入策略计时。")
    if m["unknown"]:
        print("有写入结果或时限未确认。保留现场独立保护和执行锁，不能重放。")
    elif m["body_attempts"]==0:
        print("无本体写入。",m["reason"])
    else:
        print("本体写入返回",m["body_returned"],"/",m["body_attempts"],
              "完整策略拍",m["cycles_complete"],"阻尼返回",m["damping_returned"],
              "。写入返回不代表电机到位或双脚承重。")
    if m.get("rig_window_diagnostic"):
        if m.get("first_request_ns"):
            def elapsed(start,end):
                return "%.3f ms"%((end-start)/1e6) if start and end else "未记录"
            post=m["first_request_ns"]
            print("首拍序号",m["first_seq"],"按键到取样",elapsed(m["key_S_ns"],m["first_mapped_ns"]),
                  "取样到请求",elapsed(m["first_mapped_ns"],post),
                  "请求剩余预算",elapsed(post,m["first_deadline_ns"]))
            if first and first["seq"]==m["first_seq"]:
                print("首拍策略进程收到请求到调用引擎",elapsed(first["received_ns"],first.get("graph_request_ns")),
                      "引擎往返",elapsed(first.get("graph_request_ns"),first.get("graph_reply_ns")),
                      "请求到策略发回",elapsed(post,first.get("sent_ns")))
            print("请求到宿主收到回包",elapsed(post,m["first_reply_ns"]),
                  "按键到首次写入返回",elapsed(m["key_S_ns"],m["first_write_return_ns"]))
            if m["reason"].startswith("native_actor_late"):
                print("超时发生在第",m["cycles_complete"]+1,"个策略周期，"
                      "本次等待预算",elapsed(m["last_request_ns"],m["last_deadline_ns"]),
                      "宿主收包用时",elapsed(m["last_request_ns"],m["last_reply_ns"]))
        if m["scheduled"]:
            print("吊架预检统计仅作诊断。新反馈",m["new_feedback"],"/",m["scheduled"],
                  "调度迟到",m["late"],"无新值",m["stale"],"及时提案",m["warmup_valid"],"/",m["warmup"])
        else:
            print("S0 启动预热及时返回",m["warmup_valid"],"/",m["warmup"],
                  "提示时本体匹配端数",m.get("body_matches_at_prompt",0))
        print("本体全程 tick 跳号",m["source_skips"],"同 tick 有效更新",m["same_tick_updates"],
              "未变重复",m["duplicates"],"最大源间隔 %.3f ms，最大接收间隔 %.3f ms" %
              (m["body_source_gap_max_ns"]/1e6,m["body_arrival_gap_max_ns"]/1e6))
        if m.get("first_prompt_ns"):
            print("待命有效 %.3f 秒，暂停 %d 次，复核恢复 %d 次，忽略接管键 %d 次"%
                  (m["standby_valid_ns"]/1e9,m["standby_pauses"],m["standby_resumed"],m["standby_ignored_keys"]))
        if m["rig_admitted"]:
            print("进入实时检查后本体间隔达到 8 ms 的次数",m["body_gaps"]-m["body_gaps_at_admission"],
                  "待命预热",m.get("standby_count",0),"收到 S",bool(m.get("key_S_ns",m["operator_S_ns"])),
                  "实际运行新反馈",m["active_fresh"],"/",m["active_slots"])
    elif m["source_skips"] or m["missed"]:
        print("预检新反馈",m["new_feedback"],"/",m["scheduled"],"唤醒迟到",m["late"],
              "未获新值",m["stale"],"连续流 tick 跳号",m["source_skips"])
    if m.get("release_clock") and m.get("monitor_observations"):
        print("同期只读计时可用新反馈",m["monitor_fresh"],"/",m["monitor_observations"],
              "其中延后取得",m["monitor_deferred"],"最大间隔 %.3f ms"%(m["monitor_gap_max_ns"]/1e6))
    if m.get("r2_first_count"):
        print("独立首拍总数",m["r2_first_count"],"满足开拍预算",m["r2_first_fit"],
              "八次反馈检查均及时",m["r2_first_all_inputs"],"。仅为只读证据。")
    if m.get("first_write_return_ns") and "last_write_return_ns" in m:
        span=m["last_write_return_ns"]-m["first_write_return_ns"]
        print("本体写入返回跨度 %.3f ms，实际最大相邻间隔 %.3f ms，延后取样 %d 次"%
              (span/1e6,m["write_gap_max_ns"]/1e6,m["active_deferred"]))
        if m["cycles_complete"]>=2 and span>0:
            print("本体全部写入返回实测 %.2f Hz，含额外保持包"%((m["body_returned"]-1)*1e9/span))
        if m.get("first_changed_ns"):
            print("S 到首笔变化目标返回 %.3f ms，H 锁定"%((m["first_changed_ns"]-m["key_S_ns"])/1e6),
                  bool(m.get("key_H_ns")),"X 退出",bool(m.get("key_X_ns")))
        if m["body_returned"]<=2 and not m["unknown"]:
            print("只写到原生延迟段，首个改变目标的子步尚未写入。")


if __name__=="__main__":
    ensure(sys.argv[1:] in (["prompt"],["standby"],["listen"],["listen","--login"],["r2"],["r2","--login"],
           ["stream"],["stream","--login"],["rig"],["rig","--login"],
           ["rig","--hands-clear"],["rig","--login","--hands-clear"]),"explicit_scope_only")
    raise SystemExit(run(sys.argv[1],"--login" in sys.argv[2:],"--hands-clear" in sys.argv[2:]))
