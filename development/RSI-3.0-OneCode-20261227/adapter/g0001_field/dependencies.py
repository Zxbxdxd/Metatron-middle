"""Foreground maintenance before control. Preserve each failed check and verify every repair."""
from concurrent.futures import ThreadPoolExecutor
import os
import termios
import time

import preflight as p
from preflight import ensure,site,d,meta
import prepare
import a4_gpu3
import inspect_services
from recovery_plan import SIDES,HAND_BUS

ORDER=("camera","hands","vio")
IDLE=dict(name="",form="0",idle=True)
PENDING=site.ROOT/"data/hardware/g0001-owner-unreconciled"


def readiness(snapshot):
    decision=a4_gpu3.decision(snapshot)
    ensure(decision==snapshot["decision"],"snapshot_decision_changed")
    allowed=tuple(decision["eligible_repairs"])
    ensure(allowed==tuple(k for k in ORDER if k in allowed),"unknown_repair")
    if allowed:
        ensure(snapshot.get("mode_detail")==IDLE and snapshot["mode"]=="idle" and
               not d.command_check(snapshot["endpoints"],snapshot["activity"])[0] and
               not p.arm_issues(snapshot.get("dds"),snapshot.get("activity")),"extended_checks_incomplete")
        if snapshot.get("vision_scope")!="not_requested" and "camera" not in allowed:
            ensure(snapshot["optics"]==p.optics(snapshot["camera"]),"camera_metadata_changed")
    return allowed


def guard(wire):
    ensure(prepare.foreground(),"foreground_terminal_required")
    ensure(not PENDING.exists() and not PENDING.is_symlink(),"unreconciled_controller")
    ensure(site.field_read.wire()==wire,"wire_changed")


def collect_again(snapshot,fd,path,record):
    guard(snapshot["wire"])
    path.mkdir()
    rig=snapshot.get("scope")=="rig_body_only"
    new=p.collect(fd,path,snapshot["wire"],rig=rig)
    site.save(path/"summary.json",new)
    record["after"]=new
    record.setdefault("checks",[]).append(dict(stage=path.name,blockers=new["decision"]["blockers"],
                                              repairs=new["decision"]["eligible_repairs"]))
    return new,path


def confirm_hands(rig,hands_clear,record):
    ensure(prepare.foreground(),"foreground_terminal_required")
    if rig and hands_clear:
        record["hand_maintenance_consent"]="hands_clear_this_run"
        record["support"]="operator_reported_rig_service_only"
        return
    termios.tcflush(0,termios.TCIFLUSH)
    print("需要重新枚举双手，手指可能在本体接管前动作。确认吊架独立全承重、全范围净空、"
          "双手上电空载、现场监护和独立急停就位、无其他控制器。")
    prompt="同意本次重启一次手服务请输入 M"
    if not rig:
        prompt+="，双脚承重准备可输入 FEET 后按原流程确认"
    answer=input(prompt+"，其他输入取消。 ").strip()
    if not rig and answer=="FEET":
        prepare.ask("仅重新枚举双手一次，结果未知即停。")
        record["support"]="operator_reported_feet_only"
    else:
        ensure(answer=="M","operator_cancelled")
        record["support"]="operator_reported_rig_service_only"
    record["hand_maintenance_consent"]="foreground_maintenance"


def service_check(status,service,fresh,faults):
    unit=status["service"]
    ensure(status["stable"] and set(unit)=={"MainPID","StateChangeTimestampMonotonic","NRestarts",
            "ActiveState","SubState"} and all(v==fresh["service"][k] for k,v in unit.items()),
           "service_generation_changed")
    if service=="hands":
        ensure(set(fresh["hand_adapter"])==set(status["usb"])==set(fresh["usb"]) and
               all(status["usb"][k]["path"]==v==HAND_BUS for k,v in fresh["hand_adapter"].items()),"usb_changed")
        for side,port in fresh["bound"].items():
            if faults.get(side)=="usb_renumbered":
                ensure(port not in status["usb"],"old_hand_port_reappeared")
            else:
                ensure(port in status["usb"] and (status["usb"][port]["service_open"] is not False
                       or faults.get(side)=="silent_worker"),"bound_port_closed")
    elif service=="vio":
        vio=status["vio"]
        # The installed launcher stops any existing pure-VIO instance cleanly,
        # so an active but degraded stream is restartable when identity is pinned.
        ensure(vio.get("launcher_hash")==d.VIO_LAUNCHER and not vio["known_process_names"],
               "vio_process_or_identity_unresolved")


def check_silent_worker(probe,snapshot):
    # A host-only drop is not evidence that restarting the hand controller can help.
    service=snapshot["onboard"]["service"]
    for obs in (probe["service"],probe["service_after"]):
        ensure(all(obs[k]==service[k] for k in ("ActiveState","SubState","MainPID","NRestarts",
               "ActiveEnterTimestampMonotonic")),"onboard_probe_generation_changed")
    for side,reason in snapshot["decision"]["hand_recovery_reasons"].items():
        stat=probe["status_topics"][side]
        ensure(stat["samples"]==stat["sources"]==0,"onboard_"+side+"_active_check_host_DDS")
        if reason=="silent_worker":
            ensure(stat["announced"]==stat["expected_type"]==1,"onboard_"+side+"_publisher_unverified")


def recheck(previous,snapshot,fd,out,service):
    """The second full window must independently identify the same repair and service."""
    prepare.same_generation(previous["onboard"],snapshot["onboard"])
    for name in d.STATES+d.COMMANDS:
        keys=("writers_seen","publishers") if name in d.STATES else (
              "writers_seen","publishers","subscribers","readers_seen")
        ensure(all(previous["endpoints"][name][k]==snapshot["endpoints"][name][k] for k in keys),"endpoints_changed")
    ensure(previous["dds"].get(p.ARM)==snapshot["dds"].get(p.ARM),"arm_endpoint_changed")
    faults=snapshot["decision"].get("hand_recovery_reasons",{})
    info={}
    if service=="hands":
        ensure(faults and faults==previous["decision"].get("hand_recovery_reasons"),"hand_fault_changed")
        if "silent_worker" in faults.values():
            info["onboard_dds"]=inspect_services.hand_topics()
            site.save(out/"hand-topics.json",info["onboard_dds"])
            check_silent_worker(info["onboard_dds"],snapshot)
    if service=="camera":
        info["camera"]=inspect_services.camera_service()
        site.save(out/"camera-status.json",info["camera"])
        ensure(not info["camera"]["enabled"],"camera_enabled_without_topics_no_restart")
    guard(snapshot["wire"])
    ensure(site.query(fd)=="idle","mode_not_idle")
    # Keep the last command-count window close to service start, after any operator prompt.
    with ThreadPoolExecutor(max_workers=2) as pool:
        job=pool.submit(inspect_services.detail)
        counts,interval=p.read_activity(fd)
        status=job.result()
    info.update(activity=counts,interval=interval,inspection=status,hand_faults=faults)
    site.save(out/("before_"+service+".json"),info)
    ensure(not d.command_check(snapshot["endpoints"],counts)[0] and not p.arm_issues(snapshot["dds"],counts),
           "external_writer_or_incomplete_coverage")
    fresh=site.onboard()
    prepare.same_generation(snapshot["onboard"],fresh)
    service_check(status,service,fresh,faults)
    if service=="vio":
        ensure(d.vio_restartable(previous.get("vio") or {},fresh) and
               d.vio_restartable(snapshot["vio"],fresh),"vio_status_changed")
    ensure(meta.query_mode(fd)==IDLE,"mode_changed")
    guard(snapshot["wire"])
    return fresh


def verify_effect(service,snapshot,before):
    blockers=snapshot["decision"]["blockers"]
    if service=="hands":
        h=snapshot.get("onboard") or {}
        unit=h.get("service",{})
        ports=h.get("hand_adapter",{})
        bound=h.get("bound",{})
        ensure(h.get("stable") and unit.get("ActiveState")=="active" and unit.get("SubState")=="running" and
               int(unit["MainPID"])>0 and unit["StateChangeTimestampMonotonic"]!=
               before["service"]["StateChangeTimestampMonotonic"] and set(bound)==set(h["workers"])==set(SIDES)
               and len(set(bound.values()))==2 and ports==before["hand_adapter"] and
               all(ports.get(v)==HAND_BUS for v in bound.values()) and
               not any("hand" in k or "binding" in k for k in blockers) and
               (snapshot.get("capture") or {}).get("complete") and
               all(snapshot["streams"][k]["rows"]>0 and not snapshot["streams"][k]["issues"] for k in SIDES),
               "hands_not_verified")
        print("双手新绑定",bound,"反馈条数",{k:snapshot["streams"][k]["rows"] for k in SIDES},flush=True)
    elif service=="camera":
        # If VIO came up on its own, the new body-only scan no longer requests CameraInfo.
        cam=snapshot["camera"] if "camera" in snapshot else meta.camera()
        ensure(cam and p.optics(cam).get("profile"),"camera_not_verified")
        print("相机发布源、分辨率和内参已复核，未订阅图像。",flush=True)
    else:
        ensure(snapshot.get("vio") and snapshot["vio"]["frames"]>0 and
               not snapshot["vio"]["issues"],"vio_not_verified")
        print("纯 VIO 位姿流已恢复，帧数",snapshot["vio"]["frames"],flush=True)


def can_settle(snapshot):
    """Re-observe discovery and timing gaps only, never discard an actuator or source fault."""
    blockers=set(snapshot["decision"]["blockers"])
    if not blockers or snapshot.get("mode_detail")!=IDLE:
        return False
    transient={"feedback_pairing_unverified","vio_unavailable","A4_GPU3_unavailable",
               "camera_geometry","missing_hand_left","missing_hand_right",
               "hand_stream_or_endpoint_left","hand_stream_or_endpoint_right",
               "binding_contradiction_left","binding_contradiction_right"}
    if blockers-transient:
        return False
    if "camera_geometry" in blockers and snapshot["errors"]["camera_geometry"]!="camera_sources":
        return False
    timing={"no_samples","no_interval","dequeue_gap_over_40ms_reference","source_gap_over_reference"}
    if any(set(snapshot["streams"].get(side,{}).get("issues",()))-timing for side in SIDES):
        return False
    pose=(snapshot.get("vio") or {}).get("issues",())
    transient_pose=set(d.VIO_DEGRADED_ISSUES)|set(d.VIO_ABSENT_ISSUES)
    return not set(pose)-transient_pose


def refresh_transient(snapshot,fd,out,record):
    """Bounded passive recovery only. No action if the first window reported a control conflict."""
    if not can_settle(snapshot):
        return snapshot,out
    blockers=set(snapshot["decision"]["blockers"])
    if "A4_GPU3_unavailable" in blockers:
        if not snapshot.get("gpu"):return snapshot,out
        from gpu_wait import wait_gpu
        print("等待已绑定的 A4 GPU3 空闲，保留现有任务。",flush=True)
        probes=[]
        record["gpu_wait"]=probes
        if not wait_gpu(30,probes):return snapshot,out
    elif readiness(snapshot):
        return snapshot,out
    print("依赖暂未就绪，自动重新发现并复查一次。",flush=True)
    record["events"].append("passive_recheck")
    return collect_again(snapshot,fd,out/"rediscovery",record)


def recover(snapshot,fd,out,record,*,hands_clear=False):
    rig=snapshot.get("scope")=="rig_body_only"
    ensure(not hands_clear or rig,"hands_clear_scope")
    readiness(snapshot)
    if snapshot["decision"]["dependencies_ok"]:return snapshot,out
    guard(snapshot["wire"])
    snapshot,final=refresh_transient(snapshot,fd,out,record)
    initial=readiness(snapshot)
    events=record["events"]
    for service in initial:
        remaining=readiness(snapshot)
        if not remaining:break
        ensure(set(remaining)<=set(initial),"new_dependency_fault")
        if service not in remaining:continue
        ensure(remaining[0]==service,"dependency_order_changed")
        print("正在再次核实",service,"的缺失状态、控制权和命令活动。",flush=True)
        previous=snapshot
        snapshot,final=collect_again(previous,fd,out/("confirm_"+service),record)
        pending=readiness(snapshot)
        if service not in pending:
            if snapshot["decision"]["dependencies_ok"] or pending:
                events.append(service+"_recovered_without_restart")
            continue
        ensure(set(pending)<=set(remaining) and pending[0]==service,"repair_plan_changed")
        if service=="hands":
            confirm_hands(rig,hands_clear,record)
        fresh=recheck(previous,snapshot,fd,out,service)
        # Reserve exactly one request for this service in this run, even if SSH returns no result.
        with (out/(service+".intent")).open("x") as f:
            f.write(site.diagnose.encode(dict(service=service,generation=fresh["service"],
                    time_ns=time.monotonic_ns(),automatic_retry=False)))
            f.flush()
            os.fsync(f.fileno())
        events.append(service+"_requested")
        failure=None
        try:
            if service=="hands":
                print("正在重新枚举 BrainCo，手指可能动作。若需密码，只输入机载 sudo 提示。",flush=True)
                prepare.repair_hands(fresh)
            elif service=="camera":
                print("启动已确认关闭的 Insight9 采集服务，不取景。",flush=True)
                status=inspect_services.camera_service(start=True)
                site.save(out/"camera-return.json",status)
                ensure(status["enabled"],"camera_not_enabled")
            else:
                print("启动已登记的纯 VIO 服务，随后复查实际位姿流。",flush=True)
                prepare.repair_vio(fresh)
            events.append(service+"_returned")
        except (Exception,KeyboardInterrupt) as error:
            failure=site.reason(error)
            record["service_error"]=failure
            print(service,"请求结果未确认，本轮不再请求。",failure,flush=True)
        snapshot,final=collect_again(snapshot,fd,out/("after_"+service),record)
        if failure is not None:
            raise ValueError(service+"_unconfirmed_no_retry")
        # A service may return before discovery converges. Allow just one extra
        # passive observation, never a second service request or motion attempt.
        pending=readiness(snapshot)
        if can_settle(snapshot) and (not pending or service in pending):
            print(service,"已返回，仍在等待有效反馈。只复查一次，不重复启动。",flush=True)
            events.append(service+"_settling")
            snapshot,final=collect_again(snapshot,fd,out/("settled_"+service),record)
        if snapshot["decision"]["blockers"]:
            print("复查结果",snapshot["decision"]["blockers"],"手部绑定",
                  (snapshot.get("onboard") or {}).get("bound"),"本体及双手反馈条数",
                  {k:v["rows"] for k,v in snapshot["streams"].items()},
                  "VIO 帧数",(snapshot.get("vio") or {}).get("frames"),flush=True)
        verify_effect(service,snapshot,fresh)
        events.append(service+"_feedback_verified")
        if service in readiness(snapshot):break
    if events and final!=out:
        guard(snapshot["wire"])
        print("恢复后仍有阻塞" if snapshot["decision"]["blockers"] else "已复查全部所需依赖",
              snapshot["decision"]["blockers"],flush=True)
    return snapshot,final

