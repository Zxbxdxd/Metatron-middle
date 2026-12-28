"""R1 pre-S recovery of independently diagnosable reboot faults.

Nothing here can authorize S, publish a command or select an image. Operator
confirmation is per service. A durable request consumes the single attempt.
"""
import ast
import hashlib
import json
import os
import termios
import time
from concurrent.futures import ThreadPoolExecutor

import dependencies as dep
import inspect_services
import mode_transfer
import prepare
import recovery_plan
from preflight import ensure,meta,site,d,arm_issues

CAMERA=site.ROOT/"hardware/put_cup_local/alignment/restart_insight9.py"
CAMERA_PIN="e4bdfbd1fc9720b1a8acd6a92e54b8ccd56c34a3360222dc7efde5ddb7ffa0c7"
# These two already-installed locations apply only to this passive reader.
HAND_READER=('export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 '
    'LD_LIBRARY_PATH="$HOME/cyclonedds-0.10.2/build/lib:$LD_LIBRARY_PATH" '
    'PYTHONPATH="$HOME/unitree_sdk2_python:$PYTHONPATH"; '
    'exec timeout 20s /usr/bin/python3 -B - --hand-status-only')


def known_faults(s):
    """Recognize missing data, never clear a readiness blocker."""
    if (s.get("mode_detail")!=dep.IDLE or s.get("mode")!="idle" or
        not (s.get("gpu") or {}).get("available") or not s.get("coverage") or
        s["coverage"]["issues"] or s["coverage"]["overlap_s"]<4. or
        set(s.get("endpoints") or {})!=set(d.STATES+d.COMMANDS) or
        any(s["endpoints"][name][field] != 0 for name in d.COMMANDS[1:]
            for field in ("publishers","writers_seen")) or
        min(s["endpoints"][d.COMMANDS[0]][field] for field in ("readers_seen","subscribers"))<1 or
        d.command_check(s["endpoints"],s.get("activity"))[0] or
        arm_issues(s.get("dds"),s.get("activity"))):
        return ()
    dep.readiness(s)  # checks the original decision and immutable resource identity
    errors=s.get("errors",{})
    if errors and errors!={"camera_geometry":"camera_sources"}:return ()
    blockers=set(s["decision"]["blockers"])
    if not blockers:return ()
    camera="camera_geometry" in blockers
    missing_vio=d.vio_absent(s.get("vio") or {},s.get("onboard") or {})
    if "vio_unavailable" in blockers and not missing_vio:return ()
    if camera and not (missing_vio and recovery_plan.camera_missing(s.get("camera"))):return ()
    if not camera and not s.get("optics"):return ()
    if camera:blockers.remove("camera_geometry")
    if missing_vio:blockers.discard("vio_unavailable")
    blockers.discard("feedback_pairing_unverified")
    h=s.get("onboard") or {}
    if not h.get("stable"):return ()
    actions=["camera"] if camera else []
    if blockers:
        faults=recovery_plan.hand_faults(s)
        if set(faults.values())=={"silent_worker","unbound"} and len(faults)==2:
            live=next(side for side,kind in faults.items() if kind=="silent_worker")
            if (set(h["workers"])!={live} or set(h["bound"])!={live} or
                blockers!={"missing_hand_left","missing_hand_right","binding_contradiction_"+live}):
                return ()
            # The laptop alone cannot establish why the other side is silent.
            # Only an independent onboard count can complete the diagnosis.
            actions.append("hands")
        elif faults=={"left":"silent_worker","right":"silent_worker"}:
            # After a cable or power cycle, both serial workers may be
            # producing good samples onboard but neither DDS participant
            # is discoverable here. A restart still requires a fresh
            # two-sided onboard proof and an explicit foreground M.
            sides={"left","right"}
            if (set(h["workers"])!=sides or set(h["bound"])!=sides or
                blockers!={"missing_hand_left","missing_hand_right",
                           "binding_contradiction_left","binding_contradiction_right"}):
                return ()
            if any(s["endpoints"][name][k]!=0
                   for name in (*d.STATES[1:],*d.COMMANDS[1:])
                   for k in (("publishers","writers_seen") if name in d.STATES
                             else ("subscribers","readers_seen"))):
                return ()
            actions.append("hands")
        elif "hands" not in s["decision"]["eligible_repairs"]:
            return ()
    return tuple(actions)


def compare(a,b,service):
    ensure(service in known_faults(a) and known_faults(a)==known_faults(b) and
           a["wire"]==b["wire"] and a["decision"]["blockers"]==b["decision"]["blockers"],
           "reboot_fault_changed")
    prepare.same_generation(a["onboard"],b["onboard"])
    ensure(a["dds"].get(dep.p.ARM)==b["dds"].get(dep.p.ARM),"arm_endpoint_changed")
    for name in d.STATES+d.COMMANDS:
        fields=("publishers","writers_seen") if name in d.STATES else (
                "publishers","writers_seen","subscribers","readers_seen")
        ensure(all(a["endpoints"][name][k]==b["endpoints"][name][k] for k in fields),
               "reboot_endpoints_changed")
    if service=="hands":
        ensure(recovery_plan.hand_faults(a)==recovery_plan.hand_faults(b),"worker_changed")


def onboard_topics():
    script=(site.STATION/"hand_status.py").read_bytes()
    ensure(hashlib.sha256(script).hexdigest()==inspect_services.HAND_STATUS,"hand_probe_changed")
    code,text=site.command([*site.MUX,site.PEER,HAND_READER],payload=script,timeout=25)
    ensure(code==0,"hand_probe_failed")
    report=json.loads(text)
    ensure(report["schema"]=="hand-status/1" and "dds_error_type" not in report,"onboard_probe_unverified")
    return {k:report[k] for k in ("service","service_after","status_topics")}


def check_split(snapshot,board):
    ensure("hands" in known_faults(snapshot),"no_split_hand_fault")
    source=snapshot["onboard"]
    for item in (board["service"],board["service_after"]):
        ensure(all(item[k]==source["service"][k] for k in ("ActiveState","SubState","MainPID",
                         "NRestarts","ActiveEnterTimestampMonotonic")),"onboard_worker_changed")
    for side,kind in recovery_plan.hand_faults(snapshot).items():
        obs=board["status_topics"][side]
        if kind=="unbound":
            ensure(obs["announced"]==obs["expected_type"]==obs["sources"]==obs["samples"]==0
                   and not obs["channel_counts"],"unbound_side_active")
        else:
            ensure(kind=="silent_worker" and obs["announced"]==obs["expected_type"]==obs["sources"]==1
                   and obs["samples"]>0 and obs["channel_counts"]=={"6":obs["samples"]},
                   "bound_side_not_verified")


def camera_service_only():
    """Extract the one pinned stop/start pair. Do not import the old scene,
    start a capture or execute the legacy launcher's verification stage."""
    raw=CAMERA.read_bytes()
    ensure(hashlib.sha256(raw).hexdigest()==CAMERA_PIN,"camera_procedure_changed")
    code,=[ast.literal_eval(n.value) for n in ast.parse(raw).body if isinstance(n,ast.Assign)
           and len(n.targets)==1 and getattr(n.targets[0],"id",None)=="REMOTE"]
    return code.encode()


def local_check(wire):
    dep.guard(wire)
    ensure(not os.getenv("SSH_CONNECTION") and not os.getenv("SSH_CLIENT"),"local_terminal_required")
    site.ssh_check()


def verify_quiet(snapshot,fd,out,service):
    local_check(snapshot["wire"])
    ensure(site.query(fd)=="idle","mode_not_idle")
    # Count real commands again after the human decision. Do not use old counts to initiate maintenance.
    with ThreadPoolExecutor(max_workers=2) as pool:
        inspection=pool.submit(inspect_services.detail)
        hand=pool.submit(onboard_topics) if service=="hands" else None
        observed=mode_transfer.observe(fd,snapshot["wire"])
        status=inspection.result()
        probe=hand.result() if hand else inspect_services.camera_service()
    site.save(out/("reboot-quiet-"+service+".json"),dict(observation=observed,detail=status,probe=probe))
    mode_transfer.validate(observed,False)
    ensure(all(observed["activity"][name]["matches"]==0 for name in ("left","right")),
           "hand_publisher_present")
    ensure(not d.command_check(snapshot["endpoints"],observed["activity"])[0],"new_external_source")
    fresh=site.onboard()
    prepare.same_generation(snapshot["onboard"],fresh)
    if service=="camera":
        ensure(d.vio_absent(snapshot["vio"],fresh),"active_vio_no_camera_cycle")
        dep.service_check(status,"vio",fresh,{})
    else:
        check_split(snapshot,probe)
        dep.service_check(status,"hands",fresh,recovery_plan.hand_faults(snapshot))
    local_check(snapshot["wire"])
    ensure(meta.query_mode(fd)==dep.IDLE,"mode_changed")
    return fresh,probe


def authorize_camera():
    ensure(prepare.foreground(),"operator_terminal_required")
    print("两轮均未发现 Insight9 元数据，纯 VIO 未运行。将仅恢复一次相机数据服务。"
          "若服务已开启，将短暂停止并重新启动。不会取图。",flush=True)
    print("确认其他相机任务已退出，设备可靠承托、现场净空、监护与急停就位。",flush=True)
    termios.tcflush(0,termios.TCIFLUSH)
    start=time.monotonic()
    answer=input("本轮确认恢复相机数据服务请输入 I 并回车，其他输入取消  ")
    ensure(answer.strip().upper()=="I" and time.monotonic()-start<60 and prepare.foreground(),
           "camera_recovery_cancelled")


def request_once(out,name,source,record,operation):
    ensure(name in ("camera","hands") and name+"_requested" not in record["events"],"repeated_repair")
    with (out/(name+".intent")).open("x") as f:
        f.write(site.diagnose.encode(dict(service=name,generation=source["service"],
                                          time_ns=time.monotonic_ns(),automatic_retry=False)))
        f.flush()
        os.fsync(f.fileno())
    record["events"].append(name+"_requested")
    operation()
    record["events"].append(name+"_returned")


def recover(first,fd,out,record):
    """Supplement standard recovery for verified discovery failures.
    Never overwrite blockers. Every actual change needs a new full snapshot."""
    original=known_faults(first)
    s=first
    if not original:return dep.recover(s,fd,out,record)
    for service in original:
        if s["decision"]["dependencies_ok"]:break
        if service not in known_faults(s):break
        local_check(s["wire"])
        confirmed,_=dep.collect_again(s,fd,out/("reboot-confirm-"+service),record)
        if confirmed["decision"]["dependencies_ok"]:return confirmed,out
        # Startup discovery may finish on its own. Never issue a repair
        # merely because the earlier window was bad. If the dependency is
        # now verified, continue with a fresh window for the remaining ones.
        if service not in known_faults(confirmed):
            before=set(s["decision"]["blockers"])
            after=set(confirmed["decision"]["blockers"])
            own_prefixes=("camera_",) if service=="camera" else (
                "hand_","missing_hand_","binding_contradiction_")
            ensure(after<before and not any(x.startswith(own_prefixes) for x in after) and
                   confirmed["mode_detail"]==dep.IDLE and confirmed["wire"]==s["wire"] and
                   not d.command_check(confirmed["endpoints"],confirmed["activity"])[0] and
                   not arm_issues(confirmed.get("dds"),confirmed["activity"]),
                   "reboot_fault_changed")
            if service=="camera":ensure(confirmed.get("optics"),"camera_recovery_not_proven")
            else:ensure(set((confirmed.get("onboard") or {}).get("bound",{}))=={"left","right"} and
                        all(confirmed["streams"][side]["rows"]>0 and
                            not confirmed["streams"][side]["issues"] for side in ("left","right")),
                        "hands_recovery_not_proven")
            s=confirmed
            record["events"].append(service+"_recovered_without_restart")
            continue
        compare(s,confirmed,service)
        if service=="camera":
            prior=inspect_services.camera_service()
            if not prior["enabled"] and service in dep.readiness(confirmed):
                return dep.recover(confirmed,fd,out,record)
            payload=camera_service_only()
            authorize_camera()
            fresh,probe=verify_quiet(confirmed,fd,out,service)
            ensure(probe==prior,"camera_changed_during_prompt")
            def operation():
                rc,_=site.command([*site.MUX,site.PEER,"exec timeout 75s /usr/bin/python3 -IBu -"],
                                  payload=payload,timeout=80)
                ensure(rc==0,"camera_service_return_unverified")
        else:
            dual=recovery_plan.hand_faults(confirmed)=={"left":"silent_worker","right":"silent_worker"}
            print("本机连续两窗未发现双手端点。正在独立核对机载双手实际发布。" if dual else
                  "本机未收到双手反馈，日志显示只绑定一侧。核对机载实测后才可重新枚举。",flush=True)
            proof=onboard_topics()
            check_split(confirmed,proof)
            site.save(out/"reboot-hand-proof.json",proof)
            if dual:
                print("机载两侧反馈有效，本机未发现端点。M 将仅重启一次手服务以重新枚举和发布，手指可能动作。",flush=True)
                record["onboard_hands_without_local_dds"]=True
            dep.confirm_hands(True,False,record)
            fresh,_=verify_quiet(confirmed,fd,out,service)
            def operation():
                prepare.repair_hands(fresh)
        local_check(confirmed["wire"])
        try:
            request_once(out,service,fresh,record,operation)
        except (Exception,KeyboardInterrupt) as exc:
            # Loss of a reply never restores the request budget. Keep the
            # original outcome even if a passive snapshot looks healthy.
            record["service_error"]=site.reason(exc)
            if service+"_requested" in record["events"]:
                record["events"].append(service+"_unconfirmed_no_retry")
                print(service,"请求未确认，本轮只复查状态，停止启动。",flush=True)
                try:dep.collect_again(confirmed,fd,out/("reboot-uncertain-"+service),record)
                except (Exception,KeyboardInterrupt) as secondary:
                    record["passive_check_error"]=site.reason(secondary)
            raise
        s,_=dep.collect_again(confirmed,fd,out/("reboot-after-"+service),record)
        if dep.can_settle(s) and service in known_faults(s):
            s,_=dep.collect_again(s,fd,out/("reboot-settled-"+service),record)
        dep.verify_effect(service,s,fresh)
        record["events"].append(service+"_feedback_verified")
        ensure(set(s["decision"]["blockers"])<=set(first["decision"]["blockers"]),
               "new_dependency_fault")
    # The shared recovery code can now process a missing pure VIO normally.
    ensure(not any(name+"_requested" in record["events"] and name in dep.readiness(s)
                   for name in ("hands","camera")),"would_repeat_recovery")
    return dep.recover(s,fd,out,record)

