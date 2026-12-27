"""Isolated official Teleop trial with the same foreground custody and protection checks as S0."""
from pathlib import Path
import argparse
import contextlib
import fcntl
import json
import os
import subprocess as sp
import sys
import tempfile
import time
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"runtime3"))
from station import (GPU, GPU_LOCK, PENDING, POLICY, shared, site, meta, ensure, prepare,
                     run_custody, clock, audit, station_snapshot)

def verify(binary):
    meta.checked()
    site.verify_list(HERE/"runtime.sha256")
    ensure(site.fingerprint(site.METATRON/"robot.xml")=="232fb164352fe1557735e09169b32bbdf7221732231ea0546acabfe2d6f29a84",
           "geometry_changed")
    ensure(binary==HERE/"teleop-owner" and binary.resolve()==binary,"host_identity")
    cfg=json.loads((site.METATRON/"robot37.json").read_bytes())
    ensure(cfg["graph_sha256"]==site.GRAPH and len(set(cfg["joint_names"]))==29,"s0_graph")
    symbols=sp.check_output(["/usr/bin/nm","-D",binary],text=True,env=site.ENV)
    tx=any(k in symbols for k in ("dds_write","DataWriter","dds_create_writer","dds_create_publisher"))
    ensure(tx and "MotionSwitcher" not in symbols,"native_output_scope")
    names=sp.check_output(["/usr/bin/nm","-C",binary],text=True,env=site.ENV)
    ensure("MetatronTask::set_teleop(" in names and "MetatronTask::build(" in names and
           all("teleop_trial::ArmIkCorrection::"+method+"(" in names
               for method in ("apply","set_goal","snapshot","restore")) and
           "EntrySession::capture" not in names,"teleop_binary")
    links=sp.check_output(["/usr/bin/ldd",binary],text=True,env=site.ENV)
    ensure(not any(k in links for k in ("not found","ROBO_sim_ws","live20","position-gpu")),"runtime_drift")
    for name,folder in (("libnvinfer.so.10","data/hardware/ws2-import/runtime"),
        ("libcudart.so.12","data/hardware/ws2-import/runtime"),("libddsc.so.0","data/unitree/sdk2/lib"),
        ("libddscxx.so.0","data/unitree/sdk2/lib"),
        ("libmujoco.so.3.3.6","data/validation/rsi-compact-20261224/sim-deps/mujoco")):
        matches=[r.split()[2] for r in links.splitlines() if r.split()[:2]==[name,"=>"]]
        ensure(len(matches)==1 and Path(matches[0]).resolve()==(site.ROOT/folder/name).resolve(),"library_"+name)
    return dict(host=site.fingerprint(binary),source=site.fingerprint(HERE/"runtime.sha256"),
                graph=cfg["graph_sha256"],fk=cfg["fk_sha256"],plan=cfg["plan_sha256"],gpu=GPU,
                history="on_command_accepted",motor_writer=tx,arm_ik=True)


def invoke(out,fd,lock,standby):
    cmd=site.vio_command()
    ensure(cmd[-1].count("timeout -k 2s 10s ")==1,"vio_reader")
    cmd[-1]=cmd[-1].replace("timeout -k 2s 10s ","")
    with site.POSE.open("rb") as src,(out/"vio.log").open("xb") as err:
        vio=sp.Popen(cmd,stdin=src,stdout=sp.PIPE,stderr=err,env=site.ENV)
        try:
            desc=vio.stdout.fileno()
            args=[HERE/"teleop-owner","--standby" if standby else "--rig",str(fd),str(lock),str(desc),str(out)]
            ensure(prepare.foreground(),"operator_terminal_required")
            return sp.run(args,pass_fds=(fd,lock,desc),
                       env=dict(site.ENV,CUDA_VISIBLE_DEVICES=GPU,CUDA_CACHE_DISABLE="1"),
                       timeout=85 if standby else None).returncode
        finally:
            if vio.poll() is None:vio.terminate()
            try:vio.wait(timeout=5)
            except sp.TimeoutExpired:
                vio.kill();vio.wait()
            vio.stdout.close()


def audit_teleop(out,n,standby):
    data=json.loads((out/"teleop.json").read_bytes())
    progress=data["raise_commits"]
    markers=np.array([[.36382495102872264,.17822650042095387,-.057931232365193756],
                      [.3658707269663111,-.20099313520967776,-.05122017835446793]])
    endpoint=np.asarray(data["endpoint_m"],dtype=float)
    ensure(data["schema"]=="rsi3-teleop-trial/2" and data["mode"]==n["mode"]=="Teleop"
        and data["source"]=="MetatronTask::set_teleop" and not data["switches"] and data["arm_ik"] is True
        and data["velocity_xy"]==[0,0] and not data["finger_commands"] and not data["images"]
        and data["physical_acceptance"] is None and data["duration"]==150
        and np.shape(data["torso_marker_m"])==endpoint.shape==(2,3)
        and np.allclose(data["torso_marker_m"],markers,rtol=0,atol=1e-7)
        and np.allclose(endpoint,markers+[0.,0.,.76569796],rtol=0,atol=2e-5)
        and data["committed"]==n["accepted"] and 0<=progress<=150,"teleop_scope")
    ik=data["ik"]
    ensure(ik["solver"]=="ArmIkCorrection" and ik["translation"] is True and ik["rotation"] is False
           and ik["committed"]==n["accepted"] and ik["enabled_commits"]==max(n["accepted"]-1,0)
           and 0<=ik["changed_commits"]<=ik["enabled_commits"]
           and np.allclose([ik[k] for k in ("dt_s","max_rate","max_offset","max_raw_offset","fraction",
                                            "damping","soft_limit_factor","translation_clamp")],
                           [.02,.05,.025,.05,.15,.03,.9,.08],rtol=0,atol=1e-7)
           and 0<=ik["peak_offset_rad"]<=.025001 and 0<=ik["peak_increment_rad"]<=.001001
           and 0<=ik["peak_applied_delta_rad"]<=.025002,"teleop_ik_audit")
    if standby:
        ensure(not any([data["key_A_ns"],data["anchor_ns"],n["key_S_ns"],n["key_H_ns"],
               n["key_X_ns"],n["requests"],n["body_attempts"],n["damping_attempts"],progress]),
               "standby_action")
    if n["accepted"]:
        ensure(0<n["key_S_ns"]<data["anchor_ns"]==n["first_return_ns"] and
               max(data["anchor_error_m"])<2e-5,"teleop_anchor")
        u=progress/150.
        anchor=np.asarray(data["anchor_m"],dtype=float)
        ensure(anchor.shape==(2,3) and np.isfinite(anchor).all(),"teleop_anchor_shape")
        expected=anchor+u**3*(10-15*u+6*u*u)*(endpoint-anchor)
        ensure(np.allclose(data["last_goal_m"],expected,rtol=0,atol=2e-6),"unexpected_hand_reference")
    if data["key_A_ns"]:
        ensure(data["anchor_ns"]>0 and data["key_A_ns"]>=data["anchor_ns"]+1_000_000_000 and
               (not n["key_H_ns"] or data["key_A_ns"]<n["key_H_ns"]),"teleop_authority")
    if progress:
        first=data["first_raise_commit"]
        ensure(1<first<=n["accepted"]-progress+1 and
               0<data["key_A_ns"]<data["first_raise_ns"]<=n["last_return_ns"],"teleop_first_step")
        accepted=[v for v in POLICY.iter_unpack((out/"policy.bin").read_bytes()) if v[6]==2]
        ensure(accepted[first-1][0]==data["first_raise_basis"] and
               accepted[first-1][5]==data["first_raise_ns"] and
               accepted[first-1][1]>=data["key_A_ns"],"teleop_sample")
        jump=abs(np.asarray(accepted[first-1][36:65])-accepted[first-2][36:65])
        data["first_raise_target_delta_rad"]=float(jump.max())
        if n["key_H_ns"]:
            ensure(accepted[first+progress-2][2]<n["key_H_ns"],"teleop_advanced_after_hold")
        if progress==150:
            ensure(data["last_raise_commit"]==first+149 and
                   data["last_raise_ns"]==accepted[first+148][5],"teleop_last_step")
    if n["accepted"]:
        print("静止 Teleop 已提交",n["accepted"],"拍，抬手参考",progress,"/ 150，躯干及骨盆实测峰值",
              round(n["peak_tilt_deg"],2),"度。")
        print("官方双臂 IK 生效",ik["changed_commits"],"/",ik["enabled_commits"],
              "拍，单轴目标修正峰值",round(ik["peak_applied_delta_rad"],6),"rad。")
    if data["angle_fault"]:
        print("角度保护记录",data["angle_fault"])
    return data


def before_teleop_services(fd,out,wire,record):
    """The rig requests only the shared pre-S standing handover."""
    import reboot
    ensure(record.get("scope")=="teleop-rig" and record.get("teleop_entry")=="direct_from_S"
           and record["binding"]["motor_writer"] is True and record["mode_changes"]==0
           and "mode_handover" not in record and "handover_scope" not in record,
           "handover_scope")
    # Keep the trial identity in the receipt. Only this foreground sub-operation
    # uses the standing contract, including its local guard and D confirmation.
    record["handover_scope"]="stand"
    handover=dict(scope=record["handover_scope"],parent_scope=record["scope"],
                  mode_changes=record["mode_changes"],events=record["events"])
    try:
        reboot.before_services(fd,out,wire,handover)
    finally:
        # Preserve an uncertain release even if the shared handler raises.
        for key in ("mode_changes","mode_handover","operator_reported_full_rig"):
            if key in handover:
                record[key]=handover[key]


def run(standby,login):
    live=not standby
    maintenance=live
    action="teleop-standby" if standby else "teleop-rig"
    ensure(not (standby and login),"existing_login_only")
    ensure(prepare.foreground() and not os.getenv("SSH_CLIENT") and not os.getenv("SSH_CONNECTION"),
           "local_operator_terminal_required")
    binding=verify(HERE/"teleop-owner")
    out=Path(tempfile.mkdtemp(prefix="chair3-preflight-s0-",dir=site.ROOT/"data/hardware"))
    print("RSI 3.0 · Metatron S0 ·",action,out,flush=True)
    record=dict(schema="rsi3-station/1",scope=action,started_ns=clock(),events=[],binding=binding,
                physical_acceptance=None,captures=0,mode_changes=0,program=None,closed=None,
                teleop_entry="direct_from_S",automatic_action_retries=0)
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
                before_teleop_services(fd,out,wire,record)
            from resident_services import inputs
            sources = (inputs(shared,record,vision=False,release_vio=live)
                       if maintenance else contextlib.nullcontext())
            with sources:
                first=station_snapshot(fd,out,wire,maintenance,record,vision=False)
                import console
                if live and reboot.incomplete_discovery(first):
                    import dependencies
                    record["events"].append("post_boot_endpoint_recheck")
                    print("首次命令计数和端点发现不一致。仅重新观测一次，尚未恢复服务或接管。",flush=True)
                    first,_=dependencies.collect_again(first,fd,out/"endpoint-recheck",record)
                console.display(first)
                state=first
                if maintenance:
                    import dependencies
                    if "hands" in first["decision"]["eligible_repairs"]:
                        print("确认手部维护时请输入 M 并回车。若出现 [sudo] 提示，仅在本机终端输入机载密码。"
                              "手指可能在 S 前初始化，复查通过后本流程会继续。",flush=True)
                    state,_=dependencies.recover(first,fd,out,record,hands_clear=False)
                    if state is not first:console.display(state)
                record["dependencies_ok"]=state["decision"]["dependencies_ok"]
            ensure(record["dependencies_ok"] and state["pairing"]["full"] and
                   set(state["onboard"]["bound"])=={"left","right"} and
                   not any(v["samples"] for v in state["activity"].values()),"not_ready "+str(state["decision"]["blockers"]))
            ensure(site.field_read.wire()==wire and meta.query_mode(fd)==dict(name="",form="0",idle=True),
                   "mode_or_wire_changed")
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
                result=invoke(out,fd,gpu.fileno(),standby)
                record["native_exit"]=result
                m=record["native"]=json.loads((out/"native.json").read_bytes())
                if (out/"feedback.json").is_file():
                    record["native_feedback"]=json.loads((out/"feedback.json").read_bytes())
                if (out/"submission.json").is_file():
                    record["submission"]=json.loads((out/"submission.json").read_bytes())
                verified=record["audit"]=audit(out,m,True)
                verified["teleop"]=audit_teleop(out,m,standby)
                site.save(out/"return-audit.json",verified)
                record["write_audit_complete"]=True
                if not verified["verified"]:
                    result=3
                    print("最后一次写入送达未知，已保留可核对前缀。",m["reason"],flush=True)
                if standby:
                    record["standby_verified"]=bool(result==0 and m["standby_only"] and
                        m["reason"]=="native_standby_no_authority" and m["prompt_ns"] and
                        m["waited_ns"]>=5_000_000_000 and m["body_matches"]>=2 and
                        not m["key_S_ns"] and not m["requests"] and not m["body_attempts"] and
                        not m["damping_attempts"] and not (out/"permission.json").exists() and
                        all((out/name).stat().st_size==0 for name in ("policy.bin","writes.bin")))
                    if not record["standby_verified"]:result=3
                rc=0 if result==0 else 3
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
        site.save(out/"receipt.json",record)
        print("回执",out/"receipt.json",flush=True)
    return rc


def main():
    os.umask(0o077)
    cli=argparse.ArgumentParser(prog="teleop-trial.sh",allow_abbrev=False)
    group=cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--rig",action="store_true",help="独立吊架全承重，现场 S 接管，A 抬手至握椅入镜目标")
    group.add_argument("--verify-standby",action="store_true",help="只核对五秒待命，所有按键禁用")
    group.add_argument("--check",action="store_true",help="仅本机文件和符号核对，无设备")
    cli.add_argument("--login",action="store_true",help="仅 --rig，可按需在本机进行 SSH 认证")
    args=cli.parse_args()
    ensure(not args.login or args.rig,"login_is_live_only")
    if args.check:
        print(json.dumps(verify(HERE/"teleop-owner"),indent=2))
        return 0
    if args.rig:
        print("独立静止 Teleop，官方双臂 IK 开启。吊架须独立承托全重、双手空载、关节全范围净空、无其他控制器，监护与独立急停就位。"
              "S 使 29 轴立即出力，A 向握椅入镜手位抬手一次，幅度大于旧版。"
              "双手会向前、向上和横向移动，具体位移取决于 S 锚点，请确认完整路径净空。"
              "保持吊架，无行走、物体接触或合指。"
              "如需维护，D 会撤去原厂支撑，M 可能导致手指初始化。")
    else:
        print("只验证独立 Teleop 宿主五秒待命。禁用所有动作键，不维护机载服务。")
    return run(args.verify_standby,args.login)

if __name__=="__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError,ValueError,OSError,sp.SubprocessError) as exc:
        print("Teleop 入口停止",site.reason(exc),file=sys.stderr)
        raise SystemExit(3)
