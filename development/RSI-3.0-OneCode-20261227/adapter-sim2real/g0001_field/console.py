"""3.0 chair_approach_grip g0001. Explicit commissioning, receipt and action admission."""
from pathlib import Path
import argparse
import os
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
import preflight as p
from preflight import site, meta, ensure, d
import prepare
import a4_gpu3


def stamp():
    return site.diagnose.taipei(time.time_ns())


def display(snapshot):
    h=snapshot.get("onboard") or {}
    gpu=snapshot.get("gpu") or {}
    counts=snapshot.get("activity") or {}
    reason=snapshot["decision"]["blockers"]
    print("MotionSwitcher",snapshot.get("mode_detail"))
    print("5 秒命令统计（有效条数、实际发令端、已匹配端）",
          {k:(v["samples"],v["active_writers"],v["matches"]) for k,v in counts.items()})
    print("手服务日志绑定",h.get("bound"),"当前 USB",h.get("usb"),
          "反馈条数",{k:v["rows"] for k,v in snapshot["streams"].items()})
    print("域 84 骨盆 VIO",snapshot.get("vio"),"  配对",snapshot.get("pairing"))
    if "vio_alignment" in snapshot:
        print("VIO 对齐前排除了无法按时间配对的启动帧，详见原始记录。",snapshot["vio_alignment"]["excluded"])
    if snapshot.get("vision_scope")=="not_requested":
        print("吊架本体模式，未查询相机或远端 GPU。")
    elif snapshot.get("vision_scope")=="vio_source":
        print("纯 VIO 缺流，仅核对相机元数据，不查询 A4。",snapshot.get("optics"))
    else:
        if gpu.get("local"):
            res = gpu.get("resident") or {}
            tag = f" (resident profile={res.get('profile')} MPS={int(bool(res.get('mps_active')))} SM={res.get('sm_pct')}%)" if res else " (待按需加载)"
            ignored = gpu.get("ignored_desktop_gpu_apps") or []
            if ignored:
                tag += f" [已忽略 {len(ignored)} 个桌面 GUI GPU 进程]"
            print("本机 RTX 5070 Ti 视觉",gpu.get("free_mib"),"MiB 可用，利用率",gpu.get("utilization"),"%" + tag)
        else:
            print("A4 GPU3",gpu.get("free_mib"),"MiB 可用，利用率",gpu.get("utilization"),"%")
        print("相机元数据",snapshot.get("optics"))
    print("依赖阻塞",reason,"  诊断",snapshot["decision"]["diagnostic"])
    if snapshot["errors"]: print("检测异常",snapshot["errors"])
    if snapshot["decision"]["eligible_repairs"]:
        print("可复查并按需恢复",snapshot["decision"]["eligible_repairs"],
              snapshot["decision"].get("hand_recovery_reasons",""),flush=True)
        return
    for hint in site.guidance(reason+list(snapshot["errors"].values())):print("  ·",hint.replace("GPU4","GPU3"))



def new_record(action):
    return dict(schema="chair-approach-grip-g0001-field/2",task=p.TASK,action=action,started=stamp(),
                events=[],adapter_motor_commands=0,captures=0,mode_changes=0,control_acquired=False,
                physical_acceptance=None,hardware_ready=False,field_submission_allowed=False,
                action_authorized=False,automatic_action_retries=0,vision_gpu=3)


def run(action,login=False):
    import dependencies
    from feedback import read,summarize
    os.umask(0o077)
    ensure(action in ("check","probe","prepare","test") and (not login or action=="prepare"),"action_scope")
    if action=="prepare":
        ensure(prepare.foreground(),"foreground_terminal_required")
    record=new_record(action)
    record["verification"]=p.verify()
    import timing
    timing.verify()
    record["verification"]["readers"]["bin/timed"]=timing.SHA
    if action=="check":
        from hostcheck import check
        check()
        print("交付包外的仿真源码差异（不装入现场进程）",record["verification"]["unloaded_simulation_source_differences"])
        print("g0001 静态绑定和只读组件自检通过",p.PROGRAM,"未连接设备")
        return 0
    out=site.folder()
    print("3.0 g0001 记录目录",out,flush=True)
    rc=2
    try:
        with site.exclusive() as fd:
            if action=="prepare":
                wire=prepare.ensure_network(record["events"])
                prepare.ensure_login(login,record["events"],out)
            else:
                wire=site.field_read.wire()
                site.ssh_check()
            snap=p.collect(fd,out,wire,timed=action=="test")
            record["snapshot"]=snap
            site.save(out/"before.json",snap)
            display(snap)
            final=out
            if action=="prepare":
                snap,final=dependencies.recover(snap,fd,out,record)
                if final!=out:display(snap)
            record["dependencies_ok"]=snap["decision"]["dependencies_ok"]
            if snap.get("capture") and snap.get("vio"):
                record["timing"]=summarize(read(final,snap))
                print("反馈复算（总时点、本体缺新值、四路配对候选）",
                    {k:(v["slots"],v["body_unavailable"],v["paired_candidates"])
                    for k,v in record["timing"]["scheduled"].items()})
            rc=0 if record["dependencies_ok"] else 3
            if action=="test":
                if (snap.get("capture") or {}).get("complete") and snap.get("vio") and snap.get("pairing"):
                    metrics=timing.audit(final,snap)
                    record["deadlines"]=metrics
                    print("6 秒定时读取，本体与双手首次可用",metrics["body_hand_at_first_poll"],
                          "，时隙内可用",metrics["body_hand_within_slot"],
                          "，同步复算含 VIO",metrics["paired_vio_after_collection"],"/",metrics["slots"])
                    print("最长连续缺槽",metrics["longest_unavailable_slots"])
                print("未进入动作。定时接收结果不授予身体执行权。")
                rc=3
    except (Exception,KeyboardInterrupt) as error:
        record["fault"]=site.reason(error)
        print("已停止",record["fault"],file=sys.stderr)
        for hint in site.guidance([record["fault"]]):
            print(hint.replace("GPU4","GPU3"),file=sys.stderr)
    finally:
        record["finger_motion_possible"]="hands_requested" in record["events"]
        record.update(ended=stamp(),exit=rc)
        site.save(out/"receipt.json",record)
    print("现场事件",record["events"])
    print("依赖检查结束，无身体或手指控制指令，服务重启可能触发自身的手指初始化。")
    return rc


def main():
    parser=argparse.ArgumentParser(prog="g1.sh",description="3.0 握椅 g0001 独立现场入口 · A4 GPU3",
                                   allow_abbrev=False)
    commands=parser.add_subparsers(dest="action",required=True)
    commands.add_parser("check",help="仅离线校验")
    commands.add_parser("probe",help="仅现场只读检查，需已有 SSH")
    commands.add_parser("test",help="仅真机反馈与时序联调，6 秒定时检查，无模式更改、恢复、取景或动作")
    boot=commands.add_parser("prepare",help="终端准备，按需认证和恢复已确认缺失的机载服务",allow_abbrev=False)
    boot.add_argument("--login",action="store_true",help="允许本机 OpenSSH 在必要时提示认证")
    listener=commands.add_parser("listen",help="无写端的真机宿主，六秒核对反馈和本机 TensorRT",allow_abbrev=False)
    listener.add_argument("--login",action="store_true",help="允许前台 SSH 登录")
    r2=listener.add_mutually_exclusive_group()
    r2.add_argument("--r2",action="store_true",help="同时执行吊架依赖只读预检和 R2 首拍诊断，不重启、不接管")
    r2.add_argument("--stream",action="store_true",help="连续看 S0 提案和位置保持所需的反馈，不发令、不提交历史")
    view=commands.add_parser("view",help="现场单帧、A4 GPU3 和原地几何预演，无运动写端",allow_abbrev=False)
    view.add_argument("--login",action="store_true",help="允许前台 SSH 登录")
    view.add_argument("--prepare",action="store_true",help="取景前按需准备网络、双手、相机与 VIO，手服务重启需现场确认")
    live=commands.add_parser("live",help="独立 3.0 吊架站姿接管，提示后单按 S 确认现场条件并接管",allow_abbrev=False)
    live.add_argument("--login",action="store_true",help="允许前台 SSH 登录")
    verification=live.add_mutually_exclusive_group()
    verification.add_argument("--until-prompt",action="store_true",
                      help="仅验证本体发布端匹配，禁用接管并在 S 提示后退出。仅使用现有连接，不维护服务")
    verification.add_argument("--verify-standby",action="store_true",
                      help="注册本体发布端，只观察完整待命窗口。S 禁用，不写运动或阻尼，不维护服务")
    live.add_argument("--hands-clear",action="store_true",help="本次已确认独立吊架全承重，双手上电空载，"
        "全范围净空、监护及急停到位，无其他控制器。允许按需重启手服务一次，S 前手指可能动作")
    scopes=live.add_mutually_exclusive_group(required=True)
    scopes.add_argument("--rig",action="store_true",help="吊架独立全承重，仅本体站姿接管和保持，无步行、取景和手指命令")
    args=parser.parse_args()
    try:
        if args.action in ("live","listen","view"):
            from hostcheck import check
            check()
            scope="rig" if args.action=="live" else args.action
            if getattr(args,"until_prompt",False) or getattr(args,"verify_standby",False):
                ensure(not args.login and not args.hands_clear,"prompt_requires_existing_session_only")
                scope="standby" if args.verify_standby else "prompt"
            if getattr(args,"r2",False):scope="r2"
            if getattr(args,"stream",False):scope="stream"
            if scope not in ("listen","r2","stream") or args.login:
                ensure(prepare.foreground(),"foreground_terminal_required")
            interpreter=site.ROOT/"data/validation/rsi-compact-20261224/env/bin/python"
            options=["--login"] if args.login else []
            if getattr(args,"hands_clear",False):options.append("--hands-clear")
            if getattr(args,"prepare",False):options.append("--prepare")
            script="view.py" if scope=="view" else "real.py"
            os.execve(interpreter,[str(interpreter),"-I","-B","-u",str(p.HERE/"host"/script),scope,*options],
                      dict(site.ENV,HOME=str(Path.home()),TERM=os.environ.get("TERM","dumb"),LC_ALL="C.UTF-8"))
        return run(args.action,getattr(args,"login",False))
    except (Exception,KeyboardInterrupt) as e:
        print("启动停止",site.reason(e),file=sys.stderr)
        return 2


if __name__=="__main__":
    raise SystemExit(main())
