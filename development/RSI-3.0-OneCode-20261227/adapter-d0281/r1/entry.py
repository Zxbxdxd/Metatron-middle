"""RSI 3.0 grounded chair field entry. Explicit owner and approval boundaries."""
import argparse
from pathlib import Path
import os
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
# Keep the receipt path independent of the camera, GPU, model loader and DDS.
if __name__=="__main__" and sys.argv[1:2]==["--report"]:
    import receipt_report
    try:raise SystemExit(receipt_report.main(sys.argv[2:]))
    except (OSError,ValueError,KeyError,IndexError,TypeError,receipt_report.struct.error) as exc:
        raise SystemExit("无法核对回执 "+str(exc))
from common import HERE,PROJECT,site,ensure
from binding import load,verify_local
import field_host
from session import Entry

def select(explicit,check):
    if explicit is not None:return explicit
    path=PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip"
    ensure(path.is_file() and site.fingerprint(path)=="b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6",
           "默认 g0010 交付包无法核对，未连接设备。")
    return path

def main():
    os.umask(0o077)
    cli=argparse.ArgumentParser(prog="r1-chair.sh",allow_abbrev=False,
        epilog="离线读取单轮用 ./r1-chair.sh --report [记录后缀] [--json]，批量汇总用 --report --recent 6")
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--feet",action="store_true",help="双脚承重和独立防跌条件下的现场分段测试")
    mode.add_argument("--check",action="store_true",help="仅核对本机包及绑定，不访问设备")
    mode.add_argument("--offline",action="store_true",help="只运行本机回执、计时、保护、参考和所选程序协议测试，零硬件连接")
    mode.add_argument("--diagnose",nargs="?",const="latest",metavar="RUN",help="对已结束的现场试次做本机几何复算，不接触设备，不执行参考")
    mode.add_argument("--prepare",action="store_true",help="现场依赖准备后退出。涉及支撑或手指的操作需现场确认，不接管、不取景")
    mode.add_argument("--posture",action="store_true",help="仅读 G1 本体和双手，显示入镜起姿，不接管、不取景")
    mode.add_argument("--sim",action="store_true",help="仅使用仿真组原入口新跑一轮，A4 GPU7，无 G1 连接")
    mode.add_argument("--sim-plan",action="store_true",help="核对仿真版本与初态，不派发")
    mode.add_argument("--verify-standby",action="store_true",help="本体短暂注册发布端。禁用动作键，自动退出")
    cli.add_argument("--package",type=Path,help="指定已交付的握椅 OneCode 包")
    cli.add_argument("--login",action="store_true")
    cli.add_argument("--spread-5",action="store_true",help="仅搭配 --feet。S 站稳后等 O 确认双臂各外展 5° 参考，停稳后再 V")
    cli.add_argument("--track-palms",action="store_true",help="试验选项。O、A 的末段使用有界的双手位置参考跟踪，仅搭配 --feet")
    scope=cli.add_mutually_exclusive_group()
    scope.add_argument("--to-view",action="store_true",help="仅测到抬手后的第二次 V。禁用 P、W、G，仍需重新承托后 X 退出")
    scope.add_argument("--full-grip",action="store_true",help="完整握椅，默认 S → V → A → V。仅加 --spread-5 时启用 O。G 后持续保持")
    cli.add_argument("--hands-clear",action="store_true",help="仅限 --feet。确认吊架独立承托、双手空载上电、全范围净空、监护及急停就位，授权 S 前检查并按需张手一次")
    args=cli.parse_args()
    ensure(not args.login or args.feet or args.prepare,"--login 只适用于现场前台")
    ensure(not args.spread_5 or args.feet,"--spread-5 仅限 --feet 现场前台")
    ensure(not args.track_palms or args.feet,"--track-palms 仅限 --feet 现场前台")
    ensure(not args.to_view or args.feet,"--to-view 仅限 --feet 现场前台")
    ensure(not args.full_grip or args.feet,"--full-grip 仅限 --feet 现场前台")
    if args.full_grip:
        args.track_palms=True
    ensure(not args.hands_clear or args.feet,"--hands-clear 仅限 --feet 现场前台")
    path=select(args.package,args.check)
    info,program,tools=load(path)
    fixed=bool(info.get("fixed_stance"))
    print("原地握椅" if fixed else "握椅",path,program.version,info["r1_intake"],flush=True)
    if fixed:
        ensure(not args.spread_5,"原地握椅包不支持 --spread-5")
        ensure(not (args.sim or args.sim_plan),"原地握椅包只由适配层现场入口启动，不派发仿真")
        if args.feet:
            ensure(args.full_grip or args.to_view,"原地握椅现场入口须 --full-grip 或 --to-view")
    if not args.check and not args.posture and not args.offline and args.diagnose is None:
        ensure(info["r1_intake"]=="closed_simulation" and info["package_sha256"],
               "正式入口需要完整交付包，未连接设备。")
    if args.sim or args.sim_plan:
        import simulation
        return simulation.run(info,program,args.sim_plan)
    bundle=verify_local()
    if args.diagnose is not None:
        import local_diagnosis
        return local_diagnosis.run(args.diagnose,bundle,info,program)
    if args.offline:
        import offline_suite
        return offline_suite.run(path.resolve(),info)
    if args.posture:
        from posture import passive
        return passive(bundle)
    if args.check:
        import json
        print(json.dumps(dict(package=info,local=field_host.verify(HERE/"r1-owner"),
                    robot_contacted=False,remote_contacted=False,physical_acceptance=None),
                    ensure_ascii=False,indent=2))
        return 0
    if args.prepare:
        print("仅准备 R1 现场依赖，完成即退出。D 会撤去原厂支撑，I 恢复相机数据服务，M 会触发手部重新枚举。"
              "仅在独立承托全重、双手上电空载、净空、监护和急停到位时确认。",flush=True)
    if args.feet:
        print("若保护或异常已停止控制，终端保留结果，单按 X 关闭。控制仍在运行时，X 仅在已承托及安全交还后使用。",flush=True)
        if args.full_grip:
            if fixed:
                print("原地握椅模式。S → V → A → V → G。V2 后原包直接预演原地握持，不换站、不推行；"
                      "左手接近时首路点先向外让位。G 会驱动双手接触椅背，末段保持，不自动松手。",flush=True)
            else:
                start="S → O → V → A → V" if args.spread_5 else "S → V → A → V"
                print(f"完整握椅模式。{start}。已对齐则预演 G，需换站时按提示确认 P 或直接 W，"
                      "停稳后第三次 V 再预演 G。G 会驱动双手接触椅背，末段保持，不推行、不自动松手。",flush=True)
        if args.to_view:
            print("本轮只测到抬手后第二帧。禁用收臂、换站和握椅。"
                  "按 S 后不发手指指令，身体可能突然运动。",flush=True)
        if args.hands_clear:
            print("本轮 --hands-clear 在 S 前连续检查双手。"+
                  ("单侧小指稳定轻弯时保留实测指形。" if args.full_grip or args.to_view else "")+
                  "其他需要复位的姿态可能自动张手。保持独立承托、双手上电空载、全活动范围净空、"
                  "监护和急停就位。X 取消。",flush=True)
        if args.track_palms:
            if args.full_grip or args.to_view:
                print("A 用观测后实测站姿和本帧净空预演。抬升初段可能略向两侧绕髋，确认两侧和线缆净空后按 A。",flush=True)
            print("末段双手位置跟踪已启用。A 预演保留额外净空，原地动作在线监测脚位、躯干及倾角。"
                  "手部参考有界，原始掌位和停稳要求不变。",flush=True)
        if args.spread_5:
            print("站姿准备已选择双侧外展。S 仅接管，站稳后单按 O 确认双臂各向外 5° 的参考。"
                  "外展前不取景，须现场确认两侧净空和线缆余量。实测停稳后才能进入 V。",flush=True)
        print("各动作确认窗口从对应提示起计 50 秒。按 S 前确认双脚承重、吊架防跌、无其他控制器，独立操作员与急停监护到位。"
              "清空身体、手臂、夹持和换站范围，保留吊架行程。",flush=True)
        print("D 撤去原厂支撑前必须独立承托全重，I 恢复相机数据服务，M 维护手服务时手指可能初始化。"
              "S 前须复核实际承重与就绪状态。S 接管，V 仅取一帧，A 抬手。"+
              ("" if args.to_view else ("G 原地握椅。" if fixed else "P 原地收臂，W 换站，G 握椅。"))+
              "H 锁定任务继续保持，X 表示已重新承托并安全交还双手，随后阻尼退出。",flush=True)
    return field_host.run("onecode" if args.feet or args.prepare else "onecode-standby",
                          login=args.login,prepare_only=args.prepare,hands_clear=args.hands_clear,
                          package=info,entry=Entry(bundle,info,program,tools,spread=args.spread_5,
                                                  track_palms=args.track_palms,to_view=args.to_view,hands_clear=args.hands_clear,
                                                  full_grip=args.full_grip))

if __name__=="__main__":
    try:
        raise SystemExit(main())
    except (Exception,KeyboardInterrupt) as exc:
        print("R1 入口停止",site.reason(exc),file=sys.stderr)
        raise SystemExit(3)

