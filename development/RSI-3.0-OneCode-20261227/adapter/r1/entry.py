"""RSI 3.0 grounded chair field entry. Explicit owner and approval boundaries."""
import argparse
from pathlib import Path
import os
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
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
    cli=argparse.ArgumentParser(prog="r1-chair.sh",allow_abbrev=False)
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--feet",action="store_true",help="双脚承重和独立防跌条件下的现场分段测试")
    mode.add_argument("--check",action="store_true",help="仅核对本机包及绑定，不访问设备")
    mode.add_argument("--posture",action="store_true",help="仅读 G1 本体和双手，显示入镜起姿，不接管、不取景")
    mode.add_argument("--sim",action="store_true",help="仅使用仿真组原入口新跑一轮，A4 GPU7，无 G1 连接")
    mode.add_argument("--sim-plan",action="store_true",help="核对仿真版本与初态，不派发")
    mode.add_argument("--verify-standby",action="store_true",help="本体短暂注册发布端。禁用动作键，自动退出")
    cli.add_argument("--package",type=Path,help="指定已交付的握椅 OneCode 包")
    cli.add_argument("--login",action="store_true")
    cli.add_argument("--spread-5",action="store_true",help="仅搭配 --feet。S 站稳后等 O 确认双臂各外展 5° 参考，停稳后再 V")
    args=cli.parse_args()
    ensure(not args.login or args.feet,"--login 只适用于现场前台")
    ensure(not args.spread_5 or args.feet,"--spread-5 仅限 --feet 现场前台")
    path=select(args.package,args.check)
    info,program,tools=load(path)
    print("握椅",path,program.version,info["r1_intake"],flush=True)
    if not args.check and not args.posture:
        ensure(info["r1_intake"]=="closed_simulation" and info["package_sha256"],
               "正式入口需要完整交付包，未连接设备。")
    if args.sim or args.sim_plan:
        import simulation
        return simulation.run(info,program,args.sim_plan)
    bundle=verify_local()
    if args.posture:
        from posture import passive
        return passive(bundle)
    if args.check:
        import json
        print(json.dumps(dict(package=info,local=field_host.verify(HERE/"r1-owner"),
                    robot_contacted=False,remote_contacted=False,physical_acceptance=None),
                    ensure_ascii=False,indent=2))
        return 0
    if args.feet:
        if args.spread_5:
            print("站姿准备已选择双侧外展。S 仅接管，站稳后单按 O 确认双臂各向外 5° 的参考。"
                  "外展前不取景，须现场确认两侧净空和线缆余量。实测停稳后才能进入 V。",flush=True)
        print("现场双脚承重、吊架防跌、无其他控制器，独立操作员与急停监护到位。"
              "清空身体、手臂、夹持和换站范围，保留吊架行程。",flush=True)
        print("D 撤去原厂支撑前必须独立承托全重，M 维护手服务时手指可能初始化。"
              "S 前须复核实际承重与就绪状态。S 接管，V 仅取一帧，A 抬手，P 原地收臂，W 换站，G 握椅。"
              "H 锁定任务继续保持，X 表示已重新承托并安全交还双手，随后阻尼退出。",flush=True)
    return field_host.run("onecode" if args.feet else "onecode-standby",login=args.login,
                          package=info,entry=Entry(bundle,info,program,tools,spread=args.spread_5))

if __name__=="__main__":
    try:
        raise SystemExit(main())
    except (Exception,KeyboardInterrupt) as exc:
        print("R1 入口停止",site.reason(exc),file=sys.stderr)
        raise SystemExit(3)

