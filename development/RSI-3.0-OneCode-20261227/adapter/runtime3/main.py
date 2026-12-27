"""RSI 3 public entry. Task metadata cannot select a motion executable."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import sys
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))


def toolkit_identity():
    root=HERE.parents[3]
    manifest=(HERE/"toolkit.sha256").read_bytes()
    if hashlib.sha256(manifest).hexdigest()!="1abfb9cbf10cd767a635d3d030bd9f9c9fc6c6694b06b2dfde01a458fec2fa38":
        raise ValueError("toolkit_manifest_changed")
    for line in manifest.decode().splitlines():
        expected,name=line.split("  ",1)
        path=root/name
        if path.resolve()!=path or root not in path.parents or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
            raise ValueError("toolkit_changed "+name)
    return hashlib.sha256(manifest).hexdigest()


def main():
    os.umask(0o077)
    p=argparse.ArgumentParser(prog="onecode-live.sh",allow_abbrev=False)
    sub=p.add_subparsers(dest="action",required=True)
    services=sub.add_parser("services",help="查看、预热或停止本机只读反馈与 A4 GPU3 模型，无控制或取景",allow_abbrev=False)
    services.add_argument("operation",choices=("start","status","stop"))
    services.add_argument("--only",choices=("all","vision","feedback"),default="all")
    read=sub.add_parser("listen",help="原生 S0 无写端连续联调",allow_abbrev=False)
    read.add_argument("--login",action="store_true")
    sub.add_parser("standby",help="仅验证发布端匹配和五秒待命，S 禁用，无运动写入",allow_abbrev=False)
    stand=sub.add_parser("stand",help="独立吊架承重的原生站姿测试，前台 S 接管，X 阻尼退出",allow_abbrev=False)
    stand.add_argument("--rig",required=True,action="store_true",help="仅允许吊架全承重的现场站姿测试")
    stand.add_argument("--login",action="store_true")
    stand.add_argument("--hands-clear",action="store_true",help="本次允许必要时重新枚举手服务。确认吊架全承重、净空及独立监护，手指可能在 S 前初始化")
    for name,description in (("check","无设备收件和本机部署核对"),
                             ("preview","单次现场 RGB-D 和双手几何预演，无运动写端"),
                             ("prepare","仅站姿依赖准备，不运行任务"),
                             ("live","OneCode 吊架入口，S 接管、A 非接触初始化、V 观测及预演")):
        tool=sub.add_parser(name,help=description,allow_abbrev=False)
        tool.add_argument("--package",required=True,type=Path)
        if name in ("prepare","preview","live"):tool.add_argument("--login",action="store_true")
        if name=="live":
            tool.add_argument("--rig",required=True,action="store_true",help="只限独立吊架全承重，双手空载，抬臂空间净空")
            tool.add_argument("--verify-standby",action="store_true",help="只核对待命，S/A/V 均禁用，5 秒后退出")
        if name=="preview":
            tool.add_argument("--resume",metavar="RUN",help="双手抬起并停稳后，从等待记录重新观测")
    args=p.parse_args()
    if args.action=="services":
        toolkit_identity()
        from resident_services import command
        return command(args)
    package=None
    if hasattr(args,"package"):
        identity=toolkit_identity()
        from packages import inspect_package
        package=inspect_package(args.package)
        package["toolkit_sha256"]=identity
        if args.action=="preview":
            if not package["preview_installed"]:
                raise ValueError("此包尚未登记为本机预演版本，未访问设备。")
            from aligned import run as preview
            return preview(package,args.login,args.resume)
        if args.action=="live":
            if not package["preview_installed"]:
                raise ValueError("未绑定到初始化与双手预演，未连接设备。")
            if args.verify_standby and args.login:
                raise ValueError("待命核对仅使用已认证的连接。")
            from station import run
            from onecode_entry import Entry
            entry=Entry(package)
            if not args.verify_standby:
                print("本轮由 Metatron S0 接管并执行非接触初始化。独立吊架全承重，全身与双臂全范围净空，"
                      "双手空载，现场监护和独立急停就位。保持吊架，不走动、不接触椅背。")
                print("S 只接管，A 启动双手入镜动作，V 单次取景及预演。H 锁定保持，X 阻尼退出并撤去支撑。")
            return run("onecode-standby" if args.verify_standby else "onecode",
                       login=args.login,package=package,entry=entry)
        if args.action=="check" and package["preview_installed"]:
            from onecode_entry import Entry
            entry=Entry(package)
            package["local_binding"]=entry.binding
            package["initialization"]=entry.profile
        print(json.dumps(package,ensure_ascii=False,indent=2))
        if args.action=="check":return 0
    if args.action=="stand":
        print("原生 Metatron S0。确认独立吊架承托全重，关节活动范围净空，双手上电空载，"
              "无其他控制器，现场监护和独立急停到位。保持吊架，不操作椅子。",flush=True)
        if args.hands_clear:print("本轮允许按需重启手服务一次，S 前手指可能初始化。",flush=True)
    from station import run
    return run(args.action,login=getattr(args,"login",False),hands_clear=getattr(args,"hands_clear",False),
               package=package)


if __name__=="__main__":
    try:raise SystemExit(main())
    except (ValueError,OSError,RuntimeError,KeyError,TypeError) as exc:
        print("启动停止",str(exc)[:200],file=sys.stderr)
        raise SystemExit(2)
