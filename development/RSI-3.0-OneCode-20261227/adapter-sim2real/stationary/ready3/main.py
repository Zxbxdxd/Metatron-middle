"""Chair 3.0 on-site front end. No robot operation on import, help or offline verification."""
import argparse
import os
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import siteprobe


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser(prog="chair3.sh", description="3.0 独立原地站立与握椅现场准备",
                                     epilog="只检查或准备依赖。所有子命令均不启动本体与手指控制。手服务重启时手指可能动作。",
                                     allow_abbrev=False)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("check", help="仅本机离线核验，不访问硬件或网络")
    commands.add_parser("replay", help="本机复算已封存现场数据和模拟回执，仅 CPU，不接入设备")
    commands.add_parser("probe", help="单次只读检查，不恢复，不切换模式，不取景，不接管")
    prepare = commands.add_parser("prepare", help="现场前台准备，检查并按需恢复允许的缺失依赖", allow_abbrev=False)
    prepare.add_argument("--login", action="store_true", help="允许终端向 OpenSSH 认证")
    args = parser.parse_args()
    if args.action == "check":
        try:
            result=siteprobe.verify()
        except Exception as error:
            print("本机核验未通过",siteprobe.reason(error),file=sys.stderr)
            return 2
        print(siteprobe.diagnose.encode(result))
        print("离线文件核验通过，未接入硬件。3.0 现场控制器尚未绑定。",file=sys.stderr)
        return 0
    if args.action == "replay":
        os.execv("/bin/bash",["/bin/bash",str(siteprobe.STATION/"review.sh")])
    if args.action == "probe":
        return siteprobe.run_read_only()
    if args.action == "prepare":
        import prepare
        return prepare.run(args.login)
    raise ValueError("unknown action")


if __name__ == "__main__":
    raise SystemExit(main())
