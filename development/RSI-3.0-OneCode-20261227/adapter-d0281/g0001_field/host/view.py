"""Foreground one-exposure, no-output test of the field service and frozen cell."""
import json
import os
from pathlib import Path
import secrets
import sys
import termios

sys.path.insert(0,str(Path(__file__).resolve().parent))
from policy import site,ensure,assets,clock,ROOT,SIDES
import preflight as p
from real import bridge,PENDING,prepare,local_wire
from capture import Capture
from planning import bindings,acceptable,dump
from taskport import FieldPort,packet
from vision import Once


class Survey:
    motion=False
    def __init__(self,fd,out,bundle,worker,report):
        self.fd,self.out,self.bundle,self.worker,self.report=fd,out,bundle,worker,report
        self.lease=secrets.token_hex(16)
        self.camera=Capture(out/"approach")
        self.robot=self.view=None

    def capture(self):
        ensure(prepare.foreground() and not self.camera.attempted,"shutter_unavailable")
        answer="VIEW-"+secrets.token_hex(2).upper()
        termios.tcflush(0,termios.TCIFLUSH)
        print("本轮仅单帧诊断。将采一对现场 RGB 和深度，发送至已绑定 A4 GPU3 做 SAM3 和 WAPR。")
        print("请保持当前站位，确认成像区无无关人员、无其他控制器。失败不重拍，不接管，不发运动。")
        start=clock()
        ok=input("同意本次取景和传输请输入 "+answer+" 取消请回车 ").strip()
        ensure(ok==answer and prepare.foreground() and clock()-start<60_000_000_000,"shutter_not_confirmed")
        self.report["mode"]=p.meta.query_mode(self.fd)
        ensure(self.report["mode"]["idle"] and self.report["mode"]["form"]=="0","not_in_debug_mode")
        ensure(site.field_read.wire()==self.report["wire"] and not PENDING.exists(),"network_or_custody_changed")
        pair=bridge(self.fd,self.out,"view",None,self.bundle,capture=self.camera)
        self.report["exposures"]=1
        self.robot,self.view=self.camera.process(self.bundle,pair,self.worker)
        # This device supplies neither trustworthy dual-foot force values nor
        # a field calibration certificate. It cannot receive motion authority.
        return packet(self.robot,self.view,support=False)


def run(login,maintenance=False):
    os.umask(0o077)
    ensure(prepare.foreground(),"foreground_terminal_required")
    checked=p.verify()
    bundle=assets.resolve()
    bindings()
    out=site.folder()
    print("g0001 单帧与原地预演，无写端",out,flush=True)
    survey=None
    report=dict(schema="g0001-field-view/1",scope="view",verified=checked,events=[],vision_gpu=3,
        exposures=0,motion_authorized=False,controller_started=False,physical_acceptance=None,
        support_qualified=None,field_extrinsics_qualified=None,started_ns=clock())
    rc=3
    try:
        with site.exclusive() as fd:
            ensure(not PENDING.exists() and not PENDING.is_symlink(),"unreconciled_controller")
            if maintenance:
                prepare.ensure_network(report["events"])
            report["wire"]=local_wire(report["events"])
            if login:
                prepare.ensure_login(True,report["events"],out)
            site.ssh_check()
            if maintenance:
                import console
                import dependencies
                first=p.collect(fd,out,report["wire"])
                site.save(out/"before.json",first)
                console.display(first)
                snap,_=dependencies.recover(first,fd,out,report)
                if snap is not first:
                    console.display(snap)
                ensure(snap["decision"]["dependencies_ok"],"dependencies_not_ready "+str(snap["decision"]["blockers"]))
            report["camera_info"]=p.optics(p.meta.camera())
            report["mode"]=p.meta.query_mode(fd)
            ensure(report["mode"]["idle"] and report["mode"]["form"]=="0","not_in_debug_mode")
            print("将检查并按需装入单次视觉模型。程序只在现场单独确认 VIEW 后订阅图像。")
            with Once(out) as worker:
                survey=Survey(fd,out,bundle,worker,report)
                port=FieldPort(out,survey)
                report["onecode"]=port.run()
            ensure(survey.view is not None,port.blocked or "view_not_received")
            view=survey.view
            report["view"]=view
            print("三项注册",view["registration_frames"],"站位信息",view.get("guidance"))
            ensure(view["registered"] is True and set(view["registration_frames"])=={"chair",*SIDES},
                   "registration_failed")
            # Explicit diagnostic requested by 'view', separate from the original
            # OneCode. It cannot produce an executable token or unlock motion.
            robot=survey.robot
            preview,_=robot.preview(view,out/"geometry-only",native_start=robot.walker.measured()[0])
            report["diagnostic"]=dict(preview,dispatchable=False)
            ensure("plan_id" not in preview and not port.task_success(),"diagnostic_authority")
            print("原地预演几何",preview["assessment"])
            print("原始 OneCode 结果",report["onecode"]["outcome"])
            ensure(acceptable(preview["assessment"]),"preview_infeasible")
            rc=0
    except (Exception,KeyboardInterrupt) as e:
        report["fault"]=site.reason(e)
        print("本次诊断已停止",report["fault"],file=sys.stderr)
    finally:
        if survey is not None and survey.camera.attempted:
            report["attempted"]=True
            if not report["exposures"]:
                report["exposures"]=None
        if (out/"owner.json").is_file():
            report["owner"]=json.loads((out/"owner.json").read_bytes())
        report["possible_service_finger_initialization"]="hands_requested" in report["events"]
        report.update(exit=rc,ended_ns=clock())
        site.save(out/"receipt.json",report)
        print("结果仅说明单帧与几何预演，无站立、接触或握稳结论。回执",out/"receipt.json")
    return rc


if __name__=="__main__":
    ensure(sys.argv[1:] in (["view"],["view","--login"],["view","--prepare"],
           ["view","--login","--prepare"]),"explicit_view_only")
    raise SystemExit(run("--login" in sys.argv[2:],"--prepare" in sys.argv[2:]))

