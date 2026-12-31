"""One bound v2 package, a camera and an explicitly non-actuating geometry view."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import secrets
import subprocess
import sys
import termios

BASE = Path(__file__).resolve().parent
HOST = BASE.parent/"g0001_field/host"
sys.path.insert(0,str(HOST))

from policy import assets, clock, ensure, site
import preflight
from real import PENDING, prepare, local_wire, operator_session
from planning import bindings, digest, dump
from taskport import FieldPort, load, registered
from single_frame import SingleFrame, pair_once, READER
from geometry_preview import evaluate, placement
from vision import payload
from resident_vision import Once
from grip_report import write_report
from alignment_wait import pause, pending, last_arm
from hand_view import readiness, describe


def bind(info):
    """Deployment checks only. Never open a network connection, sensor or command endpoint."""
    ensure(info["preview_installed"] and not info["dispatchable"], "no_preview_binding_for_package")
    binary = READER
    ensure(binary.resolve()==binary and binary.is_file(), "survey_reader_missing")
    symbols = subprocess.check_output(["/usr/bin/nm","-D",binary],env=site.ENV,text=True)
    ensure(not any(k in symbols for k in ("DataWriter","dds_create_writer","dds_create_publisher",
                                          "dds_write","MotionSwitcher")), "unexpected_motion_writer")
    linked = subprocess.check_output(["/usr/bin/ldd",binary],env=site.ENV,text=True)
    ensure(not any(k in linked for k in ("not found","ROBO_sim_ws","live20")), "reader_library_mismatch")
    verified = preflight.verify()
    program, api = load()
    ensure(program.version==info["program_version"]==verified["program"] and
           info["package_sha256"]==verified["package_sha256"] and
           info["task_id"]==verified["task"] and info["tool_contract"]==verified["tool_contract"] and
           info["dependencies"]==program.dependencies and info["tool_count"]==len(api)==4 and
           info["terminal"]==dict(terminal_phase="grip",accepted_terminal="secure",auto_release=False),
           "installed_package_changed")
    bundle = assets.resolve()
    ops = bindings()
    from rpent.code_arm.runtime import CellRuntime
    from rsi_sim2real.alignment import register, wrist_surfaces
    from rsi_sim2real import gpu0_bridge
    from rsi_vision import insight9
    ensure(ops.scene.CAD.is_file() and len(wrist_surfaces(bundle[1]))>0 and
           insight9.PIN==verified["camera_profile"] and callable(CellRuntime) and callable(register)
           and callable(gpu0_bridge.receive), "preview_assets_unavailable")
    signatures,_ = payload()
    return bundle, dict(task=verified["task"], program=program.version, graph=verified["graph"],
        camera_profile=verified["camera_profile"], no_tx_reader=site.fingerprint(binary),
        vision_payload=signatures, model=verified["model"], native_policy_started=False,
        writer_symbols=False, action_scope="none", local_assets_loaded=True)


def ready(fd,out,record,login):
    ensure(not os.path.lexists(PENDING), "unreconciled_controller")
    wire = record["wire"] = local_wire(record["events"])
    if login:
        prepare.ensure_login(True,record["events"],out)
    site.ssh_check()
    first = preflight.collect(fd,out,wire)
    site.save(out/"before.json",first)
    state = first
    if not first["decision"]["dependencies_ok"]:
        import dependencies
        state,_ = dependencies.refresh_transient(first,fd,out,record)
    record["blockers"] = blockers = state["decision"]["blockers"]
    record["check"] = dict(mode=state["mode_detail"],pairing=state["pairing"],gpu=state.get("gpu"),
                           camera=state.get("optics"),diagnostics=state["decision"]["diagnostic"])
    ensure(not blockers and state["decision"]["dependencies_ok"] and state["pairing"]["full"] and
           state.get("optics") and set(state["onboard"]["bound"])=={"left","right"} and
           not any(v["samples"] for v in state["activity"].values()),"dependencies_not_ready "+str(blockers))
    print("G1 本体、双手、VIO、相机内参及 GPU3 就绪。尚未取景。",flush=True)


class Survey:
    motion = False
    commissioned = False

    def __init__(self,fd,out,bundle,worker,record):
        self.fd,self.out,self.bundle,self.worker,self.record = fd,out,bundle,worker,record
        self.lease = secrets.token_hex(16)
        self.camera = SingleFrame(out/"approach",record)
        self.robot = self.view = None

    def confirm(self):
        # RPent captures cell stdout. Keep the local operator dialogue outside
        # the cell and bind this one-use permission to this foreground session.
        ensure(not self.camera.attempted and prepare.foreground(), "shutter_unavailable")
        ensure(preflight.meta.query_mode(self.fd)==dict(name="",form="0",idle=True) and
               site.field_read.wire()==self.record["wire"] and not os.path.lexists(PENDING),
               "mode_or_ownership_changed")
        ensure(prepare.foreground(), "terminal_lost")
        termios.tcflush(0,termios.TCIFLUSH)
        print("吊架独立承托，姿态静止，椅背可见，成像区无无关人员。仅做无接触的静态几何预演。")
        if self.record.get("resume"):
            print("对齐阶段。确认抬手完成，双手静止、与椅背同时入镜，现场控制端均已退出。")
        else:
            print("初始观测可只看椅背，手未入镜时保存等待记录。")
        print("只采一对 RGB-D，发送至 A4 GPU3 识别并在本地留存。不接管、不移动、不重拍。")
        when = clock()
        response = input("按 V 并回车确认本次取景与传输，其他输入取消  ").strip().upper()
        ensure(response=="V" and prepare.foreground() and clock()-when<60_000_000_000,
               "exposure_not_confirmed")
        ensure(not os.path.lexists(PENDING) and site.field_read.wire()==self.record["wire"] and
               preflight.meta.query_mode(self.fd)==dict(name="",form="0",idle=True),
               "mode_or_ownership_changed")
        self.record["consent_ns"] = clock()
        self.consent=(self.lease,os.getpgrp(),self.record["consent_ns"])

    def capture(self):
        token,self.consent=self.consent,None
        ensure(not self.camera.attempted and os.isatty(0) and os.isatty(1) and
               token==(self.lease,os.tcgetpgrp(0),self.record["consent_ns"]) and
               os.tcgetpgrp(0)==os.getpgrp() and 0<=clock()-token[2]<60_000_000_000 and
               not os.path.lexists(PENDING),"shutter_unavailable")
        pair = pair_once(self.fd,self.out,self.camera,self.bundle)
        reader = json.loads((self.out/"reader.json").read_bytes())
        ensure(reader==dict(schema="rsi3-shutter/1",reason="exposure_paired_no_authority",
                            paired=True,writer_created=False),"missing_reader_proof")
        self.record["reader_verified"] = True
        return self.measure(pair)

    def measure(self,pair):
        self.robot,self.view = self.camera.process(self.bundle,pair,self.worker)
        self.record["vision"] = self.view
        print("同帧注册",sorted(self.view["registration_frames"]),"帧",self.view["frame_id"][:12])
        sample = pair[0]
        state = json.loads(dump(self.robot.sense()))
        still = dict(profile="g1-measured-stillness/1", body_seq=sample["seq"],
                     feedback_ns=sample["mapped"], peak_joint_speed_rad_s=max(map(abs,state["dq_rad_s"])),
                     angular_speed_rad_s=math.hypot(*sample["imu"][4:]),
                     planar_speed_m_s=math.hypot(*sample["velocity"][:2]),
                     base_zz=state["base_T"][2][2], paired=True)
        # This is the physical port's kinematic readiness bit. Never claim a
        # load measurement or turn the observation into permission to move.
        still["ready"] = (self.record["synchronization"]["quiet_interval"] and
                          len(state["dq_rad_s"])==29 and still["peak_joint_speed_rad_s"]<=.20
                          and still["base_zz"]>math.cos(math.radians(20))
                          and still["angular_speed_rad_s"]<.4 and still["planar_speed_m_s"]<.15)
        self.record["stationarity"]=still
        state.update(stationary_ready=still["ready"], control_phase="free", held=[])
        if registered(self.view):
            place = self.record["geometry"]["placement"] = placement(self.view)
            print("法向距离 %.3f m，建议 %.3f m，横偏 %+.3f m，偏航 %+.3f rad"
                  %(place["distance_m"],place["target_m"],place["side_m"],place["yaw_rad"]))
        return dict(time_s=state["time_s"],robot=state,vision=self.view,
                    task=dict(id=preflight.TASK,success=False))


class PreviewPort(FieldPort):
    """OneCode chooses the branch. No motion service or persistent handoff token exists here."""
    def invoke(self,name,args):
        ensure(self.service.motion is False and self.service.commissioned is False,
               "survey_cannot_use_motion_service")
        if name=="observe":
            return super().invoke(name,args)
        record = self.service.record
        if name=="change_stance":
            ensure(self.step=="observed","invalid_stance_request")
            record["geometry"].update(status="not_aligned",requested_stance=args)
            return self.stop("change_stance_outside_aligned_preview")
        if name=="preview_bimanual":
            state = self.observe()
            view = state["vision"]
            ensure(self.step=="observed" and self.entry_supported and
                   record["stationarity"]["ready"] and registered(view) and
                   view==self.service.view and args==dict(observation_id=view["frame_id"]),
                   "invalid_preview_request")
            self.step="planning"
            public,path_hash=evaluate(self.service.robot,view,self.out,record)
            if path_hash is None:
                self.step="terminal"
                return self.response(state,**public)
            binding=dict(scope="preview_only",program=self.program.version,session=self.session,
                         lease=self.service.lease,epoch=self.epoch,frame=view["frame_id"],
                         state=self.origin,assessment=digest(public["assessment"]),path=path_hash,
                         expires_ns=clock()+5_000_000_000)
            self.plan=binding
            self.step="previewed"
            return self.response(state,**public,plan_id="preview-"+digest(binding))
        ensure(name=="move_bimanual" and self.step=="previewed" and self.plan,"missing_preview")
        binding,self.plan=self.plan,None
        ensure(args==dict(plan_id="preview-"+digest(binding)) and binding["state"]==self.origin and
               binding["lease"]==self.service.lease and binding["session"]==self.session and
               binding["frame"]==self._cache["vision"]["frame_id"] and
               binding["epoch"]==self.epoch and clock()<binding["expires_ns"],"invalid_preview_token")
        record["geometry"]["move_request_checked"]=True
        return self.stop("preview_only_no_dispatch")


def attempt(info,login,resume):
    ensure(prepare.foreground() and not os.getenv("SSH_CONNECTION") and not os.getenv("SSH_CLIENT"),
           "local_operator_terminal_required")
    out = site.folder()
    print("握椅 · 单帧与双手几何预演",out,flush=True)
    record = dict(schema="rsi3-aligned-preview/1", started_ns=clock(), package=info,
        scope="aligned_geometry_only", mode_changes=0, restarts=0, sensor="Insight9", vision_gpu=3,
        events=[], exposures=0, capture_attempts=0, motion_authorized=False, robot_output=False, resume=resume,
        physical_acceptance=None, support_qualified=None, field_extrinsics_qualified=None,
        geometry=dict(status="not_started",dispatchable=False), dispatch="none", timed_accepted=None)
    rc = 3
    try:
        bundle,record["binding"] = bind(info)
        with operator_session(record) as fd:
            if resume:
                prior=pending(out.parent,resume,info["program_version"])
            from resident_services import inputs
            with inputs(preflight,record,vision=True,release_vio=True):
                ready(fd,out,record,login)
            if resume:
                status=record["projected_view"]=readiness(bundle,prior,last_arm(out))
                describe(status)
                if not status["ready"]:
                    issue="hands_outside_view" if status["missing"] else "posture_not_changed"
                    record["geometry"].update(status="waiting_for_hands",issues=[issue])
                    print("无动作预演保留等待记录。要由 Metatron 抬手请使用 live --rig，现场分段确认。")
                    rc=4
                    return rc,resume
            print("正在连接 A4 GPU3 视觉服务。确认 V 之前不会采集图像。",flush=True)
            with Once(out) as worker:
                survey = Survey(fd,out,bundle,worker,record)
                port = PreviewPort(out,survey)
                ensure(port.program.version==info["program_version"] and not survey.motion,
                       "runner_binding_changed")
                survey.confirm()
                report = record["onecode"] = port.run()
                report["capture_requests"]=report.pop("exposures")
                if survey.view is None:
                    raise ValueError(port.blocked or "view_not_received")
            ensure(survey.robot is not None and survey.view is not None, port.blocked or "view_not_received")
            ensure(report["tools"][:1]==["observe"] and report["capture_requests"]==1 and
                   record["exposures"]==1 and record["reader_verified"] and not report["physical_success"]
                   and not report["program_verified"] and report["dispatch"] is None,
                   "unexpected_dispatch_or_exposure")
            outcome=report.get("outcome") or {}
            if record.get("chair_point"):
                print("椅背上缘中心",record["chair_point"])
            print("同帧注册",sorted(survey.view.get("registration_frames",{})))
            if "placement" in record["geometry"]:
                print("站位",record["geometry"]["placement"])
            if "assessment" in record["geometry"]:
                print("双手评估",record["geometry"]["assessment"])
            print("原包调用"," → ".join(report["tools"]),flush=True)
            print("原包停止原因",report["blocked"] or outcome.get("reason"),flush=True)
            geometry=record["geometry"]
            missing=sorted({"left","right"}-set(survey.view.get("registration_frames",{})))
            if "edge_uv" in record.get("rim",{}):
                print("可见椅背上沿参考像素",record["rim"]["edge_uv"],"仅用于定位显示")
                if record["rim"].get("refinement"):
                    print("上沿 CAD 拟合像素",record["rim"]["refinement"]["pixel_uv"])
            if (geometry["status"]=="not_started" and missing and "edge_uv" in record.get("rim",{})
                    and report["tools"]==["observe"] and not report["blocked"]):
                record["pending"]=pause(out,info["program_version"],survey.view["frame_id"],missing,
                                        survey.robot.sense()["q_rad"][15:])
                geometry.update(status="waiting_for_hands",issues=["awaiting_hand_view_"+s for s in missing])
                print("椅背可见，等待双手与椅背同帧。当前缺少",missing)
                rc=4
            elif geometry["status"]=="not_started":
                geometry.update(status="blocked",issues=[report["blocked"] or outcome.get("reason")
                                  or "no_preview_requested"])
            elif geometry["status"]=="planning":
                geometry.update(status="blocked",issues=[report["blocked"] or "incomplete_preview"])
            elif geometry["status"]=="feasible":
                ensure(report["tools"]==["observe","preview_bimanual","move_bimanual"] and
                       report["blocked"]=="preview_only_no_dispatch" and geometry.get("move_request_checked")
                       and port.ledger[-1]["reply"]["dispatch"]=="none" and port.plan is None,
                       "unconfirmed_preview_boundary")
                print("预演完成。已核对 move_bimanual 请求，计划已作废，派发 0 次。",flush=True)
                rc = 0
    except (Exception,KeyboardInterrupt) as exc:
        record["fault"] = site.reason(exc)
        if record["geometry"]["status"] in ("planning","not_started"):
            record["geometry"].update(status="blocked",issues=[record["fault"]])
        print("握椅预演停止",record["fault"],file=sys.stderr)
    finally:
        record.update(ended_ns=clock(),exit=rc)
        for key,name in (("reader","reader.json"),("camera","approach/camera.json"),
                         ("preview","geometry-only/preview.json")):
            path=out/name
            if path.is_file():
                try:
                    record[key]=json.loads(path.read_bytes())
                except (ValueError,OSError):
                    record.setdefault("incomplete_files",[]).append(name)
        if record.get("clock_issue"):
            print("相机时间诊断",record["clock_issue"],file=sys.stderr)
        if record.get("reader",{}).get("paired") is False:
            print("原生接收",record["reader"]["reason"],file=sys.stderr)
        result=json.loads(dump(record))
        site.save(out/"receipt.json",result)
        print("回执",out/"receipt.json",flush=True)
        try:
            write_report(out,result)
            print("可视化",out/"preview.html",flush=True)
        except Exception as exc:
            print("未生成预演页",site.reason(exc),file=sys.stderr)
        print("结果仅适用于本次单帧几何。无站立、握持、步行、手指或阻尼指令。")
    return rc,out.name


def run(info,login,resume=None):
    code,waiting=attempt(info,login,resume)
    while code==4:
        print("已暂停，单帧会话、相机和操作锁均已释放。常驻服务按空闲期限退出。稍后可用 --resume "+waiting+" 继续。")
        if not prepare.foreground():break
        termios.tcflush(0,termios.TCIFLUSH)
        try:
            key=input("无动作模式。现场已改变姿态并交还控制时按 A 回车复查。直接回车退出并保留记录  ")
        except (EOFError,KeyboardInterrupt):
            break
        if key.strip().upper()!="A":break
        code,waiting=attempt(info,login,waiting)
    return code

