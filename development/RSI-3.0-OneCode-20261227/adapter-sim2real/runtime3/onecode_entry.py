"""One operator session from native S0 handoff to the first OneCode shutter.

The only task data sent to the native host is an approved pair of marker
positions at startup. A camera timestamp message has no motion authority.
"""
from __future__ import annotations

import contextlib
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import time

import numpy as np
from station import HERE, PENDING, site, ensure, prepare
from aligned import Survey, PreviewPort, bind, Once, write_report
from hand_view import project
from planning import bindings, DEPLOY, dump
from real import FRAME

def initial_profile(bundle):
    """Use only the release's initial arm geometry. Never send its angles or a replay."""
    cfg=bindings().cfg
    model=bundle[1]
    declared=cfg["initial_body_joint_positions_rad"]
    joints=model.actuator_trnid[15:29,0]
    names=[model.joint(int(i)).name.removeprefix("robot_1/") for i in joints]
    ensure(len(set(names))==14 and all(n.startswith("left_") for n in names[:7]) and
           all(n.startswith("right_") for n in names[7:]),"initial_arm_order")
    arm=np.asarray([declared[n] for n in names])
    limits=model.jnt_range[joints]
    ensure(np.isfinite(arm).all() and (arm>=limits[:,0]).all() and (arm<=limits[:,1]).all(),
           "initial_arm_geometry")
    view=project(bundle,arm)
    ensure(all(view[s]["common_slots"] for s in ("left","right")),"initial_marker_out_of_view")
    endpoint=[v for s in ("left","right") for v in view[s]["marker_xyz_m"]]
    return dict(schema="rsi3-entry-reference/1",geometry=site.fingerprint(DEPLOY/"config/geometry.json"),
                coordinates="torso_local_metatron_hand_markers_m",reference=endpoint,
                profile_steps=150,projection=view,source="initial_body_joint_positions_rad_to_fk",
                hand_position_only=True,gripper_commands=False,walk=False,contact=False,
                operator_controls=["S","A","V","H","X"])


@contextlib.contextmanager
def models(out):
    # If the operator cancels before V there is intentionally no inference.
    manager=Once(out)
    worker=manager.__enter__()
    try:
        yield worker
    finally:
        manager.__exit__(None if manager.received else RuntimeError,None,None)


class HeldObservation(Survey):
    """The C++ owner reads keys and selects the observation epoch while it maintains posture."""
    def attach(self,peer,owner):
        self.peer,self.owner=peer,owner

    def capture(self):
        ensure(not self.camera.attempted and self.owner.poll() is None and
               self.worker.proc.poll() is None and self.peer.fileno()>=0 and
               os.isatty(0) and os.tcgetpgrp(0)==os.getpgrp() and
               not PENDING.is_symlink() and PENDING.read_text()==str(self.out)+"\n",
               "owner_not_active")
        ensure(len(self.peer.recv(FRAME+1,socket.MSG_PEEK))==FRAME,"missing_native_V")
        pair=self.camera.once(self.bundle,self.peer)
        ensure(self.owner.poll() is None,"operator_exit_before_measurement")
        self.record["reader_verified"]=True
        return self.measure(pair)


class Entry:
    def __init__(self,package):
        self.package=package
        self.bundle,self.binding=bind(package)
        self.profile=initial_profile(self.bundle)
        self.completed=False
        self.worker=None

    def prepare(self,stack,fd,out,record,standby):
        self.fd,self.out,self.record,self.standby=fd,out,record,standby
        record.update(initial_reference=self.profile,tool_binding=self.binding,task_dispatch="none",
                      task_acceptance=None,calibration_qualified=False,
                      task_scope="standby" if standby else "non_contact_entry_and_preview")
        site.save(out/"view-reference.json",self.profile)
        if standby:return
        print("已加载原版 OneCode，正在准备 A4 GPU3。未发动作、未取景。",flush=True)
        self.worker=stack.enter_context(models(out))
        self.preview=dict(schema="rsi3-live-view/1",scope="geometry_only_with_body_owner",
                          package=self.package,started_ns=time.monotonic_ns(),capture_attempts=0,
                          exposures=0,geometry=dict(status="not_started",dispatchable=False),
                          dispatch="none",physical_acceptance=None,vision_gpu=3,events=[])
        self.survey=HeldObservation(fd,out,self.bundle,self.worker,self.preview)
        self.port=PreviewPort(out,self.survey)
        ensure(self.port.program.version==self.package["program_version"] and
               not self.survey.motion,"onecode_version_at_entry")
        print("任务待命。原生接管后按提示执行入镜准备，取景前请确认周围没有无关人员。",flush=True)

    def observe(self,peer,child):
        """One frozen program invocation. It has no compatibility shim for missing registrations."""
        self.survey.attach(peer,child)
        report=self.preview
        result=report["onecode"]=self.port.run()
        result["capture_requests"]=result.pop("exposures")
        ensure(result["capture_requests"]==1 and report["capture_attempts"]==report["exposures"]==1
               and report.get("reader_verified") and self.survey.view is not None,
               result.get("blocked") or "onecode_capture_failed")
        ensure(result["dispatch"] is None and not result["program_verified"] and
               not result["physical_success"] and not self.port.plan,"unexpected_task_dispatch")
        print("实际工具调用"," → ".join(result["tools"]),flush=True)
        print("同帧注册",sorted(self.survey.view.get("registration_frames",{})),flush=True)
        geom=report["geometry"]
        if "assessment" in geom:
            print("本次双手预演",geom["assessment"],flush=True)
        if geom["status"]=="feasible":
            ensure(result["tools"]==["observe","preview_bimanual","move_bimanual"] and
                   result["blocked"]=="preview_only_no_dispatch" and geom.get("move_request_checked") and
                   self.port.ledger[-1]["reply"]["dispatch"]=="none","plan_boundary_mismatch")
            print("五段预演已返回。握椅请求已核对并作废，未派发接触动作。",flush=True)
            self.completed=True
        else:
            why=result["blocked"] or (result.get("outcome") or {}).get("reason") or "no_preview"
            geom.setdefault("issues",[why])
            if geom["status"] in ("not_started","planning"):geom["status"]="blocked"
            print("OneCode 保留现场结果",why,"不会重新取景或派发其他动作。",flush=True)

    def _wait_for_V(self,peer,child):
        while child.poll() is None:
            if not select.select([peer],[],[],.2)[0]:continue
            if not peer.recv(1,socket.MSG_PEEK):return
            peer.settimeout(20)
            print("收到原生 V。开始 OneCode 单次观测，S0 持续保持。",flush=True)
            try:
                self.observe(peer,child)
            except Exception as exc:
                self.preview["fault"]=site.reason(exc)
                self.preview["geometry"].update(status="blocked",issues=[site.reason(exc)])
                print("观测或预演停止",site.reason(exc),flush=True)
            finally:
                self.preview.update(exit=0 if self.completed else 3,ended_ns=time.monotonic_ns())
                self.record["captures"]=self.preview["exposures"]
                self.record["capture_attempts"]=self.preview["capture_attempts"]
                self.record["preview_completed"]=self.completed
                self.record["preview_result"]="onecode-result.json"
                site.save(self.out/"onecode-result.json",json.loads(dump(self.preview)))
                write_report(self.out,self.preview)
                print("可视化",self.out/"preview.html",flush=True)
            return

    def serve(self,args,fds,env):
        parent,child_end=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        with parent,child_end:
            parent.sendall(struct.pack("<7d",self.profile["profile_steps"],*self.profile["reference"]))
            control=child_end.fileno()
            ensure(prepare.foreground() and (self.standby or self.worker.proc.poll() is None),"entry_not_ready")
            child=subprocess.Popen([*args,str(control)],pass_fds=(*fds,control),env=env)
            child_end.close()
            if self.standby:
                return child.wait(timeout=85)
            try:
                self._wait_for_V(parent,child)
            except (Exception,KeyboardInterrupt) as exc:
                self.record["view_error"]=site.reason(exc)
                print("任务侧停止",self.record["view_error"],flush=True)
            finally:
                # Do not terminate or replace the owner when inference, the
                # camera or an RPC returns. It independently handles H/X.
                if child.poll() is None:
                    print("仍由 S0 保持。确认吊架承托后按 X 阻尼退出。",flush=True)
                while child.poll() is None:
                    try:child.wait()
                    except KeyboardInterrupt:continue
            return child.returncode

    def audit(self,native):
        data=json.loads((self.out/"initialization.json").read_bytes())
        ensure(data["schema"]=="rsi3-initial-view/1" and data["marker_xyz"]==self.profile["reference"]
               and data["length"]==self.profile["profile_steps"] and
               0<=data["progress"]<=data["length"] and not native["finger_writes"],"entry_identity")
        a,v=data["key_A_ns"],data["key_V_ns"]
        if self.standby:
            ensure(not (a or v or data["progress"] or self.record["captures"] or
                        (self.out/"approach").exists()),"standby_must_not_dispatch")
        if a:
            ensure(0<native["key_S_ns"]<=native["first_return_ns"]<a<=native["end_ns"],
                   "missing_initial_authority")
        if data["progress"]:
            ensure(a>0 and a<data["first_return_ns"]<=native["last_return_ns"] and
                   1<data["first_commit"]<=native["accepted"]-data["progress"]+1,"initial_history_bounds")
        if data["progress"]==data["length"]:
            ensure(data["last_commit"]==data["first_commit"]+data["progress"]-1 and
                   data["last_commit"]<=native["accepted"] and
                   data["first_return_ns"]<data["last_return_ns"]<=native["last_return_ns"],"incomplete_entry")
        if v:
            ensure(data["progress"]==data["length"] and data["last_return_ns"]+360_000_000<=v<=native["end_ns"],
                   "unapproved_exposure")
        ensure(not self.record.get("capture_attempts") or v>0,"capture_before_permission")
        return data

