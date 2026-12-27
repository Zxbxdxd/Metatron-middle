"""One short-lived resident vision lease per observation and one S0 instance per run."""
from common import *
from ready_service import Service,feedback,report
from port import Port
from resident_vision import Once
from reference import PROMPT_BYTES
import field_mount
import subprocess as sp
import contextlib
import select
import hashlib

def stop_worker(proc):
    if proc.poll() is None:
        try:proc.wait(timeout=2)
        except sp.TimeoutExpired:
            proc.terminate()
            try:proc.wait(timeout=3)
            except sp.TimeoutExpired:proc.kill();proc.wait()
    else:proc.wait()

class Entry:
    def __init__(self,bundle,package,program,tools,*,spread=False):
        self.spread=spread
        self.bundle=bundle
        self.package,self.program,self.tools=package,program,tools
        self.completed=False
        self.worker=None

    def prepare(self,stack,fd,out,record,standby):
        ensure(not (self.spread and standby),"spread_in_standby")
        record["spread_requested"]=self.spread
        self.out,self.record,self.standby=out,record,standby
        self.stack=stack
        self.record.update(controller_mode="R1-direct-pose",gait="FK11",support_input="kinematic-feedback/1",
            operator_scope="feet_bearing_fall_arrest",capture_attempts=0,task_acceptance=None,
            physical_acceptance=None,calibration_qualified=False,automatic_action_retries=0)
        if standby:return
        self.first=out/"frame-1"
        self.first.mkdir(mode=0o700)
        self.worker=Once(self.first)
        self.worker.__enter__()
        stack.callback(self.release)
        self.service=Service(out,self.bundle,record,self.package,self.worker)
        self.port=Port(out,self.service,self.program,self.tools)

    def release(self):
        if self.worker is not None and self.worker.proc is not None:
            self.worker.__exit__(RuntimeError,None,None)
            self.worker.proc=None

    def serve(self,args,fds,env):
        import prepare
        with contextlib.ExitStack() as life:
            def channel(kind=socket.SOCK_SEQPACKET):
                a,b=socket.socketpair(socket.AF_UNIX,kind)
                life.enter_context(a);life.enter_context(b)
                return a,b
            peer,events=channel()
            camera,sync=channel()
            cpu,inference=channel()
            ctrl,loader=channel(socket.SOCK_STREAM)
            if not self.standby:
                log=life.enter_context((self.out/"reference.log").open("xb"))
                actor=sp.Popen([sys.executable,"-IBu",HERE/"reference.py",str(cpu.fileno()),str(loader.fileno())],
                        pass_fds=(cpu.fileno(),loader.fileno()),stdin=sp.DEVNULL,stdout=log,stderr=log,
                        env=dict(site.ENV,CUDA_VISIBLE_DEVICES="",PYTHONNOUSERSITE="1"))
                life.callback(stop_worker,actor)
                cpu.close();loader.close()
                ctrl.settimeout(45)
                expected=field_mount.handshake(self.record["binding"]["field_hand_mount"])
                ensure(stream_recv(ctrl)==expected,"reference_not_ready_or_different_wrist_mount")
                ensure(self.worker.proc.poll() is None and actor.poll() is None,"session_not_ready")
            ensure(prepare.foreground(),"operator_terminal_required")
            extra=(events.fileno(),sync.fileno(),inference.fileno())
            if self.spread:
                ensure(args[1]=="--feet" and not self.standby,"spread_scope")
                args[1]="--feet-spread-5"
            child=sp.Popen([*args,*map(str,extra)],env=env,pass_fds=(*fds,*extra))
            for channel_end in (events,sync,inference):channel_end.close()
            if self.standby:return child.wait(timeout=85)
            try:
                self.service.attach(peer,camera,ctrl,child,actor)
                result=self.port.run()
                self.record["onecode"]=result
                self.completed=self.service.epoch>=2 and self.port.dispatched=="complete"
                site.save(self.out/"onecode-result.json",result)
                report("实际工具调用", " → ".join(result["tools"]))
                report("程序返回",result.get("blocked") or result.get("outcome") or result.get("status"))
                if self.completed:report("已收到五段握持回读。没有独立接触判定，不计为握稳验收通过。")
            except (Exception,KeyboardInterrupt) as exc:
                self.record["tool_error"]=site.reason(exc)
                report("任务已锁定",self.record["tool_error"])
            finally:
                self.service.active=False
                peer.close();camera.close()
                if child.poll() is None:
                    report("原生宿主继续保持。确认吊架已重新承托、双手安全交还后按 X 退出。")
                try:self.release()
                except Exception as exc:self.record["lease_error"]=site.reason(exc)
                while child.poll() is None:
                    try:child.wait()
                    except KeyboardInterrupt:continue
                ctrl.close()
            return child.returncode

    def audit(self,m):
        data=json.loads((self.out/"task.json").read_bytes())
        ensure(data["schema"]=="rsi3-r1-field/1" and data["physical_acceptance"] is None and
               m["mode"]=="R1-FK11" and data["finger_returns"]==m["finger_writes"] and
               data["finger_unknown"]==m["finger_unknown"],"r1_audit_identity")
        def log(name):
            blob=(self.out/name).read_bytes()
            ensure(len(blob)%HEAD.size==0,"torn_ledger")
            return list(HEAD.iter_unpack(blob))
        history=log("progress.bin");hands=log("hands.bin")
        n=data["counts"]
        permitted=data["motion_keys_ns"]
        shots=data["capture_keys_ns"]
        ensure(len(n)==len(permitted)==len(data["nonces"])==9 and data["spread_required"] is self.spread
               and data["spread_done"] is (n[SPREAD]==SPREAD_TICKS) and n[SPREAD]<=SPREAD_TICKS
               and (self.spread or not (permitted[SPREAD] or n[SPREAD])),"spread_scope_mismatch")
        if self.spread and any(shots):
            ensure(data["spread_done"] and 0<permitted[SPREAD]<shots[0] and
                   self.record.get("spread_result",{}).get("passed") is True,"unverified_preparation")
        ensure(len(history)==sum(n) and n[0]==0 and n[3]==sum(data["grip_phases"]) and
               sum(v>0 for v in shots)==self.record["capture_attempts"],"event_count")
        if self.standby:
            ensure(not any(shots+permitted+n) and not hands and not history,"standby_dispatch")
        steps=[0]*9
        ph=0;first=0;seq=0
        approved={}
        for kind in (SPREAD,RAISE,COMPACT,WALK,GRIP):
            if permitted[kind]:
                proof=json.loads((self.out/f"offer-{kind}.json").read_bytes())
                ensure(proof["kind"]==kind and proof["token"]==data["nonces"][kind] and
                   proof["controller_sha256"]==self.program.version and
                   0<m["key_S_ns"]<permitted[kind]<proof["deadline_ns"] and
                   n[kind]<=proof["count"],"operator_authorization")
                if kind==SPREAD:
                    ensure(proof["count"]==SPREAD_TICKS and proof["requested_deg"]==[5,-5] and
                           proof["frame"] is None and proof["epoch"]==0,"spread_approval")
                approved[kind]=proof
        for k,nonce,i,identity,observed,stamp in history:
            order=[0,SPREAD,RAISE,COMPACT,WALK,GRIP]
            if k==SPREAD and shots[0]:ensure(stamp<shots[0],"spread_after_view")
            ensure(k in approved and order.index(k)>=order.index(ph) and steps[k]==i and nonce==data["nonces"][k] and
                   permitted[k]<stamp<=m["last_return_ns"] and identity>seq and observed>=identity,
                   "invalid_task_history")
            ph=k;steps[k]+=1;seq=identity
        ensure(n==steps,"receipt_phase_counts")
        if not data["finger_unknown"]:
            ensure(len(hands)==2*m["finger_writes"] and data["finger_attempts"]==m["finger_writes"]
                   and m["finger_writes"]==2*n[3],"finger_ledger_incomplete")
            grip=[r for r in history if r[0]==GRIP]
            phases=[0]*5
            for j,(start,end) in enumerate(zip(hands[::2],hands[1::2])):
                ensure(start[:5]==end[:5] and start[5]==0 and 0<end[4]<=end[5] and
                  end[3]==j%2 and end[2]==j//2 and end[0]==grip[j//2][3] and
                  1<=end[1]<=5 and end[5]-grip[j//2][5]<2_500_000,"pair_not_returned")
                if j%2:phases[end[1]-1]+=1
            ensure(phases==data["grip_phases"],"finger_phases")
            if data["grip_committed"]:ensure(approved[GRIP]["lengths"]==phases,"planned_phase_counts")
        if data["angle_fault"]:report("角度保护分支",data["angle_fault"])
        self.record.update(reference_verified=not data["finger_unknown"],
                           hand_delivery_unknown=data["finger_unknown"],motion_counts=n)
        return data

