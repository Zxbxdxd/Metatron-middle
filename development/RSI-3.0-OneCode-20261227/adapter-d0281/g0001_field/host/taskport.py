"""OneCode v2 port for g0001. A forward-only measured session; no replay or restore."""
from __future__ import annotations
import json
import math
import secrets
import sys
import os
from pathlib import Path
from threading import Lock
from jsonschema import Draft202012Validator

from policy import assets,ensure,site,clock,np,SIDES
from planning import acceptable,Measured,dump,digest
from preflight import TASK,PROGRAM
from delivery import SEALED,isolated
sys.path.insert(0,str(assets.PROJECT/"adapter"))
from chair_approach_grip.binding import check_program
from chair_approach_grip.guards import registered,supported,resistance,endpoint,state_ok
from rsi_code.contracts import clone
from rsi_code.runner import Runner
from rsi_code.executor import RpentExecutor
from rsi_code.experiment_access import guard_executor
from rsi_code.store import Store

def load():
    isolated()
    doc=json.loads((SEALED/"onecode.json").read_bytes())
    api=json.loads((SEALED/"tools.json").read_bytes())
    return check_program(doc,api,PROGRAM),api


def packet(robot,view,*,support=False,phase="free",verified=False):
    ensure(type(support) is bool and type(verified) is bool and phase in ("free","grip")
           and (not verified or phase=="grip" and support),"invalid_feedback_flags")
    state=robot.sense()
    state.update(stationary_ready=support,control_phase=phase,held=[])
    return json.loads(dump(dict(time_s=state["time_s"],robot=state,vision=view,
        task=dict(id=TASK,success=bool(verified)))))


class FieldPort:
    forward_only=True

    def __init__(self,out,service):
        self.out=out
        self.program,self._api=load()
        self.identity=clone(self.program.dependencies)
        self.validators={k:Draft202012Validator(v["parameters"]) for k,v in self._api.items()}
        self.session=secrets.token_hex(16)
        self._authority=(self.session,service.lease,PROGRAM,id(service))
        self.service=service
        self.scenario=dict(id=TASK,episode_id=self.session,split="field",simulation_only=False,
                           robot_output=service.motion)
        self.epoch=0
        self.lock=Lock()
        self.step="observe"
        self.plan=None
        self.success=False
        self.blocked=None
        self.dispatched=None
        self.ledger=[]
        self.stage=self.cell=None
        self._cache=dict(time_s=0.,robot=dict(control_phase="free",stationary_ready=False),
                         vision=dict(status="unobserved"),task=dict(id=TASK,success=False))
        self.origin=digest(self._cache)
        self.entry_supported=False

    def api(self):
        return clone(self._api)

    def observe(self):
        return clone(self._cache)

    def task_success(self):
        return self.success is True and self.blocked is None and self.step=="terminal"

    def snapshot(self):
        return dict(kind="live_boundary",restorable=False,episode=self.session,sequence=len(self.ledger),
             time_s=self._cache["time_s"],phase=self._cache["robot"]["control_phase"],
             action_epoch=self.epoch,locked=self.blocked)

    def quiesce(self):
        # OneCode finishing may not stop, release, roll back or replay a physical action.
        pass

    def stop(self,why,*,unknown=False):
        self.blocked=self.blocked or why
        self.plan=None
        self.success=False
        self.step="terminal"
        if unknown:
            return dict(status="unknown",completed=False,dispatch="unknown",physical_state_unknown=True,
                        reason=self.blocked,observation=self.observe())
        return dict(status="declined",completed=True,dispatch="none",reason=self.blocked,declined=True,
                    physical_state_changed=False,physics_advanced=False,observation=self.observe())

    def event(self,kind,**data):
        row=dict(event=kind,monotonic_ns=clock(),session=self.session,**data)
        with (self.out/"field.jsonl").open("ab") as stream:
            stream.write(dump(row)+b"\n")
            stream.flush()
            os.fsync(stream.fileno())

    def call(self,name,**arguments):
        if not self.lock.acquire(blocking=False):
            raise RuntimeError("concurrent_tool_call")
        try:
            if self.step=="terminal":
                return self.stop("terminal_session",unknown=self.dispatched=="unknown")
            args=clone(arguments)
            self.event("request",tool=name,arguments=args,stage=self.stage,cell=self.cell)
            try:
                ensure(self._authority==(self.session,self.service.lease,self.program.version,id(self.service))
                    and self.origin==digest(self._cache),"session_or_state_changed")
                ensure(name in self.validators and self.validators[name].is_valid(args),"tool_arguments")
                reply=self.invoke(name,args)
            except Exception as exc:
                reply=self.stop(site.reason(exc),unknown=self.dispatched=="unknown")
            self.ledger.append(dict(tool=name,arguments=args,reply=clone(reply)))
            self.event("result",**self.ledger[-1])
            return reply
        finally:
            self.lock.release()

    def response(self,state,*,changed=False,**kw):
        before=self._cache["time_s"]
        ensure(state["time_s"]>=before and (not changed or state["time_s"]>before),"feedback_clock")
        state_ok(state,self._cache,"move_bimanual" if changed else "observe",state["time_s"]>before)
        self._cache=clone(state)
        self.origin=digest(self._cache)
        return dict(status="completed",completed=True,physical_state_changed=changed,
                    physics_advanced=state["time_s"]>before,elapsed_s=state["time_s"]-before,
                    dispatch="complete" if changed else "none",observation=self.observe(),**kw)

    def invoke(self,name,args):
        if name=="observe":
            ensure(self.step=="observe" and args=={"mode":"capture"},"single_exposure_already_used")
            self.step="capturing"
            state=self.service.capture()
            self.entry_supported=supported(state["robot"])
            self.step="observed"
            return self.response(state)
        if name=="change_stance":
            # The unmodified OneCode chooses this branch. Never pretend the chair
            # is aligned and never reuse the initial frame for a fresh approach.
            return self.stop("change_stance_outside_aligned_scope")
        state=self._cache
        view=state["vision"]
        ensure(self.entry_supported and supported(state["robot"]),"support_or_settle_unconfirmed")
        ensure(registered(view) and view.get("field_extrinsics_qualified") is True,
               "unqualified_current_registration")
        if name=="preview_bimanual":
            ensure(self.step=="observed" and args["observation_id"]==view["frame_id"],"stale_view")
            self.step="planning"
            public,path,now=self.service.preview(view)
            ensure(public.get("preview") is True and public.get("observation_id")==view["frame_id"]
                and supported(now["robot"]) and digest(now["vision"])==digest(view),"state_changed_during_preview")
            if path is None or not acceptable(public["assessment"]):
                self.step="terminal"
                public.pop("plan_id",None)
                return self.response(now,**public)
            ensure(path["observation_id"]==view["frame_id"],"foreign_plan")
            binding=dict(program=PROGRAM,session=self.session,epoch=self.epoch,lease=self.service.lease,
                      frame=view["frame_id"],registration=digest(view),origin=digest(now),path=digest(path),
                      assessment=digest(public["assessment"]),expires_ns=clock()+5_000_000_000)
            key=digest(binding)
            self.plan=(key,binding,path,public)
            self.step="previewed"
            return self.response(now,**dict(public,plan_id=key))
        ensure(name=="move_bimanual" and self.step=="previewed" and self.plan and self.service.motion,
               "motion_not_admitted")
        key,binding,path,public=self.plan
        self.plan=None
        self.step="consumed"
        ensure(args==dict(plan_id=key) and key==digest(binding) and binding["path"]==digest(path)
           and binding["origin"]==self.origin and binding["epoch"]==self.epoch and
           binding["assessment"]==digest(public["assessment"]) and
           clock()<binding["expires_ns"],"expired_or_foreign_plan")
        request=dict(**binding,tool=name,arguments=args)
        self.event("confirm",request=request)
        confirmed=self.service.confirm(clone(request))
        ensure(confirmed==digest(request) and clock()<binding["expires_ns"] and
               self._authority==(self.session,self.service.lease,PROGRAM,id(self.service)) and
               self.service.current(clone(request),self.observe()),"confirmation_revoked")
        ensure(binding["path"]==digest(path) and binding["origin"]==digest(self._cache) and
               binding["assessment"]==digest(public["assessment"]) and clock()<binding["expires_ns"] and
               self._authority==(self.session,self.service.lease,PROGRAM,id(self.service)),"plan_changed_before_intent")
        self.event("intent",plan_id=key,authorization=confirmed)
        ensure(clock()<binding["expires_ns"],"authorization_expired")
        self.dispatched="unknown"
        self.epoch+=1
        result,after,verdict=self.service.execute(clone(request),path)
        endpoint(result)
        ensure(binding["path"]==digest(path) and binding["assessment"]==digest(result["assessment"]) and
               self._authority==(self.session,self.service.lease,PROGRAM,id(self.service)) and
               all((s["label"],s["sample_count"])==(t["label"],t["sample_count"])
               for s,t in zip(result["segments"],path["segments"],strict=True)),"execution_plan_mismatch")
        ensure(after["robot"]["control_phase"]=="grip" and after["vision"]["stale"] is True and
              supported(after["robot"]) and after["task"]["id"]==TASK,"unknown_terminal_state")
        self.success=(verdict.get("accepted") is True and verdict.get("plan_id")==key and
                      verdict.get("session")==self.session and verdict.get("independent") is True and
                      after["task"]["success"] is True and resistance(after["robot"]))
        after=clone(after)
        after["task"]["success"]=self.success
        value=self.response(after,changed=True,**result)
        self.dispatched="complete"
        self.step="terminal"
        return value

    def run(self):
        port=self
        loc={c['code']:(s['id'],c['id']) for s in self.program.document["stages"] for c in s["cells"]}
        class Located(RpentExecutor):
            def run(self,code,robo,observation,context):
                port.stage,port.cell=loc[code]
                return super().run(code,robo,observation,context)
        store=Store(self.out/"onecode")
        runner=Runner(self,guard_executor(Located(self.out/"cells")),store)
        try:
            result=runner.run(self.program,mode="frozen")
            cells=[row["result"] for row in store.events("cell_execution")]
            outcome=(cells[-1].get("context") or {}).get("outcome") if cells else None
            verified=(result["status"]=="passed" and self.task_success() and
                    outcome==dict(status="verified",phase="secure",reason="independent_grip_verified"))
            report=dict(status=result["status"],phase=self.step,blocked=self.blocked,
                        physical_success=verified and self.service.motion is True and
                                         getattr(self.service,"commissioned",False) is True,
                        program_verified=verified,exposures=runner.exposure_guard.captures,
                        outcome=outcome,
                        tools=[row["tool"] for row in self.ledger],dispatch=self.dispatched,
                        timed_accepted=None)
            self.event("finished",**report)
            return report
        finally:
            self.plan=None
            self.step="terminal"

