"""OneCode v2 program calls the public r08 tools. A and G have distinct, one-shot capabilities."""
from common import *
from taskport import FieldPort
from jsonschema import Draft202012Validator
from threading import Lock
import secrets
from chair_approach_grip.guards import registered,endpoint

class Port(FieldPort):
    def __init__(self,out,service,program,api):
        self.out=out;self.program=program;self._api=clone(api)
        self.fixed_stance=bool(getattr(service,"fixed_stance",False))
        self.fixed_single_frame=bool(getattr(service,"fixed_single_frame",False))
        self.identity=clone(program.dependencies)
        self.validators={k:Draft202012Validator(v["parameters"]) for k,v in api.items()}
        self.session=secrets.token_hex(16)
        self.service=service
        self.authority=(self.session,service.lease,program.version,id(service))
        self.scenario=dict(id=TASK,episode_id=self.session,split="field",simulation_only=False,robot_output=True)
        self.epoch=self.attempts=0
        self.lock=Lock()
        self.step="initial_view"
        self.success=False
        self.blocked=self.dispatched=self.plan=self.stage=self.cell=None
        self.ledger=[]
        self._cache=dict(time_s=0.,robot=dict(control_phase="free",kinematic_ready=False),
                         vision=dict(status="unobserved"),task=dict(id=TASK,success=False))
        self.origin=digest(self._cache)

    def call(self,name,**args):
        ensure(self.lock.acquire(blocking=False),"parallel_tools")
        try:
            self.event("request",tool=name,arguments=args,stage=self.stage,cell=self.cell)
            if self.step=="terminal":return self.stop("terminal_session",unknown=self.service.issued)
            try:
                ensure(self.origin==digest(self._cache) and self.authority==
                     (self.session,self.service.lease,self.program.version,id(self.service)),"context_changed")
                ensure(name in self.validators and self.validators[name].is_valid(args),"invalid_tool_parameters")
                reply=self.invoke(name,clone(args))
            except Exception as exc:
                import traceback
                self.event("failure",tool=name,error=site.reason(exc),detail=traceback.format_exc(limit=5))
                reply=self.stop(site.reason(exc),unknown=self.service.issued)
            self.ledger.append(dict(tool=name,arguments=clone(args),reply=clone(reply)))
            self.event("result",**self.ledger[-1])
            return reply
        finally:
            self.lock.release()

    def response(self,state,changed=False,**extra):
        before=self._cache["time_s"]
        now=state["time_s"]
        ensure(now>=before and (not changed or now>before) and
            state["task"]==dict(id=TASK,success=False) and
            state["robot"]["control_phase"] in ("free","grip") and
            type(state["robot"]["kinematic_ready"]) is bool,"inconsistent_public_state")
        self._cache=clone(state);self.origin=digest(state)
        return dict(status="completed",completed=True,physical_state_changed=changed,
                    physics_advanced=now>before,elapsed_s=now-before,dispatch="complete" if changed else "none",
                    observation=self.observe(),**extra)

    def bind(self,plan,public,args):
        ensure(self.epoch==self.service.epoch and self.service.view==self._cache["vision"],"different_frame")
        plan.public=clone(public)
        plan.binding=digest(dict(origin=self.origin,public=public,request=args,epoch=self.epoch,
                                 session=self.session,program=self.program.version))
        key=self.service.offer(plan,dict(session=self.session,program=self.program.version,
                           origin=self.origin,epoch=self.epoch,frame=self.service.view["frame_id"],
                           assessment=plan.binding))
        self.plan=(plan,clone(args))
        return key

    def invoke(self,name,args):
        if getattr(self.service,"to_view",False) and self.epoch>=1 and self.step in ("aligned_or_walk","fixed_ready"):
            # The actual second observation is returned unchanged. No
            # downstream motion, planning or camera capability is created.
            return self.stop("operator_scope_ends_at_second_view")
        if name=="observe":
            ensure(args=={"mode":"capture"} and self.step in ("initial_view","after_raise","after_walk"),
                    "one_exposure_per_epoch")
            state=self.service.capture()
            ensure(not state["vision"]["stale"] and state["time_s"]>self._cache["time_s"],"fresh_frame_required")
            self.step="natural" if self.epoch==0 else ("fixed_ready" if self.fixed_stance else "aligned_or_walk")
            return self.response(state)
        state=self._cache
        v=state["vision"]
        locked_single=bool(self.fixed_single_frame and self.epoch==1 and
            self.service.frame==1 and getattr(self.service,"locked_target",None)==v["frame_id"] and
            getattr(self.service,"fixed_chair",None) is not None and (
                (name=="preview_bimanual" and self.step=="fixed_ready" and
                 args.get("observation_id")==v["frame_id"]) or
                (name=="move_bimanual" and self.step=="previewed" and self.plan and
                 self.plan[0].kind==GRIP)))
        ensure(state["robot"]["kinematic_ready"] and state["robot"]["control_phase"]=="free" and
               (v.get("stale") is False or locked_single) and self.service.view==v,
               "kinematic_stance_or_frame")
        if name=="preview_bimanual":
            ensure(args["observation_id"]==v["frame_id"] and self.plan is None,"preview_identity")
            if self.step=="natural":
                ensure(args.get("motion")=="view_ready" and self.attempts<3,"view_only")
                if self.fixed_stance:
                    ensure(set(args)=={"motion","observation_id","profile"},"fixed_view_arguments")
                self.attempts+=1
            else:
                if self.fixed_stance:
                    locked=bool(self.fixed_single_frame and self.epoch==1 and
                                getattr(self.service,"locked_target",None)==v["frame_id"] and
                                getattr(self.service,"fixed_chair",None) is not None)
                    ensure(self.step=="fixed_ready" and set(args)=={"observation_id","raise_outward_m"}
                           and type(args["raise_outward_m"]) in (int,float)
                           and 0.<=args["raise_outward_m"]<=.085 and
                           (locked or registered(v)),
                           "fixed_grip_preview_required")
                else:
                    ensure(self.step=="aligned_or_walk" and set(args)=={"observation_id"} and registered(v),
                           "current_triplet_required")
            pub,plan=self.service.preview(args,self.attempts)
            if plan is not None:
                ensure(acceptable(pub["assessment"]) and plan.kind==(RAISE if not self.epoch else GRIP),
                       "preview_gate")
                key=self.bind(plan,pub,args)
                self.step="previewed"
                pub=dict(pub,plan_id=key)
            return self.response(state,**pub)
        if name=="change_stance":
            ensure(self.step=="aligned_or_walk" and self.epoch==1 and not self.plan and registered(v),
                   "stance_once")
            ensure(args.get("entry") in ("compact","raised"),"entry_profile_required")
            entry=None
            if args["entry"]=="compact":
                public,plan=self.service.compact()
                self.bind(plan,public,args)
                self.plan=None
                self.event("offer",plan_id=plan.key,epoch=self.epoch,motion_kind=COMPACT)
                entry=self.service.dispatch(plan)
            public,plan=self.service.stance(args)
            public["entry"]=entry
            self.bind(plan,public,args)
        else:
            ensure(name=="move_bimanual" and self.step=="previewed" and self.plan and
                   args==dict(plan_id=self.plan[0].key),"plan_mismatch")
        plan,preview_args=self.plan
        self.plan=None
        ensure(plan.binding==digest(dict(origin=self.origin,public=plan.public,request=preview_args,epoch=self.epoch,
                             session=self.session,program=self.program.version)),"bound_intent_changed")
        self.step="consumed"
        self.event("offer",plan_id=plan.key,epoch=self.epoch,motion_kind=plan.kind)
        result,after=self.service.dispatch(plan)
        self.epoch+=1
        ensure(after["vision"]["stale"] is True and self.epoch==self.service.epoch,"not_invalidated")
        if plan.kind==GRIP:
            endpoint(result)
            ensure(after["robot"]["control_phase"]=="grip","missing_grip_feedback")
            self.dispatched="complete"
            self.step="terminal"
        else:
            if plan.kind==RAISE and self.fixed_single_frame and result.get("locked_target"):
                self.step="fixed_ready"
            else:
                self.step="after_raise" if plan.kind==RAISE else "after_walk"
        return self.response(after,changed=True,**result)

