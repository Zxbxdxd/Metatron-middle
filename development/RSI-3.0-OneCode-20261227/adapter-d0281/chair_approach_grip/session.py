"""Forward-only offline session. No controller, reset, release or real approval path."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot
from threading import RLock
from time import monotonic_ns
from uuid import uuid4

from jsonschema import Draft202012Validator
from rsi_code.contracts import canonical, clone, digest
from bridge3.contracts import require
from bridge3.routes import number
from bridge3.session import classify, Readiness
from bridge3.ports import Divergence
from .binding import TASK, TOOLSET, MODEL, TOOLS
from .guards import (assessment_ok, endpoint, frame_key, registered, resistance, state_ok, supported)
from .ports import Fixture, MOTION, Recording, Request


@dataclass(frozen=True)
class Plan:
    sequence: int
    argument: str
    binding: str
    preview: str
    expires_ns: int


def refused(reason, state):
    return dict(status="declined", declined=True, completed=True, reason=reason,
                physical_state_changed=False, physics_advanced=False, dispatch="none",
                observation=clone(state))


class Session:
    forward_only = True

    def __init__(self, trial, port, *, confirm=None, now=monotonic_ns, ttl_ns=5_000_000_000):
        require(type(port) in (Recording, Fixture) and port.program == trial.program.version
                and not port.requests and not hasattr(port,"_bound"), "fresh_offline_port_required")
        require(trial.program.dependencies["task"] == TASK and trial.program.dependencies["model_sha256"] == MODEL
                and digest(trial.api) == trial.program.dependencies["tool_contract"] == TOOLSET,
                "task_binding_mismatch")
        require(type(ttl_ns) is int and ttl_ns > 0, "invalid_fixture_clock")
        self.port, self.program, self._api = port, trial.program, clone(trial.api)
        self.identity = clone(self.program.dependencies)
        self.session = uuid4().hex
        port._bound = self.session
        self.scenario = dict(id=TASK, episode_id=self.session, split="fixture",
                             simulation_only=True, robot_output=False)
        self._validators = {k:Draft202012Validator(t["parameters"]) for k,t in self._api.items()}
        self.ready = Readiness(lease=uuid4().hex)
        self._origin = (self.session, self.ready.lease, self.program.version, digest(self.identity), id(port))
        self._now, self._ttl, self._confirm = now, ttl_ns, confirm
        self._lock, self._busy = RLock(), False
        self._cache = dict(vision=dict(status="unobserved"), robot=dict(control_phase="free"),
                           task=dict(id=TASK, success=False), time_s=3.)
        self._observed = digest(self._cache)
        self.stage = self.cell = None
        self.journal, self.cache_reads, self.frames = [], [], []
        self.epoch = 0
        self.step, self.phase = "capture", "free"
        self.plan = self.stopped = None
        self.finished = self.secure = False
        self.uncertain = False

    def api(self):
        return clone(self._api)

    def observe(self):
        with self._lock:
            self.cache_reads.append(dict(after=len(self.journal), stage=self.stage, cell=self.cell,
                                         observation=digest(self._cache)))
            return clone(self._cache)

    def task_success(self):
        with self._lock:
            return self.secure and not self.uncertain and not self.stopped

    def snapshot(self):
        with self._lock:
            return dict(kind="live_boundary", restorable=False, sequence=len(self.journal),
                        time_s=self._cache["time_s"], source=self.port.source, episode=self.session,
                        action_epoch=self.epoch, phase=self.phase, locked=self.stopped)

    def quiesce(self):
        # A cache boundary has no physical action.
        pass

    def finish(self):
        with self._lock:
            self.finished, self.plan = True, None
            if self.step != "terminal":
                self._stop("host_finished")
            return self.custody()

    def custody(self):
        return dict(task_terminal=self.step == "terminal", phase=self.phase, independent_result=(
                        self._cache["task"]["success"] if self.phase == "grip" else None),
                    verified=self.task_success(), closed_to_calls=bool(self.finished or self.stopped
                        or self.step == "terminal"), locked=self.stopped, uncertain=self.uncertain,
                    original_owner_required=self.phase == "grip" or self.uncertain,
                    hold_ack=None, handback_ack=None, exit_ack=None, slip_observed=None,
                    release_requested=False, control_transfer_requested=False, native_writes=None,
                    device_commands=0, hardware_ready=False)

    def _stop(self, reason, unknown=False):
        self.plan = None
        self.stopped = self.stopped or reason
        if unknown:
            self.phase, self.uncertain, self.secure = None, True, False

    def _ready(self):
        return (not self.stopped and not self.finished and self.step != "terminal"
                and type(self.port) in (Recording, Fixture) and self.port._bound == self.session
                and self._origin == (self.session, self.ready.lease, self.program.version,
                                      digest(self.identity), id(self.port))
                and self.ready.exclusive is self.ready.synchronized is self.ready.fresh is True
                and self.ready.pending is False and self.scenario.get("simulation_only") is True
                and self.scenario.get("robot_output") is False and self.scenario["id"] == TASK
                and self.scenario["episode_id"] == self.session and self._observed == digest(self._cache))

    def _binding(self):
        return digest(dict(session=self.session, task=TASK, program=self.program.version,
                           identity=self.identity, readiness=asdict(self.ready), step=self.step,
                           phase=self.phase, epoch=self.epoch, frames=self.frames, state=self._cache))

    def _admit(self, tool, args, plan):
        require(tool in TOOLS and self._validators[tool].is_valid(args), "invalid_tool_or_arguments")
        canonical(args)
        require(self._ready() and self.phase == "free", "not_ready")
        state, view = self._cache, self._cache["vision"]
        if tool == "observe":
            require(self.step == "capture" and len(self.frames) == self.epoch <= 1, "capture_not_due")
            if self.epoch:
                require(view["stale"] is True and supported(state["robot"]), "landing_unconfirmed")
            return
        require(self.step in ("observed", "planned") and supported(state["robot"])
                and registered(view) and self.frames[-1] == view["frame_id"], "current_support_and_frame_required")
        if tool == "change_stance":
            dx, dy = args["xy_m"]
            require(self.step == "observed" and self.epoch == 0 and dx >= .02
                    and .05 <= hypot(dx, dy) <= .56 and abs(args["yaw_rad"]) <= .35,
                    "outside_single_stance")
        elif tool == "preview_bimanual":
            require(self.step == "observed" and args["observation_id"] == self.frames[-1], "preview_frame")
        else:
            require(self.step == "planned" and plan and plan.sequence == len(self.journal)
                    and plan.binding == self._binding() and args["plan_id"] == plan.argument
                    and self._now() < plan.expires_ns, "invalid_or_expired_plan")

    def _authorize(self, event, plan):
        now = self._now()
        deadline = min(now+self._ttl, plan.expires_ns) if plan else now+self._ttl
        scope = dict(session=self.session, task=TASK, tool=event["tool"], program=self.program.version,
                     tool_contract=TOOLSET, request=event["request_digest"], frame=self.frames[-1],
                     state=self._observed, action_epoch=self.epoch, phase=self.phase,
                     sequence=event["sequence"], binding=self._binding(), plan=asdict(plan) if plan else None,
                     issued_ns=now, expires_ns=deadline, simulation_only=True, robot_output=False)
        event["approval_scope"] = scope
        response = self._confirm(clone(scope)) if self._confirm is not None else None
        require(response == digest(scope), "confirmation_revoked" if self._confirm else "confirmation_missing")
        require(now <= self._now() < deadline and self._ready() and scope["binding"] == self._binding()
                and scope["sequence"] == len(self.journal)+1, "confirmation_stale")
        event["confirmed"] = True

    def _consume(self, tool, reply, seq):
        """Validate before publishing state. Preserve ordinary blocked observations for the cell."""
        observed = reply["observation"]
        robot, view = observed["robot"], observed["vision"]
        advanced = reply["physics_advanced"]
        state_ok(observed, self._cache, tool, advanced)
        require(advanced or tool == "preview_bimanual", "unconfirmed_clock")
        previous = self._cache["vision"]
        if tool == "observe":
            key, timing = view["frame_id"], view["frame_time_s"]
            require(number(timing) and self._cache["time_s"]-1e-8 <= timing <= observed["time_s"]
                    and reply["view"]["frame_id"] == key, "exposure_identity")
            duplicate = key in self.frames
            self.frames.append(key)
            self.step = "observed"
            if duplicate or not registered(view) or not supported(robot):
                self._stop("support_or_registration_unconfirmed")
        elif tool == "change_stance":
            require(reply.get("held") == [] and view["frame_id"] == previous["frame_id"], "unexpected_landing")
            self.epoch += 1
            self.step = "capture"
            if (reply["actual_xy_m"][0] < .02 or view["stale"] is not True
                    or reply.get("vision_stale") is not True or not supported(robot)):
                self._stop("landing_unconfirmed")
        elif tool == "preview_bimanual":
            require(reply.get("preview") is True and reply.get("observation_id") == self.frames[-1]
                    and frame_key(view) == frame_key(previous) and registered(view), "preview_not_bound")
            if not assessment_ok(reply["assessment"]) or not supported(robot):
                self._stop("preview_not_admissible")
            else:
                plan = reply.get("plan_id")
                require(type(plan) is str and 0 < len(plan) <= 120, "plan_missing")
                self.step = "planned"
        else:
            endpoint(reply)
            require(view["stale"] is True and view["frame_id"] == previous["frame_id"]
                    and supported(robot), "unconfirmed_terminal")
            self.phase, self.step = "grip", "terminal"
            self.epoch += 1
            self.secure = observed["task"]["success"] is True and resistance(robot)
            if not self.secure:
                self._stop("grip_unverified")
        self._cache = clone(observed)
        self._observed = digest(self._cache)
        if tool == "preview_bimanual" and not self.stopped:
            self.plan = Plan(seq, plan, self._binding(), digest(reply), self._now()+self._ttl)

    def _unknown(self, reason):
        self._stop(reason, unknown=True)
        return dict(status="unknown", completed=False, physical_state_unknown=True, dispatch="unknown",
                    error=reason, observation=clone(self._cache))

    def _receive(self, event, tool, raw, reply):
        event.update(raw=clone(raw), rpc_digest=digest(reply))
        kind, reason = classify(tool, reply)
        event.update(kind=kind, reason=reason)
        if kind in ("unknown", "protection", "obstructed"):
            event["dispatch"] = "partial" if kind == "obstructed" else "unknown"
            self._stop(reason, unknown=True)
            if reply.get("status") == "unknown" and reply.get("physical_state_unknown") is True:
                return reply
            return dict(reply, physical_lock=True, physical_state_unknown=True,
                        error=reason, completed=False)
        if kind == "declined":
            # Entered service and a bare refusal do not prove zero motion.
            require(tool not in MOTION and reply.get("dispatch") in ("none", None)
                    and reply["observation"] == self._cache, "unproven_refusal")
            self._stop(reason)
            return reply
        self._consume(tool, reply, event["sequence"])
        event["dispatch"] = "complete" if tool in MOTION else "none"
        return reply

    def call(self, name, **arguments):
        with self._lock:
            if self._busy:
                self._stop("reentrant_call")
                return refused("reentrant_call", self._cache)
            self._busy = True
            try:
                return self._call(name, arguments)
            finally:
                self._busy = False

    def _call(self, tool, args):
        event = dict(sequence=len(self.journal)+1, tool=tool, stage=self.stage, cell=self.cell,
                     t_ns=self._now(), called=False, scoped_service_entered=False, confirmed=False,
                     dispatch="none", capture="none", device_connected=False, physical_commands=0,
                     native_ack=None, kind="declined", phase_before=self.phase, epoch_before=self.epoch,
                     frame_before=self._cache["vision"].get("frame_id"), state_before=self._observed,
                     plan_before=asdict(self.plan) if self.plan else None)
        # Once a plan exists any attempt consumes it, even if validation or confirmation fails.
        plan, self.plan = self.plan, None
        try:
            event.update(request=clone(args), request_digest=digest(args),binding_before=self._binding())
            self._admit(tool, args, plan)
            request = Request.translate(tool, args, self._cache)
            event["service"] = request.service
            if tool in MOTION:
                self._authorize(event, plan)
            before = self._binding()
            require(self._ready() and before == event["binding_before"], "admission_changed")
            event["submission_ns"] = self._now()
            if tool in MOTION:
                require(event["approval_scope"]["issued_ns"] <= event["submission_ns"]
                        < event["approval_scope"]["expires_ns"], "confirmation_expired")
            event.update(called=True, scoped_service_entered=tool in MOTION,
                         capture=self.port.source if tool == "observe" else "none")
            raw, public = self.port.exchange(request)
            event.update(return_ns=self._now(), raw=clone(raw))
            require(self._ready() and before == self._binding(), "state_changed_during_service")
            reply = self._receive(event, tool, raw, public)
        except Divergence as difference:
            self._stop("archive_divergence")
            event.update(called=False,scoped_service_entered=False,kind="divergence",capture="none",
                         reason="archive_divergence",difference=clone(difference.details))
            self._record(event,refused("archive_divergence",self._cache))
            raise
        except BaseException as exc:
            reason = str(exc) if type(exc) is ValueError else type(exc).__name__
            event["reason"] = reason
            if event["called"]:
                event.update(kind="unknown",dispatch="unknown")
                reply = self._unknown(reason)
            else:
                if not self.finished and self.step != "terminal":
                    self._stop(reason)
                reply = refused(reason, self._cache)
            if not isinstance(exc, Exception):
                self._record(event, reply)
                raise
        return self._record(event, reply)

    def _record(self, event, reply):
        # These are remaining possible requests in this branch, not a resettable host budget.
        open_path = not self.stopped and not self.finished and self.step != "terminal"
        remaining = dict(observe=(2-len(self.frames)) if open_path and self.step!="planned" else 0,
                         change_stance=int(open_path and not self.epoch and self.step!="planned"),
                         preview_bimanual=int(open_path and self.step!="planned"),move_bimanual=int(open_path))
        event.update(end_ns=self._now(), reply=clone(reply), response_digest=digest(reply),
                     frame_after=self._cache["vision"].get("frame_id"), state_after=self._observed,
                     plan_after=asdict(self.plan) if self.plan else None, remaining=remaining,
                     locked=bool(self.stopped), phase=self.phase, epoch=self.epoch, stop_reason=self.stopped)
        self.journal.append(event)
        return clone(reply)
