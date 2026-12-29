"""Forward-only, serialized admission and receipt journal for offline endpoints."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot
from threading import Lock
from time import monotonic_ns
from uuid import uuid4

from rsi_code.contracts import clone, digest
from rsi_code.execution_budget import ExposureGuard

from .contracts import CHAIR, CONFIRMED, MOVES, require
from .ports import Divergence, Memory, Recording, Request
from .routes import Chair, Oven, held_record, measured_hands, number, pair


class RouteExposureGuard(ExposureGuard):
    """Per Runner only. Preserve the shared admission checks and consumption count."""
    def __init__(self, session=None):
        super().__init__()
        self.session = session
        self.reservation = None

    def before(self, name, args, limit=None):
        target = super().before(name, args, limit)
        if self.session and name == "observe" and args.get("mode") == "capture":
            self.reservation = len(self.session.journal) + 1
        return target

    def after(self, name, response, target):
        if name == "observe" and self.reservation:
            events = self.session.journal
            if len(events) == self.reservation and events[-1]["tool"] == name:
                event = events[-1]
                if event["kind"] == "declined" and event["capture"] == "none":
                    # Release only this unused reservation, never clear earlier exposures.
                    self.captures -= 1
                    self.used = False
            self.reservation = None
        # r08 advances these actions in the same way as a move. An error,
        # decline, clock-only hold or a cache hit cannot create a fresh state.
        if name in MOVES:
            valid = (response.get("status") == "completed" and response.get("completed") is True
                     and response.get("physical_state_changed") is True
                     and response.get("physics_advanced") is True and not response.get("declined")
                     and not response.get("physical_state_unknown") and not response.get("stop_run"))
            name = "move_bimanual" if valid else "unchanged"
        return super().after(name, response, target)


@dataclass
class Readiness:
    """Synthetic native status inputs. No control-claim, device or reset API."""
    lease: str
    exclusive: bool = True
    synchronized: bool = True
    fresh: bool = True
    pending: bool = False


def frame_identity(view):
    # The worker updates measurement_age_s on cache reads. The actual pose,
    # instance, optical frame, invalidations and calibration must remain bound.
    registered = view.get("registered")
    if isinstance(registered, dict):
        registered = {obj: {k: v for k, v in item.items() if k != "measurement_age_s"}
                      for obj, item in registered.items()}
    keys = ("frame_id", "frame_time_s", "source", "calibration", "calibration_qualified",
            "registered_pose", "targets", "navigation_only", "invalidated", "edge_projection_m")
    return digest([registered, {k: view.get(k) for k in keys}])


def classify(tool, reply):
    """Classify using explicit fields, before updating any state or defaults."""
    obs = reply.get("observation", {})
    rows = [reply, obs, reply.get("outcome", {}), obs.get("outcome", {})]
    require(all(isinstance(x, dict) for x in rows), "malformed_receipt")
    for row in rows:
        for key in ("status", "code", "execution_status", "reason", "error"):
            code = row.get(key)
            if code in ("attitude_protection", "predicted_angle_protection", "control_stop",
                        "emergency_stop", "hardware_angle_protection", "simulation_angle_protection"):
                return "protection", code
            if code in ("timeout", "unknown", "disconnected", "execution_unknown", "transport_lost",
                        "physical_state_unknown"):
                return "unknown", code
        if any(row.get(k) for k in ("physical_state_unknown", "stop_run", "stopped_reason",
                                    "stop_reason", "physical_lock", "error")):
            return "unknown", row.get("error") or row.get("stop_reason") or "stop_or_unknown"

    status = reply.get("status")
    changed = reply.get("physical_state_changed")
    require(reply.get("completed") is True and status in ("completed", "declined"),
            "unconfirmed_call")
    require(type(changed) is bool, "physical_state_missing")
    require(type(reply.get("physics_advanced")) is bool, "missing_clock_status")
    for key in ("physical_state_changed", "physics_advanced", "dispatch", "execution_status",
                "completed", "declined", "obstruction", "tracking"):
        facts = [digest(x[key]) for x in rows if key in x]
        require(len(set(facts)) <= 1, "conflict_" + key)
    def fact(key, default=None):
        return next((x[key] for x in rows if key in x), default)

    dispatch = fact("dispatch")
    execution = fact("execution_status")
    track = fact("tracking", {})
    require(isinstance(track, dict), "malformed_tracking")
    require("stalled" not in track or type(track["stalled"]) is bool, "malformed_stall")
    obstruction = fact("obstruction") or track.get("obstruction")
    stalled = track.get("stalled") is True or bool(obstruction)
    if status == "declined":
        require(reply.get("declined") is True and reply.get("reason") and not changed
                and dispatch in (None, "none") and not stalled
                and execution in (None, "not_started", "not_applicable")
                and not any(row.get(k) for row in rows for k in ("plan_id", "assessment", "action_completed"))
                and all(row.get("recoverable") is not False
                        and row.get("code") not in ("completed", "verified", "execution_returned")
                        for row in rows),
                "ambiguous_decline")
        return "declined", reply["reason"]

    require(all(not row.get("declined") and row.get("code") != "declined" and row.get("status") != "declined"
                for row in rows), "conflicting_receipt")
    require(changed is (tool in MOVES), "unexpected_state_change")
    if changed:
        require(reply.get("physics_advanced") is True and dispatch not in ("none", "unknown"),
                "unconfirmed_motion")
        if execution == "obstructed" or stalled:
            require(execution == "obstructed" and track.get("stalled") is True
                    and dispatch in (None, "partial"),
                    "conflicting_obstruction")
            return "obstructed", (obstruction or {}).get("reason", "obstructed")
        require(execution in (None, "completed") and dispatch in (None, "complete"),
                "incomplete_motion")
        if tool == "change_stance":
            require(pair(reply.get("actual_xy_m")) and number(reply.get("actual_yaw_rad")),
                    "missing_measured_endpoint")
        return "executed", None
    require(execution in (None, "not_applicable", "completed") and not stalled and
            dispatch in (None, "none"), "unexpected_execution")
    if tool == "hold":
        require(reply.get("physics_advanced") is True, "hold_unconfirmed")
        return "held", None
    if tool == "generate_grasps" and reply.get("found") is False:
        return "empty", "no_candidates"
    if tool == "preview_bimanual" and reply["assessment"].get("feasible") is False:
        return "infeasible", "preview_infeasible"
    return ("captured" if tool == "observe" else "returned"), None


class Session:
    """One owner and one operation ledger for one program. No live port accepted.

    Confirmation is out of band: callback receives a copy of the exact scope
    and must return its digest. Default is denial. The test harness uses only
    synthetic confirmations, never real tokens or an archived permission.
    """
    forward_only = True

    def __init__(self, contract, port, *, confirm=None):
        require(type(port) in (Memory, Recording), "offline_only")
        self.contract, self.port, self.confirm = contract, port, confirm
        self.spec = spec = contract.spec
        if type(port) is Recording:
            require(port.spec == spec, "archive_route_mismatch")
        self.route = Chair() if spec.name == CHAIR else Oven()
        self.identity = clone(contract.program.dependencies)
        self.identity["tool_contract"] = digest(self.api())
        self.session = uuid4().hex
        self.scenario = dict(id=spec.task, episode_id=self.session, split=port.kind,
                             simulation_only=True, robot_output=False)
        self.version = getattr(port, "program_version", None) or contract.program.version
        self._lease = uuid4().hex
        self.ready = Readiness(self._lease)
        self._cache = port.initial()
        require(self._cache["task"]["id"] == spec.task and not self._cache["task"]["success"],
                "initial_task_mismatch")
        self._lock = Lock()
        self.epoch = 0
        self.frame = None
        self.frame_epoch = None
        self.frame_digest = None
        self.seen = set()
        self.plan = None
        self.capture_used = False
        self.remaining = spec.budgets
        self.stopped = None
        self.terminal = False
        self.after_obstruction = False
        self.obstructed_path = None
        self.last_confirmed = None
        self.journal = []
        self.cache_reads = []
        self.stage = self.cell = None

    def api(self):
        return clone(self.contract.api)

    def observe(self):
        with self._lock:
            self.cache_reads.append(dict(after=len(self.journal), stage=self.stage, cell=self.cell,
                                         observation=digest(self._cache)))
            return clone(self._cache)

    def task_success(self):
        return self.observe()["task"].get("success")

    def snapshot(self):
        return dict(kind="live_boundary", restorable=False, episode=self.session, source=self.port.kind,
                    sequence=len(self.journal), action_epoch=self.epoch, locked=self.stopped)

    def quiesce(self):
        pass

    def finish(self):
        """Host has left the last cell. Only a successful terminal can still hold."""
        with self._lock:
            if not self.terminal:
                self._lock_stop("host_finished")
            self._invalidate()

    def _binding(self):
        return dict(session=self.session, lease_digest=digest(self._lease), program=self.version,
                    task=self.spec.task, contract=self.spec.tool_contract, frame=self.frame,
                    registration=self.frame_digest,
                    action_epoch=self.epoch, phase=self.route.phase)

    def _status(self):
        require(self.ready.lease == self._lease and self.ready.exclusive is True, "ownership_conflict")
        require(self.ready.fresh is True, "stale_feedback")
        require(self.ready.synchronized is True, "clock_unsynchronized")
        require(self.ready.pending is False, "pending_dispatch")

    def _invalidate(self):
        self.plan = None
        self.route.invalidate()

    def _lock_stop(self, reason):
        self.stopped = self.stopped or reason
        self._invalidate()

    def _last_readback(self, event, reply):
        # A stop may still carry a newer, explicitly reported sensor read.
        # Expose it for diagnosis only. It cannot validate an endpoint, raise
        # a success flag, create an exposure or authorize another request.
        obs = reply.get("observation")
        if (isinstance(obs, dict) and isinstance(obs.get("task"), dict)
                and obs["task"].get("id") == self.spec.task and obs["task"].get("success") is False
                and isinstance(obs.get("vision"), dict) and obs["vision"].get("frame_id") == self.frame
                and isinstance(obs.get("robot"), dict) and number(obs.get("time_s"))
                and obs["time_s"] >= self._cache["time_s"]):
            self._cache = clone(obs)
            event["locked_readback"] = digest(obs)

    def _admit(self, tool, args, event, plan):
        self._status()
        if self.terminal:
            require(tool == "hold", "episode_end")
        require(not self.after_obstruction or tool not in MOVES, "new_observation_after_obstruction")
        if tool in self.remaining:
            require(self.remaining[tool] > 0, "budget_" + tool)
        if tool == "observe":
            require(not self.capture_used, "repeated_static_capture")
        else:
            require(self.frame, "initial_capture_required")
        if tool == "change_stance":
            d = hypot(*args["xy_m"])
            require(d <= .85 and d + abs(args["yaw_rad"]) >= 1e-5, "stance_range")
        if tool not in CONFIRMED | {"observe"} or tool == "move_bimanual":
            require(self.frame_epoch == self.epoch and self.frame == self._cache["vision"].get("frame_id")
                    and self._cache["vision"].get("stale") is False, "fresh_frame_required")
            require(frame_identity(self._cache["vision"]) == self.frame_digest, "registration_changed")
        view = self._cache["vision"]
        if tool == "move_bimanual":
            require(plan and plan.binding == digest(self._binding()), "request_current_preview")
            require(self.route.key(args) == plan.argument, "plan_mismatch")
            require(plan.argument != self.obstructed_path, "obstructed_path_replay")
        self.route.check(tool, args, view)
        if tool in CONFIRMED:
            scope = dict(**self._binding(), sequence=event["sequence"], tool=tool,
                         request=digest(args), plan=asdict(plan) if plan else None)
            event["approval_scope"] = scope
            expected = digest(scope)
            try:
                response = self.confirm(clone(scope)) if self.confirm else None
            except Exception as exc:
                raise ValueError("confirmation_unavailable") from exc
            event["confirmed"] = response == expected
            require(response == expected, "confirmation_missing_or_expired")
            self._status()
            require(all(scope[k] == v for k, v in self._binding().items()), "binding_changed_at_confirmation")

    def _receive(self, tool, args, event, raw, consumed):
        seq = event["sequence"]
        kind, reason = classify(tool, raw)
        if kind in ("unknown", "protection"):
            self._lock_stop(reason)
            answer = clone(raw)
            if kind == "unknown" or type(raw.get("physical_state_changed")) is not bool:
                answer["physical_state_unknown"] = True
            return answer, kind, reason
        obs = raw["observation"]
        require(obs["task"]["id"] == self.spec.task and type(obs["task"]["success"]) is bool,
                "task_identity_changed")
        require(number(obs["time_s"]) and obs["time_s"] >= self._cache["time_s"], "clock_regressed")
        if raw.get("physics_advanced") is True:
            require(obs["time_s"] > self._cache["time_s"], "clock_not_advanced")
        view = obs["vision"]
        if tool == "observe" and kind != "declined":
            frame = view["frame_id"]
            require(isinstance(frame, str) and frame and view["status"] == "captured" and view["stale"] is False
                    and frame not in self.seen and raw.get("observation_id", frame) == frame,
                    "invalid_or_reused_frame")
            if "frame_time_s" in view:
                require(number(view["frame_time_s"]) and
                        self._cache["vision"].get("frame_time_s", -1) < view["frame_time_s"] <= obs["time_s"],
                        "exposure_time_mismatch")
            self.frame_digest = frame_identity(view)
            self.frame, self.frame_epoch = frame, self.epoch
            self.after_obstruction = False
            self.seen.add(frame)
        else:
            require(view.get("frame_id") == self.frame, "unsolicited_frame")
            if self.frame_epoch == self.epoch and not raw["physical_state_changed"]:
                require(frame_identity(view) == self.frame_digest, "registration_changed")
        if kind in ("executed", "obstructed", "held"):
            measured_hands(obs)
            if isinstance(self.route, Oven):
                event["held_evidence"] = held_record(args, raw)
        if kind == "declined":
            if self.spec.name == CHAIR:
                require(obs["robot"]["control_phase"] == self.route.phase, "declined_phase_changed")
            if tool in CONFIRMED:
                proof = event["service_evidence"].get("owner_gate")
                proven = (type(self.port) is Memory and proof is not None
                          and proof["service"] == event["service"] and proof["call"] == len(self.port.requests)
                          and proof["args_sha256"] == digest(args)
                          and proof["before"] == proof["after"] == len(self.port.motion_entries))
                event["zero_dispatch_proven"] = proven
                if not proven:
                    # Preserve the original refusal for the forward-only Runner.
                    # It can raise motion_declined. A changed=false field alone
                    # cannot certify whether an owner was entered.
                    self._lock_stop("dispatch_unverified")
        elif kind == "obstructed":
            # Do not interpret a readback for the stalled segment as completion.
            require(isinstance(self.route, Oven) and tool == "move_bimanual",
                    "unconfirmed_obstructed_state")
            self.route.endpoint(args, raw, consumed, obstructed=True)
            self.after_obstruction = True
            self.obstructed_path = consumed.argument
        else:
            bound = self.route.accept(tool, args, raw, view, seq, digest(self._binding()), consumed)
            if tool == "preview_bimanual":
                if bound and bound.source == "clear_segments":
                    self.contract.validate("move_bimanual", {"segments": raw["clear_segments"]})
                self.plan = bound
                event["prepared"] = asdict(bound) if bound else None
        if raw["physical_state_changed"]:
            self.epoch += 1
            self.capture_used = False
            self._invalidate()
        self._cache = clone(obs)
        self.terminal = self.terminal or obs["task"]["success"]
        if self.terminal:
            self._invalidate()
        if kind in ("executed", "held"):
            self.last_confirmed = seq
            if kind == "executed":
                self.obstructed_path = None
        return raw, kind, reason


    def _local(self, reason, *, stopped=False, unknown=False):
        if stopped:
            result = dict(status="control_stop", completed=False, reason=reason, error=reason,
                          physical_lock=True)
            if unknown:
                result["physical_state_unknown"] = True
        else:
            result = dict(status="declined", completed=True, declined=True, reason=reason,
                          physical_state_changed=False, physics_advanced=False)
        result["observation"] = clone(self._cache)
        return result

    def call(self, name, **arguments):
        # Do not release this lock between validating, consuming and submitting
        # the binding. A second caller observes either a new epoch or a spent plan.
        with self._lock:
            seq = len(self.journal) + 1
            plan = self.plan if name == "move_bimanual" else None
            event = dict(sequence=seq, t_ns=monotonic_ns(), route=self.spec.name,
                         stage=self.stage, cell=self.cell, binding=self._binding(),
                         tool=name, source=self.port.kind, called=False, confirmed=None,
                         consumed=asdict(plan) if plan else None, capture="none", dispatch="none",
                         physical_commands=0, device_connected=False, prefix=None)
            if name in CONFIRMED | {"preview_bimanual", "observe"}:
                self.plan = None
            raw = None
            args = None
            if self.stopped:
                kind, reason = "locked", self.stopped
                reply = self._local(reason, stopped=True, unknown=True)
            else:
                try:
                    args = clone(arguments)
                    args = self.contract.validate(name, args)
                    self._admit(name, args, event, plan)
                except (ValueError, KeyError, TypeError, OverflowError) as exc:
                    kind, reason = "declined", str(exc)
                    if reason in ("pending_dispatch", "ownership_conflict", "clock_unsynchronized",
                                  "stale_feedback"):
                        self._lock_stop(reason)
                        kind = "locked"
                    reply = self._local(reason, stopped=bool(self.stopped))
                else:
                    native = Request.translate(self.spec.name, name, args, self._cache)
                    event.update(service=native.service, service_request=digest(asdict(native)),
                                 positional_count=len(native.positional), keys=sorted(native.keywords))
                    try:
                        # Reserve before the port sees the request, including shutter requests.
                        if name in self.remaining:
                            self.remaining[name] -= 1
                        if name == "observe":
                            self.capture_used = True
                            self._invalidate()
                            event["capture"] = "unknown"
                        if name in CONFIRMED:
                            event["dispatch"] = "unknown"
                        event["called"] = True
                        event["submission_ns"] = monotonic_ns()
                        received = self.port.exchange(native)
                        event["return_ns"] = monotonic_ns()
                        event["service_evidence"] = clone(received.evidence)
                        raw = clone(received.payload)
                        if received.observation is not None:
                            raw["observation"] = clone(received.observation)
                        self._status()
                        if received.evidence.get("rpc_ack") is False:
                            raise ConnectionError("recording_ended_before_ack")
                        public = (self.port.public_view.project(name, args, self._cache, raw)
                                  if self.port.public_view else raw)
                        if self.port.public_view:
                            event["rpc_digest"] = self.port.public_view.rpc_digest
                        event["worker_digest"] = digest(raw)
                        reply, kind, reason = self._receive(name, args, event, public, plan)
                        if name == "observe":
                            if kind == "captured":
                                event["capture"] = "recorded" if type(self.port) is Recording else "synthetic"
                            elif kind == "declined" and received.evidence.get("capture") == "none":
                                self.capture_used = False
                                self.remaining["observe"] += 1
                                event["capture"] = "none"
                        if name in CONFIRMED:
                            refusal = "none" if event.get("zero_dispatch_proven") else "unverified"
                            event["dispatch"] = {"executed": "complete", "held": "hold",
                                                 "declined": refusal,
                                                 "obstructed": "partial"}.get(kind, "unknown")
                            if kind == "obstructed":
                                stop = raw.get("obstruction") or raw["tracking"].get("obstruction") or {}
                                event["prefix"] = dict(stalled_segment=stop.get("segment"),
                                                       stalled_tick=stop.get("tick"),
                                                       confirmed_segments=raw.get("completed_segments"),
                                                       readbacks=len(raw.get("hand_readbacks", [])))
                            elif kind == "executed" and name == "move_bimanual" and "segments" in args:
                                event["prefix"] = dict(confirmed_segments=len(args["segments"]),
                                                       readbacks=len(raw["hand_readbacks"]))
                    except Divergence as err:
                        # No recorded service consumed this input. The historical
                        # cursor must remain on the first divergent request.
                        event.update(divergence=err.details, called=False, dispatch="none", capture="none")
                        if name in self.remaining:
                            self.remaining[name] += 1
                        if name == "observe":
                            self.capture_used = False
                        kind, reason = "boundary", "recorded_request_differs"
                        self._lock_stop(reason)
                        reply = self._local(reason, stopped=True)
                    except Exception as exc:
                        # The port has been entered. Never convert an arbitrary
                        # failure to a retryable decline, even for ValueError.
                        kind, reason = "unknown", type(exc).__name__ + ": " + str(exc)
                        self._lock_stop(reason)
                        if isinstance(raw, dict) and event.get("service_evidence", {}).get("rpc_ack") is not False:
                            # Never discard a returned endpoint, protection reason or
                            # nested payload. Only add a failure indication for callers.
                            reply = clone(raw)
                            reply["physical_state_unknown"] = True
                            if name == "move_bimanual" and raw.get("physical_state_changed") is True:
                                reply.setdefault("outcome", dict(code="unconfirmed_endpoint",
                                                                 physical_lock=True))
                        else:
                            reply = self._local(reason, stopped=True, unknown=True)
            if self.stopped and raw is not None and reply.get("observation") != self._cache:
                self._last_readback(event, reply)
            event.update(kind=kind, reason=reason, locked=self.stopped, terminal=self.terminal,
                         dispatch_basis=("owner_gate_counter" if event.get("zero_dispatch_proven") else
                                         "local" if not event["called"] else
                                         "no_confirmed_return" if raw is None or
                                         event.get("service_evidence", {}).get("rpc_ack") is False
                                         else "public_receipt"),
                         native_ack=event.get("service_evidence", {}).get("native_ack"),
                         scoped_service_entered=event["called"] and name in CONFIRMED,
                         exposure_state_used=self.capture_used, frame_epoch=self.frame_epoch,
                         last_confirmed_call=self.last_confirmed, remaining=dict(self.remaining),
                         action_epoch_after=self.epoch, frame_after=self.frame, end_ns=monotonic_ns(),
                         request=args, request_digest=digest(args) if args is not None else None,
                         raw=raw, reply=reply, response_digest=digest(reply))
            self.journal.append(clone(event))
            return clone(reply)

