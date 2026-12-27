"""Execute Agent-authored task/stage Python; replay only recorded pure decisions.

An entrance checkpoint contains a physical snapshot and an immutable call trace.
Recovery rebuilds fresh upper Python namespaces using recorded observations and
successful cell returns. No cell body, skill, or old physical side effect is run
until the selected entrance is reached and its context matches exactly.
"""

from __future__ import annotations

import builtins
import math
import sys
import time
import traceback
import uuid

from .backend import UnsupportedRecovery
from .contracts import canonical, clone, digest
from .runner import Robot, UnitFailure
from .retained_progress import partial_post


_BUILTINS = {name: getattr(builtins, name) for name in (
    "abs", "all", "any", "bool", "dict", "enumerate", "filter", "float", "int",
    "isinstance", "len", "list", "map", "max", "min", "next", "range", "reversed",
    "round", "sorted", "str", "sum", "tuple", "zip", "Exception", "ValueError",
    "RuntimeError", "AssertionError", "KeyError", "TypeError", "IndexError",
    "StopIteration", "ZeroDivisionError",
)}


class TaskAPI:
    def __init__(self, execution):
        self._execution = execution

    def run_stage(self, stage_id):
        return self._execution.invoke(self._execution.stage_call, stage_id)

    def stage_ids(self):
        return [s["id"] for s in self._execution.stages[self._execution.resume_stage:]]

    def observe(self):
        return self._execution.invoke(self._execution.observe, "task")

    def fail(self, kind, details=None):
        self._execution.fail("task_failure", {"reason": kind, "details": details})


class StageAPI:
    def __init__(self, execution, stage_id):
        self._execution, self._id = execution, stage_id

    def run_cell(self, cell_id):
        return self._execution.invoke(self._execution.cell_call, self._id, cell_id)

    def observe(self):
        return self._execution.invoke(self._execution.observe, "stage:" + self._id)

    def fail(self, kind, details=None):
        self._execution.fail("stage_failure", {"reason": kind, "details": details})

    def request_decision(self, reason, unknowns=None):
        """End this stage at a checked boundary; never interrupt an atomic action."""
        self._execution.decision = {"reason": str(reason), "unknowns": clone(unknowns or [])}
        self._execution.yielding = True
        raise _StageBoundary()

    def request_view_adjustment(self, object_id, frame_id, side):
        """Report an Agent-identified obstruction. A subsequent cell chooses and executes motion."""
        if side not in ('left', 'right') or not object_id or not frame_id:
            raise ValueError('Expected an object, evidence frame and left/right blocking arm')
        current = self.observe()
        vision = current.get('vision', {})
        from .execution_budget import number
        captured, now = vision.get('frame_time_s'), current.get('time_s')
        valid_clock = number(captured) and number(now) and 0 <= captured <= now
        reason = None
        if vision.get('frame_id') != frame_id:
            reason = 'frame_id_mismatch'
        elif vision.get('stale') is True:
            reason = 'stale_frame'
        elif not valid_clock:
            reason = 'invalid_frame_clock'
        elif captured != now:
            reason = 'frame_time_mismatch'
        if reason:
            # Only _ForwardBoundary can offer a continuation from a committed cell.
            if self._execution.mode == 'explore' and getattr(self._execution.backend, 'forward_only', False) is True:
                self.fail('view_not_current', dict(
                    status='rejected', reason=reason, requested_frame_id=frame_id,
                    frame_id=vision.get('frame_id'), stale=vision.get('stale'),
                    frame_time_s=captured, time_s=now, frame_age_s=now - captured if valid_clock else None))
            raise ValueError('View adjustment requires the current RGB frame')
        self.request_decision('view_occluded', [dict(object_id=object_id, frame_id=frame_id, blocking_side=side,
                              requested_skill='move_hand', then='capture_new_frame')])


class _StageBoundary(BaseException):
    """Non-catchable by ordinary task code; the stage postcondition still applies."""


def _worker_live(runner):
    backend = runner.backend
    worker = getattr(backend, "worker", backend)
    return (getattr(backend, "forward_only", False) is True
            and not getattr(backend, "closed", False) and not getattr(backend, "stop_reason", None)
            and worker is not None and (not hasattr(worker, "poll") or worker.poll() is None)
            and not runner.cancelled.is_set()
            and not getattr(runner.execution_circuit, "stopped", None)
            and not getattr(getattr(runner, "execution_budget", None), "stopped", None))


class _ForwardBoundary:
    """A one-use live capability. The entrance proves code ancestry only."""

    @classmethod
    def capture(cls, run):
        failure = run.report.get("failure") or {}
        kind = failure.get("kind")
        if (kind not in ("stage_failure", "cell_exception") or run.mode != "explore"
                or not getattr(run.runner, "agent_control", False) or not _worker_live(run.runner)
                or not run.planning or run.planning["complete"] or run.goal_latched
                or run.cursor["stage"] != len(run.stages) - 1 or run.stage is None
                or run.reconstructing or run.replay_index != len(run.saved)
                or (kind == "cell_exception" and not (run.stage_calls or run.forward_cell))
                or not isinstance(failure.get("observation"), dict)
                or failure["observation"].get("stopped_reason")):
            return
        if kind == "cell_exception" and (not failure["details"].get("exception")
                                         or failure["details"].get("episode_finished")):
            return
        for call in run.stage_calls:
            reply = call.get("response")
            if (call.get("exception") or not reply or reply.get("stopped_reason") or reply.get("episode_finished")
                    or (reply.get("observation") or {}).get("stopped_reason")
                    or reply.get("status") in ("control_stop", "attitude_protection")):
                return
        # Upper code may have mutated ctx just before failing. Only a successful
        # return in this stage can supply state for a newly appended stage.
        committed = None
        if kind == "stage_failure":
            committed = next((row["result"]["context"] for row in reversed(run.trace)
                              if row["op"] == "cell" and row["owner"].startswith(run.stage["id"] + "/")
                              and row["result"]["status"] == "passed"), None)
            if committed is None or getattr(run, "_stage_interrupted", False):
                return
        # A4's live_boundary is passive worker metadata, never a sensor call.
        state = run.backend.snapshot()
        if (state.get("restorable") is False and state.get("kind") == "live_boundary"
                and state.get("episode") == run.backend.scenario.get("episode_id")):
            return cls(run, kind, state, committed)

    def __init__(self, run, kind, state, committed):
        self.backend = run.backend
        self.worker = getattr(run.backend, "worker", None)
        self.snapshot = clone(state)
        self.kind = kind
        self.stage, self.cell = run.report["failure"]["stage"], run.report["failure"]["cell"]
        self.attempt = run.attempt
        self.epoch = None  # Bound when the toolkit publishes this attempt.
        self.level = "stage" if kind == "stage_failure" else "cell"
        self.entry = run.boundaries[self.level]
        self.program = run.report["program"]
        if self.level == "stage":
            self.prefix = clone(run.prefix)
            self.context = clone(committed)
        # If only earlier, successful cells acted, replacing the untouched
        # failing cell still leaves a complete, independently runnable program.
        if self.level == "stage" or run.report["failure"]["calls"]:
            archive = run.store.put(dict(stage=run.stage, calls=run.stage_calls, error=run.report["failure"]["details"],
                                         trace=run.report["orchestration_trace"], location=run.location))
            run.report.setdefault("interrupted_code", []).append(archive)
        self.interrupted = bool(run.report.get("interrupted_code"))

    def current(self, runner, report):
        failure = report.get("failure") or {}
        return (report.get("status") == "failed" and report.get("artifact") == self.artifact
                and report.get("attempt_id") == self.attempt and report.get("program") == self.program
                and failure.get("kind") == self.kind and failure.get("stage") == self.stage
                and failure.get("cell") == self.cell and report.get("boundaries", {}).get(self.level) == self.entry
                and runner.context_epoch == self.epoch and runner.backend is self.backend
                and getattr(self.backend, "worker", None) is self.worker and _worker_live(runner)
                and not getattr(runner, "explicit_checkpoint", None)
                and runner.backend.scenario.get("episode_id") == self.snapshot["episode"]
                and self.backend.snapshot() == self.snapshot)

    def compatible(self, runner, program):
        if (getattr(runner, "requested_rollback", None) != "continue"
                or program.document.get("planning", {}).get("complete") is not False):
            return False
        original = runner.store.get(self.program)["stages"]
        stages = program.stages
        if self.level == "stage":
            # The failed stage, including its predicates and every cell, stays
            # in the program. The new stage gets its own entry and checks.
            return digest(stages[:-1]) == digest(original)
        # Only the failed cell's body may be replaced with remaining work.
        for cell in stages[-1]["cells"]:
            if cell["id"] == self.cell:
                old = next(c for c in original[-1]["cells"] if c["id"] == self.cell)
                if old["code"] == cell["code"]:
                    return False
                cell["code"] = old["code"]
                return digest(stages) == digest(original)
        return False


class PythonRun:
    def __init__(self, runner, program, mode, recovery, parent):
        self.runner, self.program, self.mode = runner, program, mode
        self.circuit = runner.execution_circuit if mode == "explore" else None
        self.backend, self.store = runner.backend, runner.store
        self.recovery, self.parent = recovery, parent
        self.attempt = uuid.uuid4().hex
        self.ctx, self.prefix, self.trace = {}, [], []
        self.trace_head, self.trace_written = None, 0
        self.trace_base = self.resume_stage = 0
        self.saved, self.replay_index, self.checkpoint = [], 0, None
        self.reconstructing = False
        self.forward_cell = False
        self.boundaries = {"initial": None, "stage": None, "cell": None, "earlier_stages": []}
        self.cursor = {"stage": 0, "cell": 0, "stage_entered": False}
        self.stages = program.stages
        self.stage = self.cell = self.robo = self.fatal = None
        self.goal_latched = False
        self.location = None
        self.decision = None
        self.yielding = False
        self.planning = program.document.get("planning")
        self.navigation = runner.navigation if program.document.get("navigation_clearance") is True else None
        self.episode_started = getattr(self.backend, "_rsi_execution_started", False)
        self.report = {
            "attempt_id": self.attempt, "program_version": program.version,
            "program": self.store.put(program.document), "mode": mode,
            "executor": runner.executor.name, "orchestrator": "python-orchestration/2",
            "backend": clone(self.backend.identity), "scenario": clone(self.backend.scenario),
            "recovery": recovery, "parent_attempt": parent, "independent_initial": recovery is None and not self.episode_started,
            "units": [], "status": "unknown", "program_origin": program.document.get("origin", {"kind": "unspecified"}),
            "frozen_rollback_policy": "disabled",
        }
        version=program.document.get("capability_version")
        if version:
            self.report["capability_version"]=version
            if mode=="frozen":
                self.store.event("capability_version_bound",version=version,program=self.report["program"],
                                 attempt_id=self.attempt,episode=self.backend.scenario.get("episode_id"))

    def admission(self):
        self.runner._admission()
        if self.fatal is not None:
            raise self.fatal
        budget = getattr(self.runner, "execution_budget", None)
        if budget is not None:
            budget.check()
        if self.circuit is not None:
            self.circuit.check()
        if self.yielding:
            raise _StageBoundary()

    def fail(self, kind, details):
        self.fatal = UnitFailure(kind, clone(details))
        raise self.fatal

    def invoke(self, function, *args):
        try:
            return function(*args)
        except Exception as exc:
            self.fatal = exc
            raise

    def persist_trace(self):
        # The saved prefix already exists on disk. Only append newly executed records.
        if self.reconstructing and self.replay_index < len(self.saved):
            # A divergent replay must not claim an unconsumed suffix.
            head = None
            for i in range(self.replay_index):
                head = self.store.extend_trace(head, i, [self.saved[i]])
            return head
        self.trace_head = self.store.extend_trace(
            self.trace_head, self.trace_base + self.trace_written, self.trace[self.trace_written:])
        self.trace_written = len(self.trace)
        return self.trace_head

    def checkpoint_at(self, kind, owner):
        orchestration = {"protocol": "python-orchestration/2", "trace": self.persist_trace(),
                         "boundaries": clone(self.boundaries)}
        if getattr(self.backend, "forward_only", False) is True and self.report.get("interrupted_code"):
            # Carry the barrier even on the fast path that skips pure replay.
            orchestration["interrupted_code"] = list(self.report["interrupted_code"])
        return self.runner._checkpoint(
            self.program, self.attempt, self.cursor, self.ctx, self.prefix, kind, owner,
            orchestration=orchestration,
        )

    def take(self, op, owner):
        """Return an old host result, or admit execution at the chosen boundary."""
        self.admission()
        signature = {"op": op, "owner": owner, "context": clone(self.ctx)}
        if self.replay_index < len(self.saved):
            record = self.saved[self.replay_index]
            if any(canonical(record[key]) != canonical(value) for key, value in signature.items()):
                self.fail("orchestration_replay_diverged", {"index": self.replay_index, "expected": record, "actual": signature})
            self.replay_index += 1
            return record
        if self.reconstructing:
            cp = self.checkpoint
            if cp["kind"] == "planning_boundary":
                index = cp["cursor"]["stage"]
                expected = ("stage_enter", self.stages[index]["id"]) if index < len(self.stages) else ("$end", "$plan")
            else:
                expected = ("cell", cp["owner"]) if cp["kind"] == "cell_entry" else ("stage_enter", cp["owner"])
            if (op, owner) != expected or canonical(self.ctx) != canonical(cp["context"]):
                self.fail("orchestration_replay_diverged", {"expected_boundary": expected, "actual": signature,
                                                          "expected_context": cp["context"]})
            self.reconstructing = False
            self.store.event("orchestration_reconstructed", attempt_id=self.attempt, checkpoint=self.recovery,
                             recorded_returns=self.replay_index, physical_calls_replayed=0)
        return None

    def record(self, op, owner, context, **values):
        self.trace.append({"op": op, "owner": owner, "context": clone(context), **clone(values)})

    def event(self, operation, owner):
        self.store.event("orchestration_call", attempt_id=self.attempt, operation=operation, owner=owner,
                         location=clone(self.location), program_version=self.program.version)

    def observe(self, scope):
        old = self.take("observe", scope)
        if old is not None:
            return clone(old["value"])
        self.event("observe", scope)
        observation = clone(self.backend.observe())
        self.runner.knowledge.record(self.store, scope + ".observe", observation, attempt=self.attempt)
        self.record("observe", scope, self.ctx, value=observation)
        return observation

    def execute(self, source, scope, api):
        """Real Python with fresh globals, deterministic API and interruptible loops."""
        filename = "<rsi-" + scope + ":" + self.program.version[:12] + ">"
        name = "task" if scope == "task" else "stage"
        if self.program.document.get('execution_policy') == 'experiment-capabilities/1':
            from .experiment_access import audit_code, PublicProgramAPI
            audit_code(source)
            api = PublicProgramAPI(api)
        namespace = {"__builtins__": dict(_BUILTINS), "math": math, "ctx": self.ctx, name: api}
        previous_trace, previous_location = sys.gettrace(), self.location

        def track(frame, event, arg):
            if frame.f_code.co_filename == filename:
                if event == "call" and (getattr(self.runner, "execution_budget", None) is not None
                                        or self.circuit is not None and self.circuit.enabled):
                    frame.f_trace_opcodes = True  # A loop can run on a single line.
                self.admission()
                if event == "line":
                    self.location = {"scope": name, "stage": scope[6:] if name == "stage" else None,
                                     "line": frame.f_lineno, "filename": filename}
                return track
            return None

        try:
            sys.settrace(track)
            exec(compile(source, filename, "exec"), namespace)
            self.admission()  # A caught host failure never permits a false pass.
            clone(self.ctx)
        except _StageBoundary:
            raise
        except BaseException as exc:
            self.fatal = exc
            # Store structured upper-code failures, including the exact source line.
            self.store.event("orchestration_exception", attempt_id=self.attempt, scope=scope,
                             location=clone(self.location), exception=type(exc).__name__, traceback=traceback.format_exc())
            raise
        finally:
            sys.settrace(previous_trace)
            if self.fatal is None:
                self.location = previous_location

    def live_expectation(self, exc, kind):
        # A false planning predicate blocks its guarded action, not future stages.
        # Exceptions, stopped worlds, invariants and frozen checks stay strict.
        if (exc.kind == kind and getattr(self.runner, 'agent_control', False)
                and self.mode == 'explore' and self.planning and not self.planning['complete']
                and self.cursor['stage'] == len(self.stages)-1
                and not exc.details['observation'].get('stopped_reason')):
            return dict(reason='pre_unmet' if kind.endswith('_precondition') else 'post_unmet', unmet=kind)

    def stage_call(self, stage_id):
        self.admission()
        matches = [(i, s) for i, s in enumerate(self.stages) if s["id"] == stage_id]
        if not matches:
            self.fail("unknown_stage", {"stage": stage_id})
        index, stage = matches[0]
        self.decision = None
        self.stage, self.cell, self.robo = stage, None, None
        self.cursor = {"stage": index, "cell": 0, "stage_entered": False}
        before = clone(self.ctx)
        self.stage_calls = []
        trace_start = len(self.trace)
        self.stage_trace_anchor = (self.trace_head, self.trace_written)
        old = self.take("stage_enter", stage_id)
        if old is None:
            self.boundaries["cell"] = None
            self.event("run_stage", stage_id)
            self.boundaries["stage"] = self.checkpoint_at("stage_entry", stage_id)
            try:
                self.runner._check(stage["pre"], self.ctx, "stage_precondition")
            except UnitFailure as exc:
                detail = self.live_expectation(exc, 'stage_precondition')
                if not detail:
                    raise
                self.record('stage_enter', stage_id, before, skipped=True)
                self.decision = dict(reason=detail['reason'], unknowns=[detail], retained_for_replanning=True)
                self.store.event('decision_boundary', attempt_id=self.attempt, stage=stage_id, **self.decision)
                result = dict(status='interrupted', id=stage_id, context=clone(self.ctx), decision_required=clone(self.decision))
                self.report['units'].append(dict(kind='stage', id=stage_id, status='interrupted'))
                self.record('stage_exit', stage_id, self.ctx, result=result)
                self.stage = None
                return result
            self.prefix.append({"kind": "stage_entry", "stage_index": index, "stage_id": stage_id,
                                "version": digest(self.runner._stage_contract(stage))})
            self.record("stage_enter", stage_id, before)
        if old and old.get('skipped'):
            if old.get('retained'):
                archives = self.report.setdefault('interrupted_code', [])
                if old['retained'] not in archives:
                    archives.append(old['retained'])
                self.ctx.clear()
                self.ctx.update(clone(self.saved[self.replay_index]['context']))
            self.stage = None
            return clone(self.take("stage_exit", stage_id)["result"])
        self.cursor["stage_entered"] = True
        try:
            self.execute(stage["code"], "stage:" + stage_id, StageAPI(self, stage_id))
        except _StageBoundary:
            # Observation/search stages may stop as soon as new unknowns appear.
            # Their declared completion still needs measured evidence below.
            self.yielding = False
        except Exception as error:
            from .live_plan import retain_stage
            # Once the stage acted, a cell exception must stay bound to the
            # failed cell. Do not turn it into a general append point.
            if (getattr(self.backend, "forward_only", False) is True
                    and isinstance(error, UnitFailure) and error.kind == "cell_exception"
                    and self.stage_calls):
                raise
            if not retain_stage(self, error, trace_start, before):
                raise
        # A resumed stage may have started in replay, but must finish in live mode.
        last_robot = self.robo
        self.cell, self.robo = None, None
        old_exit = self.take("stage_exit", stage_id)
        if old_exit is not None:
            self.stage = None
            return clone(old_exit["result"])
        if not getattr(self, '_stage_interrupted', False):
            self.runner._check(stage.get("invariant", {"const": True}), self.ctx, "stage_invariant")
            try:
                observation = self.runner._check(stage["post"], self.ctx, "stage_postcondition")
            except UnitFailure as exc:
                detail = partial_post(last_robot) or self.live_expectation(exc, 'stage_postcondition')
                # A sealed phase may include an Agent-authored fallback for this
                # exact strategy. Permit its measured blocker only on that edge.
                if (self.mode == 'frozen' and index + 1 < len(self.stages)
                        and self.stages[index + 1].get('recovery_of') == stage_id
                        and self.ctx.get('phase_done') is False and self.ctx.get('phase_blocker')):
                    from .motion_goal import CADENCE
                    if (stage['cells'][0].get('execution_cadence') == CADENCE
                            and self.stages[index + 1]['cells'][0].get('execution_cadence') == CADENCE
                            and stage['post'] == {'eq': [{'path': 'ctx.phase_done'}, True]}):
                        detail = dict(reason='phase_recovery_planned', stage=stage_id)
                if not detail or exc.kind != 'stage_postcondition':
                    raise
                if detail['reason'] == 'post_unmet' or (last_robot and getattr(last_robot, 'phase_motion', None)):
                    detail['unmet'] = 'stage_postcondition'
                self.decision = dict(reason=detail['reason'], unknowns=[detail], retained_for_replanning=True)
                self.store.event('decision_boundary', attempt_id=self.attempt, stage=stage_id, **self.decision)
                self._stage_interrupted = True
        if getattr(self, '_stage_interrupted', False):
            self._stage_interrupted = False
            result = dict(status='interrupted', id=stage_id, context=clone(self.ctx),
                          decision_required=clone(self.decision))
            self.report['units'].append(dict(kind='stage', id=stage_id, status='interrupted'))
            self.record('stage_exit', stage_id, self.ctx, result=result)
            self.stage = None
            return clone(result)
        self.report["units"].append({"kind": "stage", "id": stage_id,
                                    "version": self.program.unit_version(stage_id), "status": "passed"})
        self.prefix.append({"kind": "stage_complete", "stage_index": index, "stage_id": stage_id, "version": digest(stage)})
        result = {"status": "passed", "id": stage_id, "observation": observation, "context": clone(self.ctx)}
        if self.decision:
            result["decision_required"] = clone(self.decision)
            self.store.event("decision_boundary", attempt_id=self.attempt, stage=stage_id, **self.decision)
        self.record("stage_exit", stage_id, self.ctx, result=result)
        self.boundaries["earlier_stages"].append(self.boundaries["stage"])
        self.checkpoint_at("stage_completion", stage_id)
        self.stage = None
        return clone(result)

    def cell_call(self, stage_id, cell_id):
        self.admission()
        stage = self.stage
        if stage is None or stage["id"] != stage_id:
            self.fail("invalid_stage_scope", {"stage": stage_id})
        matches = [(i, c) for i, c in enumerate(stage["cells"]) if c["id"] == cell_id]
        if not matches:
            self.fail("unknown_cell", {"stage": stage_id, "cell": cell_id})
        index, cell = matches[0]
        unit = stage_id + "/" + cell_id
        self.cell, self.robo = cell, None
        self.cursor["cell"] = index
        before = clone(self.ctx)
        old = self.take("cell", unit)
        if old is not None:
            self.ctx.clear()
            self.ctx.update(clone(old["result"]["context"]))
            if old['result']['status'] == 'interrupted':
                raise _StageBoundary()
            return clone(old["result"])
        self.event("run_cell", unit)
        self.boundaries["cell"] = self.checkpoint_at("cell_entry", unit)
        try:
            observation = self.runner._check(cell["pre"], self.ctx, "cell_precondition")
        except UnitFailure as exc:
            detail = self.live_expectation(exc, 'cell_precondition')
            if not detail:
                raise
            self._stage_interrupted = True
            self.decision = dict(reason=detail['reason'], unknowns=[detail], retained_for_replanning=True)
            self.report['units'].append(dict(kind='cell', id=unit, status='interrupted'))
            self.record('cell', unit, before, result=dict(status='interrupted', context=clone(self.ctx)))
            self.store.event('decision_boundary', attempt_id=self.attempt, stage=stage_id, **self.decision)
            raise _StageBoundary()
        working = clone(self.ctx)

        def invariants():
            current = self.robo._context() if self.robo is not None and hasattr(self.robo, "_context") else working
            self.runner._check(stage.get("invariant", {"const": True}), current, "stage_invariant")
            self.runner._check(cell.get("invariant", {"const": True}), current, "cell_invariant")

        try:
            invariants()
            self.robo = Robot(self.backend, self.store, self.attempt, invariants, self.admission,
                              lambda source, value: self.runner.knowledge.record(
                                  self.store, source, value, attempt=self.attempt),
                              navigation=self.navigation, execution_circuit=self.circuit)
            self.robo.unified_runtime = getattr(self.runner, 'unified_runtime', False)
            self.robo.stage_calls = self.stage_calls
            from .motion_goal import CADENCE, PhaseMotion
            if cell.get('execution_cadence') == CADENCE:
                self.robo.phase_motion = PhaseMotion()
                self.report.setdefault('phase_motion', {})[stage_id] = self.robo.phase_motion.counts
            if self.robo.unified_runtime:
                from .live_plan import milestone
                self.robo.after_skill = lambda name, args, reply: milestone(self, name, args, reply)
                self.robo.goal_latched = lambda: self.goal_latched
            self.robo.agent_control = (getattr(self.runner, 'agent_control', False)
                                       or self.program.document.get('execution_policy') == 'experiment-capabilities/1')
            self.robo.retain_progress = bool(self.mode == 'explore' and self.planning
                and not self.planning['complete'] and self.cursor['stage'] == len(self.stages)-1)
            try:
                budget = getattr(self.runner, "execution_budget", None)
                def execute_cell():
                    return self.runner.executor.run(cell["code"], self.robo, observation, working)
                if budget is None:
                    guard = getattr(self.runner, "exposure_guard", None)
                    if guard is not None:
                        self.robo._exposure_guard = guard
                        guard.time_s = observation.get("time_s")
                    output = execute_cell()
                else:
                    self.robo._execution_budget = budget
                    output = budget.run_cell(stage_id, observation, execute_cell)
            except UnitFailure:
                if not self.robo.interruption or not self.robo.retain_progress:
                    raise
                output = dict(exception=self.robo.interruption['reason'])
            if getattr(self.robo, 'phase_fault', None) is not None:
                raise self.robo.phase_fault
            # RPent reports exceptions as text, and a cell can catch them.
            # A latched refusal must not commit ctx or become a resumable stage.
            if self.circuit is not None and (self.circuit.stopped or not output.get("exception")):
                self.circuit.check()
            if (not self.robo.interruption and cell.get('execution_cadence') == CADENCE
                    and output.get('exception')):
                from .executor import explicit_phase_exit
                if explicit_phase_exit(cell["code"], output):
                    # Retain the raw exit in the journal. Invariants and all
                    # cell, phase, method and task checks still run below.
                    output = dict(output, phase_exit=output['exception'], exception=None)
            self.store.event("cell_execution", attempt_id=self.attempt, unit=unit, result=clone(output), calls=clone(self.robo.calls))
            if not self.robo.interruption:
                if output.get("exception") or output.get("episode_finished"):
                    self.fail("cell_exception", output)
                candidate = clone(output["context"])
                self.runner._check(stage.get("invariant", {"const": True}), candidate, "stage_invariant")
                try:
                    after = self.runner._check(cell["post"], candidate, "cell_postcondition")
                except UnitFailure as exc:
                    self.robo.interruption = partial_post(self.robo) or self.live_expectation(exc, 'cell_postcondition')
                    if self.robo.interruption and self.robo.interruption['reason'] == 'post_unmet':
                        self.robo.interruption['unmet'] = 'cell_postcondition'
                    if exc.kind != 'cell_postcondition' or not self.robo.interruption:
                        raise
            elif not self.robo.retain_progress:
                self.fail("cell_exception", output)
            if self.robo.interruption and self.robo.retain_progress:
                # Commit measured physics and evidence, never unchecked writes from an interrupted cell.
                self.admission()
                self._stage_interrupted = True
                detail = clone(self.robo.interruption)
                # Acknowledged stop packets can advance physics but cannot open a live plan.
                if detail['reason'] == 'action_blocked':
                    reply = self.robo.calls[-1].get('response') or {}
                    stop = (getattr(self.backend, 'stop_reason', None) or reply.get('stopped_reason')
                            or (reply.get('observation') or {}).get('stopped_reason'))
                    if (stop or reply.get('episode_finished') or output.get('episode_finished')
                            or reply.get('status') in ('attitude_protection', 'control_stop')
                            or (getattr(self.backend, 'forward_only', False) is True and not _worker_live(self.runner))):
                        detail.update(status=reply.get('status'), stop_reason=stop or detail.get('error'))
                        terminal = dict(reason=detail['reason'], unknowns=[detail],
                                        retained_for_replanning=False, terminal=True)
                        self.report['decision_required'] = terminal
                        self.store.event('decision_boundary', attempt_id=self.attempt, stage=stage_id, **terminal)
                        self.fail('atomic_failure', detail)
                self.decision = dict(reason=detail['reason'], unknowns=[detail], retained_for_replanning=True)
                self.report['units'].append(dict(kind='cell', id=unit, status='interrupted'))
                self.prefix.append(dict(kind='cell', stage_index=self.cursor['stage'], stage_id=stage_id,
                                        cell_index=index, version=digest(cell)))
                self.record('cell', unit, before, result=dict(status='interrupted', context=clone(self.ctx)))
                self.store.event('decision_boundary', attempt_id=self.attempt, stage=stage_id, **self.decision)
                raise _StageBoundary()
            self.ctx.clear()
            self.ctx.update(candidate)
            result = {"status": "passed", "id": unit, "context": clone(self.ctx), "observation": after,
                      "branch": clone(output.get("branch"))}
            self.report["units"].append({"kind": "cell", "id": unit, "version": self.program.unit_version(stage_id, cell_id), "status": "passed"})
            self.prefix.append({"kind": "cell", "stage_index": self.cursor["stage"], "stage_id": stage_id,
                                "cell_index": index, "version": digest(cell)})
            self.record("cell", unit, before, result=result)
            self.checkpoint_at("cell_completion", unit)
            return clone(result)
        except Exception as exc:
            self.fatal = exc
            raise

    def run(self):
        budget = getattr(self.runner, "execution_budget", None)
        if budget is not None:
            budget.begin()
        live = getattr(self.runner, '_live_plan', None)
        self.runner._live_plan = None
        edit = getattr(self.runner, '_live_edit', None)
        self.runner._live_edit = None
        pending = getattr(self.runner, "_live_forward", None)
        self.runner._live_forward = None
        if self.mode not in ("explore", "frozen"):
            raise ValueError("Expected explore or frozen")
        if self.program.dependencies != self.backend.identity:
            raise ValueError("Program dependencies do not match the actual backend")
        start = time.monotonic()
        try:
            self.admission()
            if self.mode == "frozen" and self.planning and not self.planning["complete"]:
                raise UnsupportedRecovery("An unfinished stagewise plan cannot be frozen; include the entire exploration sequence")
            if self.mode == "frozen" and self.episode_started:
                raise UnsupportedRecovery("Frozen validation requires a fresh episode, not the explored backend")
            if pending is not None and (not self.recovery or self.parent != pending.artifact):
                raise UnsupportedRecovery("Explicit forward-only continuation required")
            self.backend._rsi_execution_started = True
            if self.recovery:
                if self.mode == "frozen":
                    raise UnsupportedRecovery("External recovery is exploration-only")
                cp = self.store.get(self.recovery)
                if not self.runner.compatible(cp, self.program) or cp["scenario"] != self.backend.scenario:
                    raise UnsupportedRecovery("Checkpoint code/dependencies/scenario incompatible")
                trace_head = cp["orchestration"]["trace"]
                saved = self.store.trace_cursor(trace_head)
                self.backend.quiesce()
                if pending is not None or getattr(self.backend, "forward_only", False) is True:
                    if not _worker_live(self.runner):
                        raise UnsupportedRecovery("Forward-only worker is no longer live")
                    source = self.store.get(self.parent) if pending is not None else cp["orchestration"]
                    if source.get("interrupted_code"):
                        self.report["interrupted_code"] = list(source["interrupted_code"])
                        if not self.planning or self.planning["complete"]:
                            raise UnsupportedRecovery("Interrupted physical code cannot be sealed")
                # Only the same worker's latest boundary may skip restoration.
                # Restarts and explicit revisions still verify the saved snapshot.
                if pending is not None:
                    if (self.recovery != pending.entry
                            or not pending.current(self.runner, dict(source, artifact=self.parent))
                            or not pending.compatible(self.runner, self.program)):
                        raise UnsupportedRecovery("Expired or incompatible forward-only continuation")
                    # A further failure before the correction dispatches must
                    # not downgrade a live cell to an unrestricted pure edit.
                    self.forward_cell = pending.level == "cell"
                    self.report.update(continued_live=True, edited_in_place=True)
                    self.store.event("live_continuation", attempt_id=self.attempt, parent_attempt=self.parent,
                                     checkpoint=self.recovery, interrupted=pending.level, physical_calls_replayed=0)
                elif (getattr(self.runner, 'agent_control', False) and live is not None
                        and not getattr(self.runner, 'explicit_checkpoint', None)
                        and live[0] is self.backend and live[1] == cp["snapshot"]
                        and cp["kind"] == "planning_boundary"):
                    self.report["continued_live"] = True
                    self.store.event("live_continuation", attempt_id=self.attempt, checkpoint=self.recovery)
                elif (edit and edit[0] is self.backend and edit[1] == self.report['parent_attempt']
                      and edit[2] == self.recovery and cp['kind'] in ('cell_entry','stage_entry')
                      and getattr(self.runner, 'requested_rollback', None) in (None, 'continue')):
                    self.report['continued_live'] = True
                    self.report['edited_in_place'] = True
                    self.store.event('live_code_edit', attempt_id=self.attempt, checkpoint=self.recovery)
                else:
                    if getattr(self.backend, "forward_only", False) is True:
                        raise UnsupportedRecovery("No compatible live boundary. No rollback performed.")
                    snapshot = self.store.get(cp["snapshot"])
                    # Draining the worker and loading the snapshot can consume
                    # the remaining wall time. Check at the actual restore.
                    if self.circuit is not None:
                        self.circuit.check()
                    restored = self.backend.restore(snapshot)
                    if restored.get("verified") is not True:
                        raise UnsupportedRecovery("Recovery consistency was not verified")
                    self.report["recovery_verified"] = True
                    on_recovery_verified = getattr(self.runner, "on_recovery_verified", None)
                    if on_recovery_verified is not None:
                        on_recovery_verified(self.recovery, cp)
                    self.store.event("restoration", attempt_id=self.attempt, checkpoint=self.recovery, result=clone(restored))
                    self.runner.knowledge.restore(cp.get("planning_context"))
                    self.runner.navigation.restore(cp.get("navigation_memory"))
                    if hasattr(self.runner, 'progress'):
                        self.runner.progress.restore(self.store, cp, self.attempt)
                self.runner.context_epoch += 1
                self.checkpoint = cp
                self.saved = saved
                self.trace_head, self.trace_base = trace_head, len(saved)
                self.reconstructing = cp["kind"] != "task_entry"
                # This exact dispatcher has no persistent Python locals or side effects
                # beyond invoking the stage registry. Compatibility already checked its prefix.
                if (cp["kind"] == "planning_boundary" and self.report.get("continued_live")
                        and self.program.document["code"].strip() ==
                        "for stage_id in task.stage_ids():\n    task.run_stage(stage_id)"
                        and cp['cursor']['stage'] == len(self.store.get(cp['program'])['stages'])):
                    self.resume_stage = cp['cursor']['stage']
                    self.ctx.update(clone(cp['context']))
                    self.replay_index = len(saved)
                    self.store.event('live_prefix_reused', attempt_id=self.attempt,
                                     stages=self.resume_stage, recorded_returns=len(saved),
                                     physical_calls_replayed=0)
                self.prefix = clone(cp["prefix"])
                self.boundaries = clone(cp["orchestration"]["boundaries"])
                # ctx starts empty: fresh pure upper namespaces reconstruct its entrance value.
                if cp["kind"] == "cell_entry":
                    self.boundaries["cell"] = self.recovery
                elif cp["kind"] == "stage_entry":
                    self.boundaries["stage"], self.boundaries["cell"] = self.recovery, None
                elif cp["kind"] == "task_entry":
                    self.boundaries["initial"] = self.recovery
                if pending is not None and pending.level == "stage":
                    # Keep the original failed source and archived receipts.
                    # The fixed dispatcher starts strictly after it. A later
                    # pure reconstruction must also skip the interrupted stage.
                    self.resume_stage = cp["cursor"]["stage"] + 1
                    self.replay_index = len(saved)
                    self.reconstructing = False
                    self.prefix = pending.prefix
                    self.ctx.update(clone(pending.context))
                    self.record("stage_enter", pending.stage, cp["context"], skipped=True,
                                retained=self.report["interrupted_code"][-1])
                    self.record("stage_exit", pending.stage, self.ctx,
                                result=dict(status="interrupted", id=pending.stage, context=self.ctx))
            else:
                self.runner.knowledge.restore(None)
                self.runner.navigation.restore(None)
                self.boundaries["initial"] = self.checkpoint_at("task_entry", "$initial")
            self.store.event("attempt_started", **{k: v for k, v in self.report.items() if k != "units"})
            self.execute(self.program.document["code"], "task", TaskAPI(self))
            if self.reconstructing and self.checkpoint["kind"] == "planning_boundary":
                self.take("$end", "$plan")
            if self.reconstructing or self.replay_index != len(self.saved):
                self.fail("orchestration_replay_incomplete", {"consumed": self.replay_index, "total": len(self.saved)})
            if self.planning and not self.planning["complete"]:
                self.cursor = {"stage": len(self.stages), "cell": 0, "stage_entered": False}
                self.boundaries["planning"] = self.checkpoint_at("planning_boundary", "$plan")
            else:
                self.checkpoint_at("task_completion", "$task")
            success = self.backend.task_success()
            if self.circuit is not None:
                self.circuit.check()
            final = clone(self.backend.observe())
            from .operation_state import score
            verified = score(self.backend, self.report, final, success)
            if self.circuit is not None:
                self.circuit.check()
            water = final.get("water")
            self.report.update(final_observation=final, environment_success=success,
                quality={"spilled_l": water.get("spilled_l") if isinstance(water, dict) else None,
                         "contact_events": final.get("contact_events")})
            if self.planning and not self.planning["complete"]:
                self.report["status"] = "awaiting_stage"
                self.report["decision_required"] = clone(self.decision)
            elif self.decision:
                self.fail("decision_required", self.decision)
            elif success is not True:
                self.fail("task_not_complete", {"environment_success": success})
            elif not verified:
                self.fail("method_not_verified", {"required_method": self.report["required_method"]})
            else:
                self.report["status"] = "passed"
        except Exception as exc:
            self.report["status"] = "failed"
            self.report["failure"] = {
                "kind": exc.kind if isinstance(exc, UnitFailure) else type(exc).__name__,
                "details": clone(exc.details) if isinstance(exc, UnitFailure) else str(exc),
                "stage": self.stage["id"] if self.stage else None, "cell": self.cell["id"] if self.cell else None,
                "location": clone(self.location), "calls": clone(self.robo.calls) if self.robo else [],
            }
            try:
                self.report["failure"]["observation"] = clone(self.backend.observe())
            except Exception as observation_error:
                self.report["failure"]["observation_unavailable"] = type(observation_error).__name__
        if self.circuit is not None:
            self.report["execution_circuit"] = self.circuit.snapshot()
        if budget is not None:
            budget.finish()
            timing = budget.snapshot()
            self.report["execution_time"] = timing
            self.report["timed_accepted"] = self.report["status"] == "passed" and timing["timing_met"]
            if self.mode == "frozen" and self.report["status"] == "passed" and not timing["timing_met"]:
                self.report.update(status="failed", failure=dict(
                    kind="execution_time_not_verified", details=timing))
        try:
            final_context = clone(self.ctx)
        except (TypeError, ValueError) as exc:
            final_context = None
            self.report["context_error"] = type(exc).__name__ + ": " + str(exc)
        self.report.update(boundaries=clone(self.boundaries), context=final_context,
                           planning_context=self.runner.knowledge.snapshot(),
                           orchestration_trace=self.persist_trace(), elapsed_wall_s=time.monotonic() - start)
        boundary = _ForwardBoundary.capture(self)
        artifact = self.finish_attempt()
        if boundary is not None:
            boundary.artifact = artifact
            self.runner._live_forward = boundary
        if self.report["status"] == "awaiting_stage":
            self.runner._live_plan = (self.backend, self.store.get(self.boundaries["planning"])["snapshot"])
        if (self.mode == 'explore' and getattr(self.runner, 'agent_control', False)
                and self.report.get('failure', {}).get('kind') == 'cell_exception'
                and self.robo is not None and not self.robo.calls and self.boundaries.get('cell')
                and not (getattr(self.backend, 'forward_only', False) is True and (self.stage_calls or self.forward_cell))
                and self.report['failure']['details'].get('exception')
                and not self.report['failure']['details'].get('episode_finished')):
            # Only this live worker, this failed attempt and this exact cell may resume.
            self.runner._live_edit = (self.backend, artifact, self.boundaries['cell'])
        elif (self.mode == 'explore' and getattr(self.runner, 'agent_control', False)
              and self.report.get('failure', {}).get('kind') in ('NameError','KeyError','TypeError','IndexError')
              and (self.location or {}).get('scope') == 'stage' and self.boundaries.get('stage')
              and self.stage is not None and self.cell is None and self.robo is None
              and not self.boundaries.get('cell') and not self.reconstructing
              and self.stage['id'] == self.store.get(self.boundaries['stage'])['owner']):
            # A pure upper-code error before the first cell has no physical effects.
            self.runner._live_edit = (self.backend, artifact, self.boundaries['stage'])
        return {"artifact": artifact, **self.report}

    def finish_attempt(self):
        """Decide the attempt before the toolkit records progress or indexes it."""
        from .execution_budget import CircuitOpen

        report = self.report
        if self.circuit is not None and self.circuit.enabled and report["status"] == "passed":
            try:
                self.circuit.check()
                pending = getattr(self.runner, "_pending_completion", None)
                announcements = []
                if pending and not report.get("execution_time", {}).get("stopped"):
                    announcements = pending.for_attempt(report)
                return publish_completion(self.store, self.circuit, announcements, report)
            except CircuitOpen as exc:
                if not self.circuit.stopped:
                    raise
                report.update(status="failed", execution_circuit=self.circuit.snapshot(),
                              failure=dict(kind="CircuitOpen", details=str(exc), stage=None, cell=None,
                                           location=None, calls=[], observation=report["final_observation"]))
                if "timed_accepted" in report:
                    report["timed_accepted"] = False
        artifact = self.store.put(report)
        self.store.event("attempt_finished", attempt_id=self.attempt, report=artifact, status=report["status"])
        return artifact


def publish_completion(store, circuit, announcements, report=None):
    """Prepare immutable objects and journal rows privately, then admit one batch.

    Store callbacks (including a concurrent deadline poll) must finish before
    commitment. A rejected batch never enters the evidence store. Only the
    single host writer publishes the admitted bytes, without rerunning hooks.
    """
    import os
    from tempfile import TemporaryDirectory
    from .store import Store

    with TemporaryDirectory(dir=store.root.parent, prefix=".completion-") as directory:
        batch = Store(directory, compact=store.compact)
        artifact = None
        if report is not None:
            circuit.check()
            artifact = batch.put(report)
            circuit.check()
            batch.event("attempt_finished", attempt_id=report["attempt_id"], report=artifact, status="passed")
        for kind, fields in announcements:
            circuit.check()
            batch.event(kind, **fields)
        rows = (batch.root / "events.jsonl").read_bytes()
        objects = list((batch.root / "objects").iterdir())
        if announcements:
            circuit.commit_success()
        else:
            circuit.check()  # A standalone attempt need not finish the task.
        for source in objects:
            target = store.root / "objects" / source.name
            try:
                os.link(source, target)
            except FileExistsError:
                if target.read_bytes() != source.read_bytes():
                    raise ValueError("Artifact integrity failure")
        with (store.root / "events.jsonl").open("ab") as journal:
            journal.write(rows)
            journal.flush()
            os.fsync(journal.fileno())
        announcements.clear()
        return artifact
