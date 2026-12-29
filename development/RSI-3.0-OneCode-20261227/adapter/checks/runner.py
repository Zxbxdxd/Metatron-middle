"""Compare the unmodified guarded v2 programs on two fresh Toolkit endpoints."""
from __future__ import annotations

from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

from rsi_code.contracts import clone, digest
from rsi_code.executor import RpentExecutor
from rsi_code.experiment_access import guard_executor
from rsi_code.runner import Runner
from rsi_code.store import Store

from bridge3.contracts import CHAIR, OVEN, require
from bridge3.ports import Memory, Recording
from bridge3.session import Session, RouteExposureGuard
from test_contract import Offline, Toolkit, OvenFixture


class Reference(Offline):
    """Use the simulation team's original fixture backend without bridge code."""
    def __init__(self, contract, case):
        if contract.spec.name == CHAIR:
            fixture = Toolkit()
            fixture.accepted = case != "parking_failed"
            if case == "reposition":
                fixture.results["preview_bimanual"] = [
                    dict(status="declined", completed=True, declined=True, physics_advanced=True,
                         physical_state_changed=False, reason="no_candidate")]
            if case == "weak":
                fixture.weak[0] = True
            if case == "unregistered":
                fixture.arrival.update(registered=False, edge_projection_m=None)
            if case == "empty_fingers":
                fixture.robot["hands"]["left"]["encoder_rad"] = [.5]*6
            if case == "protection":
                fixture.results["push_bimanual"] = [
                    dict(status="attitude_protection", completed=False, physical_state_changed=True,
                         error="predicted_angle_protection")]
            if case == "unsettled":
                fixture.scene["guidance"].update(range_m=.7, xy_m=[.28, 0.])
                fixture.robot["dq_rad_s"][4] = .36
            if case == "navigation":
                fixture.scene.update(registered=False, guidance=dict(
                    source="partial_depth_navigation_only", xy_m=[.1, .14], yaw_rad=.2))
            if case == "offset":
                fixture.scene["edge_projection_m"] = [2.01, -.17]
        else:
            fixture = OvenFixture(None if case == "nominal" else case)
        super().__init__(contract.program, contract.api, fixture)
        self.trace = []
        self.cache_reads = []
        self._service = False
        self.stage = self.cell = None

    def observe(self):
        view = super().observe()
        if not self._service:
            self.cache_reads.append(dict(after=len(self.trace), stage=self.stage, cell=self.cell,
                                         observation=digest(view)))
        return view

    def call(self, name, **args):
        before = clone(args)
        self._service = True
        try:
            reply = super().call(name, **args)
        finally:
            self._service = False
        self.trace.append(dict(tool=name, request=before, reply=clone(reply),
                               stage=self.stage, cell=self.cell))
        return reply


def fixture_session(c, case="nominal", confirm=digest):
    direct = Reference(c, case)
    port = Memory(direct.observe(), lambda request: direct.call(request.tool, **request.arguments))
    return Session(c, port, confirm=confirm)


def execute(c, backend):
    """Only the published Toolkit is visible to the cell, on both paths."""
    locations = {cell["code"]: (stage["id"], cell["id"])
                 for stage in c.program.document["stages"] for cell in stage["cells"]}

    class LocatedExecutor(RpentExecutor):
        def run(self, code, robo, observation, context):
            backend.stage, backend.cell = locations[code]
            return super().run(code, robo, observation, context)

    with TemporaryDirectory(prefix="rsi3-offline-") as temp:
        folder = Path(temp)
        store = Store(folder / "results")
        runner = Runner(backend, guard_executor(LocatedExecutor(folder / "cells")), store)
        if isinstance(backend, Session):
            runner.exposure_guard = RouteExposureGuard(backend)
        try:
            report = runner.run(c.program, mode="frozen")
        finally:
            if isinstance(backend, Session):
                backend.finish()
        # A failed postcondition does not commit the cell's ctx to the stage.
        cells = [dict(unit=row["unit"], context=row["result"].get("context"),
                      branch=row["result"].get("branch"), exception=row["result"].get("exception"))
                 for row in store.events("cell_execution")]
        cell = cells[-1] if cells else {}
        ctx = cell.get("context") or {}
        atomic = [dict(name=e["name"], arguments=e["arguments"], response=e["response"])
                  for e in store.events("atomic_result")]
        errors = [dict(name=e["name"], exception=e.get("exception"))
                  for e in store.events("atomic_exception")]
        return dict(status=report["status"], host_failure=report.get("failure", {}).get("kind"),
                    cache_reads=clone(backend.cache_reads),
                    atomic=atomic, atomic_exceptions=errors,
                    host_details=report.get("failure", {}).get("details"),
                    cell_outcome=ctx.get("outcome"), cells=cells,
                    fixture_task=backend.observe().get("task"),
                    exposures=runner.exposure_guard.captures, timed_accepted=None)


def comparison(rows, result):
    calls, plans = [], []
    for row in rows:
        tool, args, reply = row["tool"], row["request"], row["reply"]
        calls.append(dict(tool=tool, unit=[row["stage"], row["cell"]], request=digest(args),
                          observation=digest(reply.get("observation")),
                          response=digest(reply)))
        if tool == "preview_bimanual":
            path = (reply.get("plan_id") if "segments" not in args else
                    args["segments"] if args.get("clearance_mode", "direct") == "direct"
                    else reply.get("clear_segments"))
            plans.append(dict(index=len(calls), approved_argument=digest(path),
                              assessment=digest(reply.get("assessment")),
                              registration=digest(reply.get("registration_bindings"))))
        if tool == "move_bimanual":
            plans.append(dict(index=len(calls), executed_argument=digest(
                args.get("plan_id", args.get("segments")))))
    return dict(calls=calls, plans=plans,
                branch=[dict(unit=c["unit"], context=digest(c["context"]), branch=c["branch"],
                             exception=c["exception"]) for c in result["cells"]],
                host=[result["status"], result["host_failure"], result["exposures"]])


def difference(reference, adapted):
    for part in ("calls", "plans", "branch", "host"):
        left, right = reference[part], adapted[part]
        for i, (a, b) in enumerate(zip(left, right)):
            if a != b:
                return dict(part=part, index=i, before=a, after=b)
        if len(left) != len(right):
            return dict(part=part, index=min(len(left), len(right)), sizes=[len(left), len(right)])
    return None


# Success means the two test doubles-Runner combinations took the expected
# branch. Neither fixture is an environment judge or a new simulation.
CASES = {
    CHAIR: {"nominal": "verified", "reposition": "verified", "weak": "verified",
            "navigation": "verified", "offset": "verified",
            "unregistered": "verified", "unsettled": "blocked", "parking_failed": "blocked",
            "empty_fingers": "blocked", "protection": "host_stop"},
    OVEN: {"nominal": "verified", "first_empty": "verified", "search": "verified",
           "alias_again": "blocked", "preview": "blocked", "empty_fingers": "blocked",
           "bearing": "verified", "ambiguous": "blocked", "rebound": "blocked",
           "blind": "blocked", "stalled": "blocked", "slip": "blocked",
           "shelf_missing": "blocked", "judge_failed": "blocked", "reopen": "blocked",
           "dropped": "blocked", "historical": "blocked", "stuck": "blocked",
           "fast": "blocked", "short_turn": "blocked", "wrist_error": "blocked",
           "unknown": "locked", "protection": "locked", "bad_binding": "locked"}
}


def compare_case(c, case):
    native = Reference(c, case)
    bridge = fixture_session(c, case)
    a = execute(c, native)
    b = execute(c, bridge)
    left, right = comparison(native.trace, a), comparison(bridge.journal, b)
    expected = CASES[c.spec.name][case]
    status = (b["cell_outcome"] or {}).get("status", "host_stop")
    first = difference(left, right)
    kinds = Counter(e["kind"] for e in bridge.journal)
    passed = (expected == status and b["status"] == a["status"] ==
              ("passed" if expected == "verified" else "failed"))
    # Every field from the service must survive. On two explicitly incomplete
    # endpoints the lock adds metadata. It must not change any program decision.
    service = [dict(e, reply=e["raw"]) for e in bridge.journal]
    service_equal = (comparison(service, b)["calls"] == left["calls"])
    additions = []
    for e in bridge.journal:
        if e["raw"] != e["reply"]:
            require(e["raw"] is not None and all(k in e["reply"] and e["reply"][k] == v
                                                for k, v in e["raw"].items()), "service field replaced")
            extra = {k: v for k, v in e["reply"].items() if k not in e["raw"]}
            require(case in {"bad_binding", "protection"} and e["locked"]
                    and extra.get("physical_state_unknown") is True
                    and set(extra) <= {"physical_state_unknown", "outcome"}, "unexpected annotation")
            additions.append(dict(sequence=e["sequence"], fields=extra))
    branch_equal = all(left[k] == right[k] for k in ("plans", "branch", "host"))
    cache_equal = a["cache_reads"] == b["cache_reads"]
    passed = (passed and service_equal and branch_equal and cache_equal
              and a["fixture_task"] == b["fixture_task"])
    return dict(case=case, passed=passed, expected=expected, count=len(bridge.journal),
                status=status, first_difference=first, service_equal=service_equal,
                branch_equal=branch_equal, annotations=additions, cache_equal=cache_equal,
                cache_count=len(a["cache_reads"]),
                left=left, right=right, direct=a, adapted=b, kinds=dict(kinds),
                journal=bridge.journal, reference=native.trace)


def recorded_prefix(c, rgb_frames=None):
    port = Recording(c.spec, c.archive_rows(), rgb_frames=rgb_frames)
    session = Session(c, port, confirm=digest)
    outcome = execute(c, session)
    event = session.journal[-1]
    require(event["kind"] == "boundary" and port.index == len(session.journal) - 1,
            "missing first request difference")
    require(all(digest(r["output"]) == e["worker_digest"]
                for r, e in zip(port.rows, session.journal[:-1])), "prefix response changed")
    return dict(common_calls=port.index, difference=event["divergence"],
                host=outcome, journal=session.journal,
                cause="program_stance_choice", next_archive_consumed=False)

