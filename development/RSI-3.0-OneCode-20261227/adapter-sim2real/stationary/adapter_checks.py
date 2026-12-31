"""Offline regression at the stationary grip boundary. The synthetic port cannot authorize a robot."""
from __future__ import annotations

from copy import deepcopy
import json
import sys

from checks import verify as original
sys.addaudithook(original.offline)
from bridge3.contracts import CHAIR, PROJECT, ROOT, SPECS, Contract, digest
from bridge3.ports import Memory
from checks.probes import capture, counts, PUSH
from checks.runner import fixture_session
from diagnose import (HAND, HERE, WINDOWS, analyze, encode, need, parse, review, sha,
                      validate_receipt)


def regression():
    folder = PROJECT / "adapter/evidence/v1"
    manifest = original.check_manifest(folder)
    inputs = original.check_inputs(folder)
    old = original.read(folder / "sources.json")
    new = original.source_files()
    handoff = PROJECT / "ADAPTER_HANDOFF.zh-CN.md"
    key = str(handoff.relative_to(ROOT))
    changes = [k for k in sorted(set(old) | set(new)) if old.get(k) != new.get(k)]
    need(changes == [key] and new[key] == "92f99b342cbc2492269f50c357883386e8c6f2965563260bae02529e1350c834",
         "source delta")
    lines = handoff.read_bytes().splitlines(keepends=True)
    need(old[key] == sha(b"".join(lines[:2] + lines[4:])) and b"SIMULATION_TO_ADAPTER" in lines[2],
         "handoff body changed")
    out = original.Output(None)
    units = original.unit_checks(out)
    matrices = original.safety_cases(out, {route: Contract(route) for route in SPECS})
    return dict(evidence=manifest, inputs=inputs, unit_tests=units, matrices=matrices,
                documentation_delta=dict(file=key, original=old[key], updated=new[key], inserted_lines=[3, 4]),
                original_source_check_passed=False, source_count=len(new))


def parser_checks():
    folder = ROOT / "data/hardware" / list(WINDOWS)[1]
    raw = (folder / "states.txt").read_bytes()
    rec = json.loads((folder / "receipt.json").read_bytes())
    err = (folder / "stderr.log").read_bytes()
    lanes = parse(raw, rec["started_ns"], rec["ended_ns"])
    tests = []

    def rejects(label, fn, expected):
        try:
            fn()
        except ValueError as ex:
            need(str(ex) == expected, (label, str(ex)))
        else:
            raise AssertionError(label)
        tests.append(label)

    rejects("bytes_changed", lambda: validate_receipt(rec, raw+b"\n", err), "unbound data")
    rejects("wrong_exit", lambda: validate_receipt(dict(rec, exit=0), raw, err), "unexpected terminal condition")
    rejects("physical_output", lambda: validate_receipt(dict(rec, physical_commands=1), raw, err), "scope")
    rejects("row_cut", lambda: parse(b"R 10 8 0 6 0", 0, 10), "channel layout")
    rejects("unknown_stream", lambda: parse(b"U 10 8 0 6", 0, 10), "row format")
    rejects("out_of_window", lambda: parse(b"L 20 8 0 6", 0, 10), "clock bounds or ordering")
    rows = deepcopy(lanes["B"][:3])
    rows[0][17] = "nan"
    rejects("nan", lambda: analyze("B", rows), "nonfinite state")

    for lane in ("B", "L", "R"):
        need(analyze(lane, [])["issues"] == ["no_samples"], "missing "+lane)
        tests.append("missing_"+lane)
    for label, field, val, issue in [
        ("crc", 8, "1", "crc"), ("conflict", 3, "1", "publisher_changed"),
        ("tick_reversed", 5, "1", "tick_regression"), ("flag", 20, "1", "device_flag"),
        ("source_reversed", 2, "1", "source_not_advancing"), ("mode", 7, "1", "mode_change_or_nonzero_pr")
    ]:
        rows = deepcopy(lanes["B"][:3])
        rows[1][field] = val
        need(issue in analyze("B", rows)["issues"], label)
        tests.append(label)
    rows = deepcopy(lanes["R"][:2])
    for dt in (HAND, HAND+1):
        rows[1][1] = str(int(rows[0][1])+dt)
        need(("dequeue_gap_over_40ms_reference" in analyze("R", rows)["issues"]) == (dt > HAND), "hand limit")
        tests.append("hand_ns_" + str(dt))
    return tests


def offline_case(contract, when):
    # Only one synthetic call in this exact session and frame is eligible for the memory port.
    expected = None
    confirmations = []

    def approve(scope):
        need(type(s.port) is Memory and s.scenario["robot_output"] is False, "physical port forbidden")
        need(not confirmations and scope["tool"] == "move_bimanual" and scope["sequence"] == 3
             and scope["program"] == contract.program.version and scope["session"] == s.session
             and scope["phase"] == "free" and scope["action_epoch"] == 0 and scope["frame"] == s.frame
             and scope["plan"]["sequence"] == 2 and scope["plan"]["argument"] == expected["plan_id"]
             and scope["request"] == digest(expected), "unexpected fixture scope")
        confirmations.append(1)
        if when == "during_confirmation":
            s.ready.fresh = False
        return digest(scope)

    s = fixture_session(contract, confirm=approve)
    if when == "initial":
        s.ready.fresh = False
        s.call("observe", mode="capture")
    else:
        capture(s)
        if when == "before_preview":
            s.ready.fresh = False
        proposal = s.call("preview_bimanual", observation_id=s.frame)
        if when != "before_preview":
            expected = dict(plan_id=proposal["plan_id"])
            if when == "before_move":
                s.ready.fresh = False
            if when == "after_submission":
                respond = s.port._respond

                def lose_feedback(request):
                    reply = respond(request)
                    s.ready.fresh = False
                    return reply
                s.port._respond = lose_feedback
            s.call("move_bimanual", **expected)
    event = s.journal[-1]
    visited = counts(s)
    if when == "nominal":
        need(event["kind"] == "executed" and s.route.phase == "grip" and s.stopped is None
             and not s.task_success() and len(confirmations) == 1, "simulated grip state")
        s.finish()
        need(s.stopped == "host_finished", "scope must end here")
    elif when == "after_submission":
        need(event["kind"] == "unknown" and event["dispatch"] == "unknown"
             and s.stopped and "stale_feedback" in s.stopped, "lost reply must lock")
    else:
        need(s.stopped == "stale_feedback" and event["kind"] == "locked"
             and not event["called"] and event["dispatch"] == "none", "missing state before submission")
    need(visited["mock_motion_entries"] == visited["actuator_services"] == int(when in ("nominal", "after_submission")),
         "motion count")
    need(visited["services"] == {"initial": 0, "before_preview": 1, "before_move": 2,
                                 "during_confirmation": 2, "after_submission": 3, "nominal": 3}[when], "service count")
    # Fault injection only. These requests must stay local even if the boolean is flipped back.
    s.ready.fresh = True
    for tool, args in [("move_bimanual", expected or {"plan_id": "stale"}), ("push_bimanual", PUSH),
                       ("observe", {"mode": "capture"})]:
        s.call(tool, **args)
        last = s.journal[-1]
        need(last["kind"] == "locked" and not last["called"] and counts(s) == visited,
             "implicit retry or scope extension")
    original.validate_journal(s.journal)
    return dict(terminal_kind=event["kind"], reason=event["reason"], dispatch=event["dispatch"],
                counts=visited, simulated_confirmations=len(confirmations), subsequent_calls_denied=3)


def main():
    windows = review()
    need(encode(windows) == (HERE / "windows.json").read_text(), "numeric review changed")
    failures = [w for w in windows["windows"] if w["missing"]]
    need(failures and all(w["missing"] == ["left"] for w in failures), "unsupported fixture mapping")
    regression_result = regression()
    tests = parser_checks()
    contract = Contract(CHAIR, public_run=PROJECT/"runs/r3-c0006-13316")
    need(contract.program.version == "3faeb4f2102b5526e245ec37fbd15fff66f450c8f046717df2ac52841662cc5a",
         "chair version changed")
    results = {}
    for key in ("nominal", "initial", "before_preview", "before_move", "during_confirmation", "after_submission"):
        n = 200 if key == "nominal" else len(failures)
        rows = [offline_case(contract, key) for _ in range(n)]
        need(all(x == rows[0] for x in rows), "unexpected nondeterminism")
        results[key] = dict(cases=n, **rows[0])
    need(not original.BLOCKED, "offline boundary")
    sys.stdout.write(encode(dict(schema="stationary-checks/1", v1=regression_result,
                                 receipt_tests=tests, program=contract.program.version,
                                 port="Memory only", scope="one grip tool call, no stand or push service",
                                 fault_mapping="missing left => synthetic fresh=False at the named boundary",
                                 receipt_inputs=[w["receipt_sha256"] for w in failures],
                                 cases=results, device_connections=0, physical_commands=0, hardware_ready=False,
                                 blocked_events=dict(original.BLOCKED))))


if __name__ == "__main__":
    main()
