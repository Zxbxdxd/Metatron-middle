"""Run original v2 cells against the new adapter, compare with host/RPC and adverse cases."""
from rsi_code.contracts import clone, digest
from bridge3.contracts import require
from checks.host import HostLedger
from checks.runner import execute
from checks.verify import validate_journal

from .binding import TASK, TOOLSET
from .custody import reconcile
from .ports import Fixture, Recording, MOTION, project
from .session import Session, refused

ORDER = ["observe","change_stance","observe","preview_bimanual","move_bimanual"]
PUBLIC = ("status","completed","physical_state_changed","physical_state_unknown","reason",
          "declined","dispatch","physics_advanced")


def fixture_rows(trial, case):
    rows = clone(trial.rows)
    for row in rows:
        row["output"] = project(row["output"], row["skill"], trial.frames)
    if case == "aligned":
        # The last three public replies are a branch fixture only, never a physical checkpoint.
        return rows[2:]
    if case == "support_missing":
        rows[0]["output"]["observation"]["robot"]["stationary_ready"] = False
    elif case == "old_hand_frame":
        rows[2]["output"]["observation"]["vision"]["registration_frames"]["right"] = (
            rows[0]["output"]["observation"]["vision"]["frame_id"])
    elif case == "unreachable":
        rows[3]["output"]["assessment"].update(feasible=False, issues=["right_wrist_unreachable"])
        rows[3]["output"].pop("plan_id")
    elif case == "preview_declined":
        rows[3]["output"] = refused("no_bimanual_candidate", rows[2]["output"]["observation"])
    elif case == "unstable":
        rows[4]["output"]["observation"]["task"]["success"] = False
    elif case == "ack_unknown":
        rows[4]["output"] = dict(status="unknown", completed=False, physical_state_unknown=True,
                                dispatch="unknown", observation=rows[3]["output"]["observation"])
    else:
        require(case in ("revoked", "nominal"), "unknown fixture")
    return rows


def evaluate(trial, case, *, journal=None):
    recorded = case in ("original", "occluded")
    port = Recording(trial) if recorded else Fixture(trial.program, fixture_rows(trial, case))
    reviewed = []

    def offline_scope(scope):
        """Fixture acknowledgement only. Never authorize an owner or an external port."""
        index = scope["sequence"]-1
        reference = trial.rows[index+(2 if case == "aligned" else 0)]
        require(type(port) in (Fixture,Recording) and scope["simulation_only"] and not scope["robot_output"]
                and scope["task"] == TASK and scope["tool_contract"] == TOOLSET
                and scope["program"] == trial.program.version and scope["session"] == session.session
                and scope["tool"] == reference["skill"] and scope["request"] == digest(reference["args"])
                and scope["phase"] == "free" and scope["frame"] == session.frames[-1]
                and scope["state"] == digest(session.observe())
                and scope["action_epoch"] == len(reviewed)
                and scope["issued_ns"] < scope["expires_ns"], "unexpected scope")
        if scope["tool"] == "move_bimanual":
            require(scope["plan"]["argument"] == reference["args"]["plan_id"]
                    and scope["plan"]["sequence"] == index and scope["plan"]["binding"] == scope["binding"]
                    and scope["plan"]["preview"] == session.journal[-1]["response_digest"], "wrong plan")
        else:
            require(scope["tool"] == "change_stance" and scope["plan"] is None, "unexpected action")
        reviewed.append(scope["tool"])
        return None if case == "revoked" and scope["tool"] == "move_bimanual" else digest(scope)

    session = Session(trial, port, confirm=offline_scope)
    try:
        host = execute(trial, session)
    finally:
        end = session.finish()
    events = session.journal
    validate_journal(events)
    if journal is not None:
        journal[case] = dict(session=session.session, task=TASK, case=case,source=port.source,
                             program=trial.program.version, reference=trial.info["run"],
                             clock="offline_monotonic_ns",physical_commands=0,device_connected=False,
                             events=clone(events),custody=end)
    calls = [e["tool"] for e in events]
    entered = [e["tool"] for e in events if e["scoped_service_entered"]]
    prefix = ORDER[2:] if case == "aligned" else ORDER
    require(calls == prefix[:len(calls)] and reviewed == [t for t in calls if t in MOTION]
            and entered == (reviewed[:-1] if case == "revoked" else reviewed)
            and host["exposures"] == calls.count("observe") and end["closed_to_calls"]
            and not session.plan and not end["device_commands"] and not end["release_requested"],
            "extra call or unaccounted admission")
    require((case in ("original","aligned")) == (host["status"] == "passed") == end["verified"],
            "host result inconsistent")
    last = events[-1]["reply"]
    failures = host["atomic_exceptions"]
    ctx = host["cells"][-1]["context"] or {}
    result = dict(offline_only=True, case=case, fixture=not recorded, backend_requests=calls,
                  device_commands=0, status=host["status"], failure=host["host_failure"],
                  outcome=host["cell_outcome"], preview_issues=ctx.get("preview_issues") if "outcome" in ctx else None,
                  exception=failures[-1]["exception"] if failures else None, terminal_phase=session.phase,
                  last_reply={k:last[k] for k in PUBLIC if k in last},
                  no_retry=calls.count("move_bimanual")<=1,
                  exit_or_release_requested=any(t not in ORDER for t in calls))
    evidence = dict(result=result, source=port.source, confirmation_checks=reviewed,
                    owner_followup=reconcile(session),
                    uncommitted_preview_issues=ctx.get("preview_issues") if "outcome" not in ctx else None,
                    simulated_motion_entries=entered, cache_reads=len(session.cache_reads),
                    exposure_count=host["exposures"], custody=end,
                    calls=[dict(sequence=e["sequence"], tool=e["tool"], service=e["service"],
                                unit=e["stage"]+"/"+e["cell"], kind=e["kind"], dispatch=e["dispatch"],
                                entered=e["called"], mock_approved=e["confirmed"],
                                request_sha256=e["request_digest"], reply_sha256=e["response_digest"],
                                raw_sha256=digest(e["raw"]) if "raw" in e else None,
                                observation_sha256=digest(e["reply"]["observation"]),
                                phase=e["phase"], action_epoch=e["epoch"], reason=e.get("reason"),
                                native_ack=e["native_ack"]) for e in events])
    if recorded:
        ledger = HostLedger(trial.receipt)
        require(all(p == trial.program.version for p in ledger.programs)
                and all(intent["worker_id"] == trial.info["episode"] for intent in ledger.intents)
                and len(calls) == len(trial.rows) and result["outcome"] == trial.info["outcome"]
                and all(digest(e["raw"]) == digest(r["output"]) for e,r in zip(events, trial.rows)),
                "archive/host mismatch")
        evidence.update(host_ledger=ledger.verify(events, host), original_time=ledger.wall_clock(),
                        host_cells_sha256=digest(host["cells"]), source_run=trial.info["run"])
    return evidence


def matrix(binding, *, journal=None):
    positive, negative = binding.trials
    results = {}
    for expected in binding.expectations:
        case = expected["case"]
        details = evaluate(positive, case, journal=journal)
        require(digest(details["result"]) == digest(expected), ("changed branch",case,details["result"]))
        results[case] = details
    require(len(results) == 8, "fixture coverage")
    results["occluded"] = evaluate(negative,"occluded",journal=journal)
    results["aligned"] = evaluate(positive,"aligned",journal=journal)
    require(not results["occluded"]["confirmation_checks"]
            and results["occluded"]["result"]["backend_requests"] == ["observe"]
            and results["aligned"]["result"]["backend_requests"] == ORDER[2:]
            and results["revoked"]["simulated_motion_entries"] == ["change_stance"]
            and results["ack_unknown"]["custody"]["uncertain"] and
            results["unstable"]["custody"]["original_owner_required"], "wrong boundary")
    return results


def source_equivalence(binding, matrix_results):
    """Check the delivered source document too, without impersonating an archived deployment."""
    from dataclasses import replace
    output = []
    for trial, case in zip(binding.trials,("original","occluded"),strict=True):
        source = replace(trial,program=binding.program)
        rows = fixture_rows(trial,"nominal")
        session = Session(source, Fixture(source.program, rows), confirm=digest)
        try:
            host = execute(source, session)
        finally:
            end = session.finish()
        validate_journal(session.journal)
        ledger = HostLedger(trial.receipt)
        recorded = matrix_results[case]
        require(digest(host["cells"]) == recorded["host_cells_sha256"]
                and digest(host["atomic"]) == digest(ledger.calls)
                and host["status"] == recorded["result"]["status"]
                and end["verified"] == trial.info["accepted"] and host["exposures"] == len(trial.frames),
                "source branch differs from bound program")
        output.append(dict(program=source.program.version, public_recording=trial.info["run"],
                           deployment=trial.program.version, public_calls_matched=len(host["atomic"]),
                           cell_contexts_matched=len(host["cells"]), result=host["status"],
                           fixture_only=True, physical_commands=0))
    return output


def check_journals(binding, runs, stored):
    """Reconcile a saved offline session without comparing its clock to another run."""
    seen = set()
    count = approvals = 0
    require(set(stored)==set(runs),"different replay cases")
    for label,run in runs.items():
        record = stored[label]
        trial = binding.trials[int(label=="occluded")]
        events = record["events"]
        validate_journal(events)
        require(record["session"] not in seen and record["case"]==label and record["task"]==TASK
                and record["source"]==run["source"] and record["program"]==trial.program.version
                and record["reference"]==trial.info["run"] and record["clock"]=="offline_monotonic_ns"
                and record["custody"]==run["custody"] and len(events)==len(run["calls"])
                and not record["device_connected"] and not record["physical_commands"],"journal identity")
        seen.add(record["session"])
        last = None
        for e,expected in zip(events,run["calls"],strict=True):
            count += 1
            require(e["tool"]==expected["tool"] and e["stage"]+"/"+e["cell"]==expected["unit"]
                    and e["request_digest"]==digest(e["request"])==expected["request_sha256"]
                    and e["response_digest"]==expected["reply_sha256"]
                    and e["dispatch"]==expected["dispatch"] and e["phase"]==expected["phase"]
                    and e["kind"]==expected["kind"] and e["called"] is expected["entered"]
                    and e["confirmed"] is expected["mock_approved"]
                    and e["native_ack"] is None and e["service"]==expected["service"]
                    and (digest(e["raw"]) if "raw" in e else None)==expected["raw_sha256"],
                    "different archived service event")
            if last:
                require((last["state_after"],last["frame_after"],last["epoch"],last["plan_after"]) ==
                        (e["state_before"],e["frame_before"],e["epoch_before"],e["plan_before"]),
                        "state continuity")
            if e["tool"] in MOTION:
                scope = e["approval_scope"]
                approvals += 1
                require(scope["session"]==record["session"] and scope["program"]==record["program"]
                        and scope["tool"]==e["tool"] and scope["state"]==e["state_before"]
                        and scope["frame"]==e["frame_before"] and scope["binding"]==e["binding_before"]
                        and scope["action_epoch"]==e["epoch_before"] and scope["plan"]==e["plan_before"]
                        and scope["request"]==e["request_digest"] and scope["tool_contract"]==TOOLSET
                        and scope["robot_output"] is False and scope["simulation_only"] is True
                        and e["t_ns"] <= scope["issued_ns"] < scope["expires_ns"], "wrong confirmation scope")
                if e["called"]:
                    require(scope["issued_ns"] <= e["submission_ns"] < scope["expires_ns"]
                            and e["confirmed"],"stale submission")
                if e["tool"]=="move_bimanual":
                    require(scope["plan"]["preview"]==last["response_digest"]
                            and scope["plan"]["argument"]==e["request"]["plan_id"]
                            and scope["plan"]["binding"]==scope["binding"] and e["plan_after"] is None,
                            "spent plan mismatch")
            last = e
        if record["custody"]["task_terminal"] or last["locked"]:
            require(not any(last["remaining"].values()),"terminal capacity")
    return dict(offline_sessions=len(seen),tool_attempts=count,mock_confirmation_reviews=approvals,
                receipt_clock="offline_monotonic_ns",device_commands=0)



def repeat_positive(binding, count=100):
    """Fresh v2 hosts and sessions, same public responses. No new trial or physical action."""
    seen = set()
    signature = None
    for iteration in range(count):
        stream = {}
        record = evaluate(binding.trials[0],"original",journal=stream)
        session = stream["original"]["session"]
        require(session not in seen and record["result"]["status"] == "passed"
                and record["result"]["backend_requests"]==ORDER
                and record["exposure_count"]==2
                and record["simulated_motion_entries"]==["change_stance","move_bimanual"]
                and record["custody"]["phase"]=="grip" and not record["custody"]["uncertain"],
                ("unexpected replay interruption",iteration))
        current = digest(record)
        if signature is None:
            signature = current
        require(signature == current, ("replay behavior changed",iteration))
        seen.add(session)
    return dict(source="one_archived_success_repeated_on_fresh_offline_hosts",
                program=binding.trials[0].program.version, reference=binding.trials[0].info["run"],
                comparable_signature=signature, unique_sessions=len(seen), recorded_response_sets=1,
                passed=count, host_exceptions=0, checked_tool_requests=count*len(ORDER),
                new_trials=0, field_interrupt_rate=None, physical_commands=0)

