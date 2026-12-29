"""One offline entry for contract, program, input, fault and archive checks."""
from __future__ import annotations

import argparse
from collections import Counter
import io
import json
import os
from pathlib import Path
import sys
from time import monotonic_ns
import unittest

BLOCKED = Counter()


def offline(event, args):
    """Extra process-local guard for the verification script, never installed on import."""
    if event in {"socket.connect", "socket.bind", "socket.sendto", "socket.sendmsg",
                 "socket.getaddrinfo", "subprocess.Popen", "os.exec", "os.system", "os.posix_spawn"}:
        BLOCKED[event] += 1
        raise PermissionError("offline check rejected " + event)
    if event == "open" and isinstance(args[0], (str,bytes)):
        name = os.fsdecode(args[0])
        if name.startswith("/dev/") and name not in ("/dev/null", "/dev/urandom", "/dev/random"):
            BLOCKED["device_open"] += 1
            raise PermissionError("no device files")


if __name__ == "__main__":
    sys.addaudithook(offline)

import numpy as np
from bridge3.contracts import CHAIR, OVEN, PROJECT, ROOT, SPECS, Contract, digest, read, require, sha
from bridge3.native import arrays, inspect, tick_view
from .control_cases import control_cases, reference_trace
from .evidence import Output, check_inputs, check_manifest, source_files
from .history import (CLOSED, INTERRUPTED, additional_closed, contract_report, replay_closed,
                      replay_interrupted, replay_legacy)
from .probes import binding_matrix, provenance_matrix, fault_matrix, boundaries, refusal_matrix
from .runner import CASES, compare_case, recorded_prefix


def unit_checks(out):
    buf = io.StringIO()
    suite = unittest.defaultTestLoader.loadTestsFromName("checks.test_adapter")
    result = unittest.TextTestRunner(stream=buf, verbosity=2).run(suite)
    require(result.wasSuccessful() and not result.skipped and result.testsRun > 0, buf.getvalue())
    out.save("unit.json", dict(tests=result.testsRun, transcript=buf.getvalue()))
    return result.testsRun


def validate_journal(events):
    last = 0
    for seq, event in enumerate(events,1):
        require(event["sequence"] == seq and event["t_ns"] >= last and
                event["end_ns"] >= event["t_ns"] and not event["device_connected"]
                and event["physical_commands"] == 0 and digest(event["reply"]) == event["response_digest"],
                "call ledger mismatch")
        if event["called"]:
            require(event["submission_ns"] >= event["t_ns"] and
                    event.get("return_ns",event["end_ns"]) >= event["submission_ns"] and
                    event["end_ns"] >= event.get("return_ns",0), "clock interval mismatch")
        if event["scoped_service_entered"]:
            require(event["confirmed"] is True and event["approval_scope"]["sequence"] == seq
                    and event["approval_scope"]["request"] == event["request_digest"],
                    "unconfirmed service")
        last = event["end_ns"]


def native_details(out, key, summary, folder, release_folder):
    release = read(release_folder / "release.json")
    native, ticks = inspect(folder, release, summary["model"])
    out.arrays("ticks/" + key + ".npz", ticks)
    out.save("ticks/" + key + ".json", native)
    out.raw("raw/" + key + ".json.gz", folder / "tools.json")
    summary["control"] = {k:v for k,v in native.items() if k not in ("examples", "phase_changes","controller")}
    out.save("archives/" + key + ".json", summary)
    return dict(run=key, route=summary["route"], records=summary.get("public_rows_equal",
                                                                    summary.get("worker_records")),
                rpc_confirmed=summary["host_ledger"]["rpc_verified"],
                verified_files=summary["verified"]["files_verified"], frames=len(summary["frames"]),
                classification=summary["source_kind"], task_outcome=summary.get("outcome"),
                original_acceptance=summary.get("original_report",{}).get("accepted"),
                original_timed_accepted=summary.get("original_report",{}).get("timed_accepted"),
                ticks=native["ticks"], committed=native["committed"], partial=native["terminal_substeps"],
                substeps=native["substeps"], limits=native["limited_packets"],
                per_side_feedback=native["per_side_feedback_rows"], phase_changes=native["changes"])


def archival(out, contracts, closed):
    table = []
    captures = {}
    for name, c in contracts.items():
        result, journal = replay_legacy(c)
        validate_journal(journal)
        key = c.spec.job
        captures[name] = {f["id"]:f["frame_s"] for f in result["frames"]}
        out.save("journal/" + key + ".json.gz",journal)
        table.append(native_details(out,key,result,c.spec.receipt,c.spec.release))
    for group, replay in ((closed,replay_closed),(INTERRUPTED,replay_interrupted)):
        for run, pinned in group.items():
            summary, evidence = replay(run,pinned)
            validate_journal(evidence["journal"])
            out.save("journal/" + run + ".json.gz", evidence)
            folder = PROJECT / "runs" / run
            table.append(native_details(out,run,summary,folder/"job/receipt",folder))
    return table, captures


def path_time(events):
    blocks, hold = [], []
    for e in events:
        if e["tool"] == "move_bimanual" and "segments" in e["request"]:
            seg = e["request"]["segments"]
            blocks.append(dict(sequence=e["sequence"], count=len(seg),
                               seconds=round(sum(s["seconds"] for s in seg),6)))
        if e["tool"] == "hold":
            hold.append(e["request"]["seconds"])
    total = round(sum(m["seconds"] for m in blocks)+sum(hold),6)
    demo = read(SPECS[OVEN].release / "release.json")["demo"][OVEN]["time"] if blocks else None
    return dict(segment_blocks=blocks, hold_s=hold, known_requested_s=total,
                soft_demo_s=demo, requested_minus_demo_s=round(total-demo,6) if blocks else None,
                actual_physical_time_s=None, timed_accepted=None)


def run_programs(out, contracts, label, cameras):
    results = {}
    for name, c in contracts.items():
        prefix = "programs/" + label + "/" + name + "/"
        out.save(prefix+"onecode.json",c.program.document)
        out.save(prefix+"tools.json",c.api)
        first = recorded_prefix(c,cameras[name])
        validate_journal(first["journal"])
        out.save(prefix+"first_difference.json.gz",first)
        branch = []
        timing = None
        for case in CASES[name]:
            x = compare_case(c,case)
            require(x["passed"],(name,case,x["status"],x["first_difference"],x["service_equal"],
                                 x["cache_equal"],x["branch_equal"]))
            validate_journal(x["journal"])
            if case == "nominal":
                timing = path_time(x["journal"])
            out.save(prefix+case+".json.gz",x)
            call = x["adapted"]
            branch.append(dict(case=case, expectations_met=x["passed"], calls=x["count"],
                               status=x["status"], outcome=call["cell_outcome"], host=call["status"],
                               host_failure=call["host_failure"], exposures=call["exposures"],
                               previews=sum(e["tool"]=="preview_bimanual" for e in x["journal"]),
                               moves=sum(e["tool"]=="move_bimanual" for e in x["journal"]),
                               cache_reads=x["cache_count"], cache_equal=x["cache_equal"],
                               service_equal=x["service_equal"], branch_equal=x["branch_equal"],
                               first_public_difference=x["first_difference"], additions=x["annotations"]))
        detail = dict(program=c.program.version, cell_sha256=c.cell_sha256,
                      contract=c.spec.tool_contract, cases=len(branch),
                      calls=sum(r["calls"] for r in branch), matched=sum(r["expectations_met"] for r in branch),
                      exposures=sum(r["exposures"] for r in branch),
                      previews=sum(r["previews"] for r in branch), moves=sum(r["moves"] for r in branch),
                      cache_reads=sum(r["cache_reads"] for r in branch),
                      outcome_counts=dict(Counter(r["status"] for r in branch)),
                      annotated=sum(bool(r["additions"]) for r in branch),
                      legacy_common_calls=first["common_calls"], legacy_first_difference=first["difference"],
                      nominal=branch[0], timing=timing)
        out.save(prefix+"cases.json",dict(summary=detail, cases=branch))
        results[name] = detail
        print(label,name,c.program.version[:12],len(branch),"paired cases",detail["calls"],"calls",flush=True)
    return results


def totals(summary):
    streams = summary["archives"]
    table = {}
    for name in SPECS:
        versions = [batch[name] for batch in summary["programs"].values() if name in batch]
        require(len(versions) == len({s["program"] for s in versions}), "repeated program in comparison")
        totals = {key: sum(s[key] for s in versions) for key in
                  ("calls", "cache_reads", "previews", "moves", "exposures", "cases", "matched", "annotated")}
        require(totals["cases"] == totals["matched"], "incomplete paired cases")
        table[name] = dict(versions=len(versions), **totals)
    cases = {kind: [s for s in streams if s["classification"] == kind]
             for kind in ("old_request_stream", "closed_simulation", "interrupted")}
    def aggregate(items):
        return {k:sum(s[k] for s in items) for k in
                ("records", "rpc_confirmed", "verified_files", "frames", "ticks", "committed",
                 "partial", "substeps", "limits", "per_side_feedback", "phase_changes")}
    return dict(paired=table, archive_groups={k:dict(count=len(v), **aggregate(v)) for k,v in cases.items()},
                recorded=aggregate(streams))


def safety_cases(out, contracts):
    result = {}
    for fn in (binding_matrix,provenance_matrix,fault_matrix,boundaries,refusal_matrix):
        rows = fn(contracts)
        require(len({r["case"] for r in rows}) == len(rows), "unidentified case")
        out.save("faults/"+fn.__name__+".json.gz",rows)
        index = []
        for r in rows:
            event = r.get("last") or r["fault"]
            index.append(dict(name=r["case"], kind=event["kind"], reason=event["reason"],
                              locked=event["locked"], before=r.get("before"), after=r.get("after"),
                              final=r.get("final"), allowed_first=r.get("allowed_first"),
                              service_called=event["called"], exposure=event["capture"],
                              dispatch=event["dispatch"], physical_commands=event["physical_commands"]))
        out.save("faults/"+fn.__name__+".json",index)
        result[fn.__name__] = len(rows)
    for name in contracts:
        x = control_cases(name)
        out.save("control/"+name+".json.gz",x)
        out.save("control/"+name+".json",dict(
            transition=x["transition"],nominal=[r["result"] for r in x["nominal"]],
            limited=x["limited"]["result"],
            faults=[{k:v for k,v in r.items() if k!="mutation"} for r in x["faults"]]))
        result["control_"+name] = len(x["faults"])
    out.save("control/legacy_inspector.json", reference_trace())
    return result


def single_tick(key, index):
    old = {s.job:s for s in SPECS.values()}
    if key in old:
        folder, pin = old[key].receipt, old[key].archive
    else:
        pin = {**CLOSED,**INTERRUPTED}[key]
        folder = PROJECT / "runs" / key / "job/receipt"
    require(sha(folder / "closed.json") == pin, "unknown receipt")
    hashes = read(folder/"closed.json")["files"]
    for filename in ("native-control.npz","trajectory.npz"):
        require(sha(folder/filename) == hashes[filename], "numeric trace changed")
    print(json.dumps(tick_view(arrays(folder),int(index)), indent=2, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--check", type=Path, metavar="EVIDENCE", help="verify recorded output checksums")
    action.add_argument("--record", type=Path, metavar="NEW_DIRECTORY", help="also write evidence to a fresh path")
    action.add_argument("--tick", nargs=2, metavar=("RUN","INDEX"), help="inspect one source tick (zero-based)")
    action.add_argument("--case", nargs=2, metavar=("ROUTE","CASE"), help="one paired fixture comparison")
    action.add_argument("--quick", action="store_true", help="unit and fault matrices only")
    parser.add_argument("--also-current", action="store_true", help="also compare the mutable workspace candidates")
    parser.add_argument("--include-run", action="append", default=[], metavar="RUN",
                        help="also compare an already closed, named 3.0 development run (repeatable)")
    args = parser.parse_args()
    if args.include_run and (args.quick or args.case or args.tick or args.check):
        parser.error("--include-run requires a full comparison")
    if args.also_current and (args.quick or args.tick or args.check):
        parser.error("--also-current requires a full comparison or --case")
    if args.check:
        checks = check_manifest(args.check)
        old = read(args.check / "sources.json")
        current = source_files()
        changed = sorted(k for k in set(current)|set(old) if current.get(k) != old.get(k))
        print(json.dumps(dict(evidence=checks, originals=check_inputs(args.check),
                              changed_source_files=changed), indent=2))
        require(not changed, "source differs from evidence")
        return
    if args.tick:
        return single_tick(*args.tick)
    if args.case:
        name, case = args.case
        require(name in CASES and case in CASES[name], "unknown fixture")
        c = Contract(name,current=args.also_current)
        x = compare_case(c,case)
        print(json.dumps(dict(version=c.program.version, passed=x["passed"],
                              outcome=x["adapted"]["cell_outcome"], host_failure=x["adapted"]["host_failure"],
                              first_difference=x["first_difference"], public_calls=[
                                  {k:e[k] for k in ("tool","kind","stage","cell","request","dispatch","capture")}
                                  for e in x["journal"]]),ensure_ascii=False,indent=2))
        require(x["passed"], "unexpected outcome")
        return
    out = Output(args.record)
    started = monotonic_ns()
    files = source_files()
    require(files[str((PROJECT/"ADAPTER_HANDOFF.zh-CN.md").relative_to(ROOT))] ==
            "1bbaac277e14c8c83e36bc528c47be5331d7241b781c4ae9463718e296d23852", "handoff changed")
    out.save("sources.json", files)
    contracts = {n:Contract(n) for n in SPECS}
    out.save("contracts.json",{name:contract_report(c) for name,c in contracts.items()})
    summary = dict(schema="rsi3-offline-adapter-checks/1", unit_tests=unit_checks(out),
                   checks=safety_cases(out,contracts))
    print("unit",summary["unit_tests"],"matrix",summary["checks"],flush=True)
    if not args.quick:
        extra = {run:additional_closed(run) for run in args.include_run if run not in CLOSED}
        closed = {**CLOSED, **extra}
        archives, captures = archival(out,contracts,closed)
        summary.update(archives=archives, programs={}, additional_closed_inputs=extra)
        print("verified",len(archives),"archives",sum(a["ticks"] for a in archives),"ticks",flush=True)
        groups = {"handoff":{n:Contract(n,original=True) for n in SPECS},"pinned":contracts,
                  "supplement":{OVEN:Contract(OVEN,supplement=True)}}
        # Exercise each distinct public candidate represented in the bound
        # recordings once. Repeated runs on another layout are separate in
        # archives, but are not additional fixture evidence.
        versions = {c.program.version for batch in groups.values() for c in batch.values()}
        for run in sorted(closed):
            path = PROJECT / "runs" / run
            binding = read(path/"binding.json")
            if binding["program"] not in versions:
                name = binding["task"]
                groups[run.split("-")[1]] = {name:Contract(name,public_run=path)}
                versions.add(binding["program"])
        if args.also_current:
            current = {n:Contract(n,current=True) for n in SPECS}
            summary["workspace_inputs"] = {n:c.program.version for n,c in current.items()}
            groups["workspace"] = {n:c for n,c in current.items() if c.program.version not in versions}
        for label,batch in groups.items():
            summary["programs"][label] = run_programs(out,batch,label,captures)
        if args.also_current:
            summary["workspace_changed_during_replay"] = [
                n for n,c in current.items() if c.program.document != read(c.program_file)
                or c.cell_sha256 != sha(c.source_file)]
        summary["totals"] = totals(summary)
    require(files == source_files(), "source file changed during verification")
    summary.update(python=sys.version.split()[0], numpy=np.__version__,
                   elapsed_verification_s=round((monotonic_ns()-started)/1e9,3),
                   offline=dict(ports=["Memory","Recording"], blocked_python_operations=dict(BLOCKED),
                                new_simulations=0, robot_connections=0, physical_commands=0,
                                model_invocations=0, real_camera_exposures=0, new_acceptance=None,
                                admission="offline_only", driver=None, live_binding=None))
    require(not BLOCKED, ("prohibited operation attempted",dict(BLOCKED)))
    out.save("summary.json",summary)
    evidence = out.seal_files()
    print("offline checks passed, real connections 0, physical commands 0",flush=True)
    if evidence:
        print(out.root, evidence)


if __name__ == "__main__":
    main()
