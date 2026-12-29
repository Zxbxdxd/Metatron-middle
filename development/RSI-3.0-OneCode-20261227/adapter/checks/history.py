"""Read-only A4 comparisons. A recording is never used to answer a different request."""
from __future__ import annotations

from collections import Counter
from hashlib import sha256
import json
import re

import numpy as np
from rsi_code.contracts import digest
from rsi_middle_adapter.routes.r08 import r08_api

from bridge3.contracts import (CAMERA, CHAIR, OVEN, PROJECT, ROOT, Contract, Program,
                               read, require, sha)
from bridge3.ports import METHODS, Recording
from bridge3.session import Session
from .runner import execute
from .host import HostLedger
from .transcript import Transcript


LEGACY = ROOT / "tmp/baseline2-20261226-1652/adapter"
# First six recorded development runs per task, including the c0006 parking pass. An interrupted
# recording is a separate case and does not have an original task outcome.
CLOSED = {
    "r3-c0001-13314": "08c47681f3f8b9d3e8f3ea24413128361c793129ed4ca548e712c042ce33a7a4",
    "r3-c0002-13314": "18d4afdef6a2786a89d99e2e458bf537a5c26faf5a0da5987eeafe1bb993b186",
    "r3-c0004-13316": "05f1300bf700021a1df9fded9c1f387571b68edca23f6fe030f8da670c97d6b2",
    "r3-c0005-13316": "b0bdf616e554ca868f1360f585767afdb8e3902a89591df5b4a055fb9e4070c5",
    "r3-c0006-13316": "f03c112cafa070ebe1a344e288f81918b75ef75396fe9dced13024a6042eecb2",
    "r3-m0001-17203": "3a8232d186a8ed50fb09a6ebd6cee40911e1ebcfaaa1abd29a76162edd538af3",
    "r3-m0002-17203": "360caac2dcade7f47aca67d206bdb0cedb994c86e1bcf8c96312fb338ded310d",
    "r3-m0003-17203": "5579f31c0a88c21c99b12ddf1dc2946e79c9914c6a0a6a13e0a161eb105ebf96",
    "r3-m0004-17203": "bc510d84107818a39d078874fa8b57aab1350e9d2bfffd2c3fdd43b6586a804a",
    "r3-m0005-17203": "dc0801de61f163bca1efa575b590bf307e2120e06c79f1da2ed8649bcfd9cdf4",
    "r3-m0006-17203": "528fca42c9fd880bcb6648cabd9a616ec87aa343f6e56d486e4a8f717482efd1",
}
INTERRUPTED = {"r3-c0003-13314": "cb2a321c63609117ed0e28c219a2f7c66112767872aebe7b0d1e94eb29205b17"}


def additional_closed(run):
    """Select one already finished 3.0 recording, never a launcher or a workspace path."""
    require(re.fullmatch(r"r3-[cm][0-9]{4}-[0-9]+", run), "invalid 3.0 archive id")
    d = PROJECT / "runs" / run
    require(d.resolve() == d and (d/"scope-closed.json").is_file()
            and (d/"offline-audit.json").is_file() and (d/"job/report.json").is_file(),
            "full closed archive required")
    audit = read(d/"offline-audit.json")
    require(audit["run"] == run and audit["classification"] != "interrupted"
            and audit["task"] == (CHAIR if run.startswith("r3-c") else OVEN), "run identity")
    index = d/"job/receipt/closed.json"
    require(index.resolve() == index, "unexpected record path")
    pin = sha(index)
    require(pin == CLOSED.get(run,pin), "known archive changed")
    return pin


def rel(path):
    return str(path.relative_to(ROOT))


def deployment(path, c):
    # Compare the original program, local deployment, bound controller and
    # runtime identity. Never instantiate a launcher or use its permissions.
    b = read(path/"binding.json")
    closure = read(path/"scope-closed.json")
    scope, = closure["scoped_authorizations"]
    require(closure["experiments_paused"] is True and scope["enabled"] is False
            and all(scope.get(k) == v for k, v in b.items()), "scope is not closed for this deployment")
    request = read(path/"job/request.json")
    runtime = read(path/"job/runtime-config.json")
    release = read(path/"release.json")
    base = read(c.spec.release/"release.json")
    inventory = read(c.spec.base/"deploy/inventory.json")
    deps = c.program.dependencies
    require(b["run"] == request["run"] == path.name and b["seed"] == request["seed"]
            and b["task"] == request["task"] == c.spec.name
            and b["source"] == request["source"] == c.spec.version
            and b["owner"] == deps["owner"] and b["pool"] == release["pool"]
            and b["release_sha"] == request["source_sha256"] == deps["controller"]
            and b["original"] == sha(c.spec.release/"release.json")
            and b["assembly"] == sha(path/"onecode.py") and b["launcher"] == sha(path/"trial.py")
            and runtime["identity"] == deps and runtime["program"] == c.program.version
            and runtime["original"] == request["candidate_original"] == b["program"]
            and request["model_sha"] == deps["model_sha256"]
            and b["simulation_only"] is True and all(b[k] is False for k in
                ("model","model_api","restore","scene_truth","robot_output","automatic_dispatch")),
            "deployment identity")
    doc = read(c.program_file)
    doc["dependencies"]["controller"] = b["original"]
    original = (json.dumps(doc,ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False)+"\n").encode()
    require(b["program_file"] == sha256(original).hexdigest() and Program(doc).version == b["program"],
            "original candidate bytes")
    allowed = {"worker_env.sh","frame.sh","entry.py"}
    if c.spec.name == OVEN:
        allowed.add("rsi_oven2/__init__.py")
    require(set(b["changes"]) == allowed, "unexpected deployment edits")
    # Hash the expected pool-literal rebind in memory, without writing or executing it.
    for filename, change in b["changes"].items():
        current = c.spec.release if filename != "worker_env.sh" else c.spec.base/"deploy"
        index = base["files"] if filename != "worker_env.sh" else inventory
        blob = (current/filename).read_bytes()
        name = base["pool"].encode()
        require(blob.count(name) == 1 and index[filename] == sha256(blob).hexdigest() == change["before"]
                and sha256(blob.replace(name,b["pool"].encode())).hexdigest() == change["after"],
                "more than a pool change")
        index[filename] = change["after"]
    base.update(pool=b["pool"], inventory=sha(path/"inventory.json"))
    require(base == release and inventory == read(path/"inventory.json"), "unexpected release delta")
    return dict(binding=sha(path/"binding.json"), scope_closed=sha(path/"scope-closed.json"),
                runtime=sha(path/"job/runtime-config.json"), request=sha(path/"job/request.json"),
                inventory=base["inventory"], original=b["program"], run_program=c.program.version,
                release=deps["controller"], contract=deps["tool_contract"], owner=deps["owner"],
                source_sha256=sha(c.source_file), pool=b["pool"], pool_edits=sorted(allowed),
                simulation_only=True, robot_output=False)


def contract_report(c):
    spec = c.spec
    release = read(spec.release / "release.json")
    require(set(METHODS[spec.name].values()) == set(c.api), "unrouted methods")
    if spec.name == CHAIR:
        old = exported = r08_api()
        old_task = CHAIR
    else:
        old = read(LEGACY / "rsi_middle_adapter/routes/oven2_api.json")["tools"]
        exported = {key: {k: v[k] for k in ("description", "parameters")} for key, v in old.items()}
        recorded = read(LEGACY / "evidence/oven2-route-replay.json")["schema_check"]
        require(digest(exported) == recorded["api_digest"], "wrong legacy API")
        old_task = OVEN
    require(digest(old) == spec.tool_contract, "public schema drift")
    diff = {}
    for name, tool in c.api.items():
        p = tool["parameters"]
        diff[name] = dict(required=p.get("required", []), optional=sorted(set(p["properties"]) -
                                                                      set(p.get("required", []))),
                          parameters_sha256=digest(p), same_arguments=exported[name]["parameters"] == p,
                          previously_omitted=sorted(set(tool) - set(exported[name])),
                          service=next(k for k, v in METHODS[spec.name].items() if v == name))
    old_hosts = read(LEGACY / "evidence/r08-replay-rebind.json")["changed_host_pins"]
    drift = {k: dict(**v, workspace=sha(ROOT / v["path"])) for k, v in old_hosts.items()}
    return dict(selector=spec.name, task_id=spec.task, previous_route_label=old_task,
                pool=release["pool"], version=release["version"], release=rel(spec.release),
                candidate=c.program.version, initial_candidate=spec.initial_program,
                program_file=sha(c.program_file) if c.program_file else None, cell_file=sha(c.source_file),
                dependencies=c.program.dependencies, control=release["control"], budgets=spec.budgets,
                camera_profile=CAMERA, legacy_public_digest=digest(exported),
                complete_tool_contract=digest(c.api), diff=diff,
                legacy_host_rebinding=drift if spec.name == CHAIR else None,
                simulation_only=True, robot_output=False)


def verify_receipt(folder, pinned, release):
    index = folder / "closed.json"
    require(sha(index) == pinned, "archive manifest differs: " + rel(index))
    closed = read(index)
    for filename, expected in closed["files"].items():
        f = folder / filename
        require(f.resolve().is_relative_to(folder.resolve()) and f.is_file()
                and sha(f) == expected, "receipt file differs: " + filename)
    changes = {}
    for module, row in read(folder / "control-imports.json").items():
        base = "/" + release["pool"] + "/sources/" + release["version"] + "/"
        require(base in row["path"], "source release mismatch")
        filename = row["path"].split(base, 1)[1]
        require(release["files"].get(filename) == row["sha256"], "unmatched control import " + module)
        path = ROOT / "src" / filename
        current = sha(path) if path.is_file() else None
        changes[filename] = dict(bound=row["sha256"], workspace_src=current,
                                 comparison="absent_in_src" if current is None else
                                 "same" if current == row["sha256"] else "different")
    return dict(folder=rel(folder), closed_sha256=pinned, episode=closed["episode"],
                files_verified=len(closed["files"]), tool_file_sha256=closed["files"]["tools.json"],
                import_count=len(changes), imports=changes,
                src_comparison=dict(Counter(e["comparison"] for e in changes.values())))


def frames(folder, name, rows):
    observed = read(folder / "observations.json")
    calls = [(i, r) for i, r in enumerate(rows, 1) if r["skill"] == "observe"]
    require(len(observed) == len(calls), "shutter accounting mismatch")
    audited = []
    last = -1
    for view, (i, call) in zip(observed, calls):
        loc = folder / "frames" / view["phase"]
        cam = read(loc / "camera.json")
        clock = read(loc / "timing.json")
        v = call["output"]["observation"]["vision"]
        require(cam["profile_sha256"] == CAMERA and cam["calibration_qualified"] is False
                and cam["orientation"] == "upright" and cam["missing_depth"] == 0.
                and cam["depth_registration"] == "left_to_rgb_zbuffer"
                and (cam["width"], cam["height"]) == (1088, 1920)
                and tuple(cam["depth_source"][k] for k in ("width", "height")) == (544, 640)
                and cam["depth_unit"] == "metre", "camera profile")
        require(sha(loc / "rgb.png") == clock["rgb.png"] and sha(loc / "depth.npz") == clock["depth.npz"],
                "RGB-D pair")
        with np.load(loc / "depth.npz", allow_pickle=False) as data:
            z = data["z"]
        require(z.shape == (1920, 1088), "registered depth shape")
        missing = int(np.count_nonzero((z <= 0.) | ~np.isfinite(z)))
        frame_id = clock["rgb.png"] if name == CHAIR else sha(loc / "camera.json")[:24]
        require(view["frame"] == frame_id == v["frame_id"] and v == view["observation"]
                and view["action_count"] > last and v["calibration_qualified"] is False
                and abs(v["frame_time_s"] - cam["time_s"]) < 1e-7, "frame provenance")
        last = view["action_count"]
        audited.append(dict(sequence=i, phase=view["phase"], id=frame_id, action_count=last,
                            frame_s=v["frame_time_s"], camera_s=cam["time_s"], depth_missing=missing,
                            rgb_sha256=clock["rgb.png"], depth_sha256=clock["depth.npz"],
                            service_s=clock["total_s"], hardware_sync=None, qualified=False))
    return audited


def costs(folder, rows):
    groups = dict(observe="perception", hold="hold", change_stance="stance", move_bimanual="execution",
                  release_bimanual="execution", fine_translation="execution", push_bimanual="execution")
    costs, wall = Counter(), Counter()
    last = None
    for r in rows:
        start, stop = r["start_s"], r["end_s"]
        require(start <= stop and (last is None or start >= last - 1e-7)
                and abs(stop-start-r["output"]["elapsed_s"]) < 1e-6, "public clock")
        costs[groups.get(r["skill"], "planning")] += stop - start
        last = stop
    for r in read(folder / "timing.json"):
        require(r["ticks"]*20_000_000 == r["advanced_ns"], "timing ticks")
        wall[r["operation"]] += r["wall_ns"]
    return dict(public_intervals_s=dict(costs), public_total_s=sum(costs.values()),
                between_calls_s=last - rows[0]["start_s"] - sum(costs.values()),
                recorded_compute_wall_s={k: v/1e9 for k, v in wall.items()},
                transport_only_s=None, compute_may_overlap_public_intervals=True)


def summarize(folder, c, rows, session, release, pinned, audit_frames, host=None):
    report = read(folder.parent / "report.json")
    result = read(folder / "result.json")
    require(result["simulation_only"] is True and result["robot_output"] is False and
            result["tilt"]["limit_deg"] == 20.0 and report["robot_output"] is False, "unexpected deployment")
    ordered = session.journal
    require(len(rows) == len(ordered) == session.port.index and not any(e.get("divergence") for e in ordered),
            "incomplete replay")
    require(all(e["sequence"] == i and e["request"] == r["args"] and e["tool"] == r["skill"]
                and e["service_evidence"]["source_sha256"] == digest(r)
                and e["raw"] == r["output"] and e["worker_digest"] == digest(r["output"])
                for i, (e, r) in enumerate(zip(ordered, rows), 1)), "replay changed a field")
    require(len(session.seen) == result["frames"], "frame count")
    keys = ("status", "accepted", "task_success", "timed_accepted", "elapsed_s", "classification",
            "independent_frozen", "time_policy", "time_budget", "acquired_frames", "full_elapsed_s")
    metrics = ("accepted", "success", "method_success", "simulation_s", "timed_accepted",
               "wheel_m", "seat_m", "gates", "tilt", "stopped", "stable_hold_s")
    ledger = HostLedger(folder)
    return dict(verified=verify_receipt(folder, pinned, release), program=session.version,
                host_ledger=ledger.verify(ordered, host), wall=ledger.wall_clock(),
                public_rows_equal=len(rows), route=c.spec.name, remaining=session.remaining,
                release=release["pool"], model=release["models"][c.spec.name],
                skills=dict(Counter(r["skill"] for r in rows)),
                outer=dict(Counter(r["output"]["status"] for r in rows)),
                classified=dict(Counter(e["kind"] for e in ordered)),
                non_nominal=[{k: e[k] for k in ("sequence", "tool", "kind", "reason", "dispatch", "prefix")}
                             for e in ordered if e["kind"] in ("declined", "obstructed", "protection", "unknown")],
                frames=audit_frames, costs=costs(folder, rows),
                original_report_sha256=sha(folder.parent/"report.json"),
                original_report={k: report.get(k) for k in keys},
                original_result={k: result.get(k) for k in metrics}, new_physical_acceptance=None)


def replay_legacy(c):
    spec = c.spec
    rows = c.archive_rows()
    # The old stream can span attempts. Do not attribute the full tape to a
    # single last_program_attempt, or claim it executed today's program.
    reference = read(spec.receipt.parent / "report.json")["last_program_attempt"]
    captures = frames(spec.receipt, spec.name, rows)
    ledger = HostLedger(spec.receipt)
    session = Transcript(c,rows,{x["id"]: x["frame_s"] for x in captures},ledger)
    summary = summarize(spec.receipt, c, rows, session, read(spec.release / "release.json"),
                        spec.archive, captures)
    expected = (22, 0, 0) if spec.name == CHAIR else (166, 6, 8)
    require((len(rows), summary["classified"].get("declined", 0),
             summary["classified"].get("obstructed", 0)) == expected, "legacy count")
    summary.update(last_attempt_version=reference["program_version"], last_attempt_status=reference["status"],
                   source_kind="old_request_stream")
    return summary, session.journal


def replay_closed(run, pinned):
    path = PROJECT / "runs" / run
    folder = path / "job/receipt"
    require((path / "scope-closed.json").exists() and sha(folder / "closed.json") == pinned,
            "unclosed or changed simulation")
    audit = read(path / "offline-audit.json")
    c = Contract(audit["task"], archived_run=path)
    binding = deployment(path,c)
    release = read(path / "release.json")
    require(release["inventory"] == sha(path / "inventory.json"), "inventory mismatch")
    rows = read(folder / "tools.json")
    captures = frames(folder, c.spec.name, rows)
    s = Session(c, Recording(c.spec, rows, rgb_frames={x["id"]: x["frame_s"] for x in captures}),
                confirm=digest)
    host = execute(c, s)
    require((host["cell_outcome"] or {}) == audit["outcome"] and host["host_failure"] == audit["failure_kind"]
            and host["status"] == audit["program_status"] and host["fixture_task"]["success"] == audit["task_success"],
            ("historical branch differs", run, host["cell_outcome"], audit["outcome"]))
    summary = summarize(folder, c, rows, s, release, pinned, captures, host)
    require(summary["verified"]["episode"] == audit["episode"] and summary["skills"] == audit["skill_counts"]
            and summary["original_report"]["accepted"] == audit["accepted"]
            and summary["original_report"]["timed_accepted"] == audit["timed_accepted"]
            and summary["wall"]["full_s"] == audit["elapsed_s"],
            "episode or call mix differs")
    summary.update(source_kind="closed_simulation", run=run, candidate=audit["candidate"], binding=binding,
                   host_result=host["status"], host_failure=host["host_failure"],
                   outcome=host["cell_outcome"], matched_branch=True, first_difference=None,
                   release_sha256=sha(path/"release.json"), original_elapsed_s=audit["elapsed_s"],
                   independent_metrics=audit["independent_metrics"], method_verified=audit["method_verified"])
    return summary, dict(host=host, journal=s.journal)


def replay_interrupted(run, pinned):
    d = PROJECT / "runs" / run
    folder = d / "job/receipt"
    audit = read(d / "offline-audit.json")
    require(audit["classification"] == "interrupted" and audit["resume"] is False
            and audit["accepted"] is None, "unexpected interruption")
    c = Contract(CHAIR, archived_run=d)
    release = read(d / "release.json")
    verified = verify_receipt(folder, pinned, release)
    rows = read(folder / "tools.json")
    ledger = HostLedger(folder)
    captured = frames(folder, CHAIR, rows)
    port = Recording(c.spec, rows, rgb_frames={x["id"]: x["frame_s"] for x in captured},
                     ack_limit=len(ledger.results))
    s = Session(c, port, confirm=digest)
    host = execute(c, s)
    last = s.journal[-1]
    require(port.index == len(rows) == len(s.journal) and last["kind"] == "unknown"
            and last["raw"] == rows[-1]["output"] and s.plan is None and s.stopped
            and host["status"] == "failed", "used unacknowledged worker result")
    original = ledger.verify(s.journal, host, interrupted=True)
    info = dict(verified=verified, host_ledger=original, program=c.program.version, binding=deployment(d,c),
                route=CHAIR, model=release["models"][CHAIR], candidate=audit["candidate"],
                run=run, worker_records=len(rows), last_confirmed_rpc=len(ledger.results),
                unacknowledged_tool=last["tool"], original_outcome=None, original_accepted=None,
                reproduced_boundary=last["reason"], source_kind="interrupted", frames=captured)
    return info, dict(host=host, journal=s.journal)
