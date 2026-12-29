"""Read-only, standard-library cross-check of the delivered v1 evidence.

This verifier deliberately imports neither the adapter nor the changing task
workspace. It never compiles or executes a program from the evidence directory.
"""
from collections import Counter
import gzip
from hashlib import sha256
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parent / "evidence/v1"
MANIFEST = "0cd16f4d252a8683d1d597b33b9b454126ebbece88dace1fabf20ffefe56e68e"


def check(condition, tag):
    if not condition:
        raise ValueError(tag)


def digest(value):
    raw = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",",":"), allow_nan=False)
    return sha256(raw.encode()).hexdigest()


def load(path):
    data = path.read_bytes()
    return json.loads(gzip.decompress(data) if path.suffix == ".gz" else data)


def inventory():
    index = ROOT / "SHA256SUMS"
    check(sha256(index.read_bytes()).hexdigest() == MANIFEST, "wrong v1 evidence")
    files = set()
    for line in index.read_text().splitlines():
        value, key = line.split(maxsplit=1)
        path = ROOT / key
        check(path.resolve() == path and path not in files and sha256(path.read_bytes()).hexdigest() == value, key)
        files.add(path)
    check(files == {p for p in ROOT.rglob("*") if p.is_file() and p != index}, "file set")
    return len(files)


def actions(journal, version):
    prepared, consumed = {}, set()
    for i, event in enumerate(journal, 1):
        check(event["sequence"] == i and event["physical_commands"] == 0 and
              event["device_connected"] is False and event["response_digest"] == digest(event["reply"]), i)
        check(event["request_digest"] == digest(event["request"]), "request digest")
        if not event["called"]:
            continue
        check(event["binding"]["program"] == version, "wrong program")
        tool, args = event["tool"], event["request"]
        expected = tool in ("move_bimanual", "change_stance", "push_bimanual", "fine_translation",
                            "release_bimanual", "hold")
        check(event["scoped_service_entered"] is expected, "missing approval entry")
        if expected:
            scope = event["approval_scope"]
            check(event["confirmed"] and scope["request"] == digest(args) and scope["sequence"] == i
                  and scope["tool"] == tool and all(scope[k] == v for k,v in event["binding"].items()),
                  "approval scope")
        if tool == "preview_bimanual" and event.get("prepared"):
            plan = event["prepared"]
            if "segments" in args:
                value = digest(args["segments"] if args.get("clearance_mode","direct") == "direct"
                               else event["reply"]["clear_segments"])
            else:
                value = event["reply"]["plan_id"]
            check(plan["argument"] == value and plan["sequence"] == i, "wrong preview")
            prepared[i] = plan
        if tool == "move_bimanual":
            plan = event["consumed"]
            p = plan["sequence"]
            value = digest(args["segments"]) if "segments" in args else args["plan_id"]
            check(p < i and prepared[p] == plan == scope["plan"] and p not in consumed and
                  plan["argument"] == value and plan["binding"] == digest(event["binding"]), "stale plan")
            consumed.add(p)
    return len(consumed)


def paired(folder, counts):
    spec = load(folder/"cases.json")
    doc = load(folder/"onecode.json")
    version = digest(doc)
    check(spec["summary"]["program"] == version and
          digest(load(folder/"tools.json")) == doc["dependencies"]["tool_contract"], "program or API")
    check(sha256(doc["stages"][1]["cells"][0]["code"].encode()).hexdigest() ==
          spec["summary"]["cell_sha256"], "cell and version")
    counts["versions"] += 1
    for entry in spec["cases"]:
        case = load(folder / (entry["case"] + ".json.gz"))
        a, b = case["direct"], case["adapted"]
        check(all(a[k] == b[k] for k in ("cells","cell_outcome","host_failure","status","exposures",
                                         "fixture_task","cache_reads","atomic_exceptions")), entry["case"])
        check(case["left"]["plans"] == case["right"]["plans"] and
              case["expected"] == (b["cell_outcome"] or {}).get("status","host_stop"), "outcome")
        check(len(case["reference"]) == len(case["journal"]) == entry["calls"], "paired count")
        counts["moves"] += actions(case["journal"],version)
        additions = []
        for direct, event in zip(case["reference"], case["journal"]):
            check(all(direct[k] == event[k] for k in ("tool","stage","cell","request"))
                  and digest(direct["reply"]) == digest(event["raw"]), "service result")
            reply, raw = event["reply"], event["raw"]
            check(digest(direct["reply"]["observation"]) == digest(reply["observation"]), "observation")
            if raw != reply:
                check(event["locked"] and entry["case"] in ("protection","bad_binding")
                      and all(k in reply and reply[k] == v for k,v in raw.items()), "altered field")
                extra = {k:v for k,v in reply.items() if k not in raw}
                check(extra["physical_state_unknown"] is True and
                      set(extra) <= {"outcome","physical_state_unknown"}, "unexplained annotation")
                additions.append(dict(sequence=event["sequence"], fields=extra))
        check(additions == entry["additions"], "metadata change")
        counts.update(cases=1, matched=1, calls=len(case["journal"]), cache_reads=len(a["cache_reads"]),
                      annotated=int(bool(additions)), exposures=a["exposures"],
                      previews=sum(e["tool"]=="preview_bimanual" for e in case["reference"]))


def review():
    files = inventory()
    data = load(ROOT/"summary.json")
    result = {}
    for name, totals in data["totals"]["paired"].items():
        counts = Counter()
        for folder in sorted((ROOT/"programs").glob("*/"+name)):
            paired(folder, counts)
        check(dict(counts) == totals, name)
        result[name] = dict(counts)
    records = Counter()
    for item in data["archives"]:
        key = item["run"]
        raw = load(ROOT/"raw"/(key+".json.gz"))
        ledger = load(ROOT/"journal"/(key+".json.gz"))
        report = load(ROOT/"archives"/(key+".json"))
        if isinstance(ledger,dict):
            ledger = ledger["journal"]
            actions(ledger,report["program"])
        check(len(ledger) == len(raw) == item["records"], key)
        host = report["host_ledger"]["by_call"]
        check(len(host) == item["rpc_confirmed"], "RPC totals")
        for i, (r,e) in enumerate(zip(raw,ledger)):
            check(e["sequence"] == i+1 and r["skill"] == e["tool"] and
                  digest(r["args"]) == e["request_digest"] and digest(r["output"]) == digest(e["raw"]),
                  (key,i+1))
            if i < len(host):
                check(host[i]["rpc_digest"] == e["rpc_digest"] and
                      host[i]["public_digest"] == digest(e["reply"]), (key,i+1,"host"))
            else:
                check(item["classification"] == "interrupted" and i+1 == len(raw)
                      and e["kind"] == "unknown" and e["locked"], (key,"unconfirmed"))
        records.update(records=len(raw), rpc_confirmed=len(host))
    check(all(data["totals"]["recorded"][k] == v for k,v in records.items()), "record counts")
    return dict(manifest=MANIFEST, files=files, paired=result, archived=dict(records),
                archives=len(data["archives"]), offline_only=True)


if __name__ == "__main__":
    print(json.dumps(review(), indent=2, sort_keys=True))
