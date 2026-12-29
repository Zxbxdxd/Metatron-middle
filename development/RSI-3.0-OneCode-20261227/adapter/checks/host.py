"""Independent comparison with the originally recorded host and worker ledgers."""
from __future__ import annotations

import json
import re
from collections import Counter
from rsi_code.contracts import clone, digest

from bridge3.contracts import ROOT, read, require, sha


def lines(path):
    return [json.loads(x) for x in path.read_text().splitlines()]


def cell_view(events):
    return [dict(unit=r["unit"], context=r["result"].get("context"), branch=r["result"].get("branch"),
                 exception=r["result"].get("exception")) for r in events if r["kind"] == "cell_execution"]


class HostLedger:
    def __init__(self, folder):
        self.folder = folder
        ev = folder.parent / "evidence/events.jsonl"
        log = folder.parent / "backend"
        self.hashes = {f.name: sha(f) for f in [ev, log/"rpc-intents.jsonl", log/"rpc.jsonl"]}
        self.events = lines(ev)
        self.versions = {e["attempt_id"]: e["program_version"] for e in self.events
                         if e["kind"] == "attempt_started"}
        self.unit = {r["intent"]: e["unit"] for e in self.events if e["kind"] == "cell_execution"
                     for r in e["calls"]}
        self.results = [e for e in self.events if e["kind"] == "atomic_result"]
        self.faults = [dict(name=e["name"], exception=e.get("exception")) for e in self.events
                       if e["kind"] == "atomic_exception"]
        self.intents = [i for i in lines(log/"rpc-intents.jsonl") if i["operation"] == "call"]
        self.acks = {r["request_id"]: r for r in lines(log/"rpc.jsonl")}
        self.locations = [self.unit.get(r["intent"]) for r in self.results]
        self.programs = [self.versions[r["attempt_id"]] for r in self.results]
        self.calls = [dict(name=e["name"], arguments=e["arguments"], response=e["response"])
                      for e in self.results]

    def verify(self, journal, host=None, interrupted=False):
        require(len(journal) == len(self.intents) == len(self.calls) + int(interrupted),
                "worker/host counts")
        transitions = []
        relocated = []
        added, stages, mismatches = Counter(), [], []
        for i, (row, intent) in enumerate(zip(journal, self.intents)):
            ack = self.acks.get(intent["request_id"])
            require(row["tool"] == intent["name"], "intent name changed")
            if interrupted and i == len(self.calls):
                require(ack is None and row["kind"] == "unknown" and row["locked"]
                        and row["reply"]["physical_state_unknown"] is True, "unacknowledged tail reused")
                continue
            public = self.calls[i]
            original = clone(public["response"])
            require(row["tool"] == public["name"] and digest(row["request"]) == digest(public["arguments"]),
                    "host changed request")
            require(ack and ack["worker_id"] == intent["worker_id"] and ack["data"]["sequence"] == i+1
                    and ack["data"]["result_digest"] == row["rpc_digest"]
                    and ack["data"]["status"] == row["raw"]["status"], ("RPC acknowledgement", i))
            # The common Runner annotates attempted motions then raises
            # UnitFailure. Old streams are checked up to that boundary. New
            # guarded Runner tests below also compare these annotations exactly.
            host_fields = {}
            if public["name"] in ("change_stance", "move_bimanual") and original["status"] == "declined":
                require(original["action_completed"] is False and original.get("next_action"), "refusal semantics")
                host_fields = {k: original.pop(k) for k in ("action_completed", "next_action")}
            if digest(row["reply"]) != digest(original):
                mismatches.append(i+1)
            if row["tool"] == "move_bimanual" and i and self.programs[i] != self.programs[i-1]:
                transitions.append(i+1)
            if not interrupted:
                require(self.locations[i] == row["stage"] + "/" + row["cell"], "stage/cell mismatch")
            added.update(set(original) - set(row["raw"]))
            if "camera" in original["observation"]["vision"]:
                added.update(["camera"])
            if original.get("view", {}).get("stale") != row["raw"].get("view", {}).get("stale"):
                added.update(["at_return_view_stale"])
            stages.append(dict(sequence=i+1, version=self.programs[i], unit=self.locations[i],
                               rpc_digest=row["rpc_digest"], rpc_time_s=ack["data"].get("time_s"),
                               public_digest=digest(original), host_digest=digest(public["response"]),
                               runner_annotation=host_fields))
        require(not mismatches, ("public result differs", mismatches))
        if host is not None:
            calls = host["atomic"][:len(self.calls)]
            require(digest(calls) == digest(self.calls), "atomic host evidence changed")
            if not interrupted:
                require(len(host["atomic"]) == len(self.calls) and host["atomic_exceptions"] == self.faults,
                        "host exception changed")
                recorded = cell_view(self.events)
                for cell in recorded:
                    raw = cell["exception"]
                    if isinstance(raw, str):
                        normalized = re.sub(r'(?<=File ")/dev/shm/rsi3-[cm][0-9]{4}-[^/"]+/host(?=/src/rsi_code/)',
                                            str(ROOT),raw)
                        if normalized != raw:
                            relocated.append(dict(unit=cell["unit"], original=raw, compared=normalized))
                            cell["exception"] = normalized
                require(digest(host["cells"]) == digest(recorded), "cell branch or context changed")
        return dict(input_hashes=self.hashes, rpc_verified=len(stages), public_verified=len(stages),
                    host_atomic_verified=len(stages) if host else None, projection=dict(added),
                    original_programs=len(set(self.programs)), original_exceptions=self.faults,
                    original_version_changed_before_move=transitions, by_call=stages,
                    relocated_tracebacks=relocated)

    def wall_clock(self):
        path = self.folder.parent / "service-times.json"
        if not path.exists():
            return None
        data = read(path)
        require(len(data["services"]) == len(self.results), "service timing count")
        wall, charged = Counter(), Counter()
        for e, row in zip(self.results, data["services"]):
            require(row["skill"] == e["name"] and row["wall_s"] >= 0. and row["physics_s"] >= 0.,
                    "service time identity")
            category = {"observe":"perception", "change_stance":"stance", "hold":"hold",
                        "move_bimanual":"execution", "push_bimanual":"execution",
                        "release_bimanual":"execution", "fine_translation":"execution"}.get(e["name"],"planning")
            wall[category] += row["wall_s"]
            charged[category] += max(row["wall_s"], row["physics_s"])
        require(abs(sum(charged.values()) - data["elapsed_s"]) < 1.e-7, "service time charge")
        if "gaps_s" in data or "full_s" in data:
            require(data["gaps_s"] >= 0 and abs(data["elapsed_s"] + data["gaps_s"] -
                                                   data["full_s"]) < 1.e-7, "service time gaps")
        return dict(service_times_sha256=sha(path), wall_by_category_s=dict(wall),
                    max_wall_or_physics_s=dict(charged), elapsed_s=data.get("elapsed_s"),
                    full_s=data.get("full_s"), gaps_s=data.get("gaps_s"), transport_isolated_s=None)
