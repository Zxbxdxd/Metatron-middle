"""Pin the two public v2 candidates, including optional return documentation."""
from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

from jsonschema import Draft202012Validator
from rsi_code.contracts import Program, canonical, digest
from rsi_code.experiment_access import audit_document

ROOT = Path(__file__).resolve().parents[4]
PROJECT = Path(__file__).resolve().parents[2]
INPUTS = PROJECT / "adapter/inputs"
PIN = "6136986cef3cafa4f0fbf14317db094978c2e80a52d59e4e633b1001a22b7317"
SUPPLEMENT = "e42c355ed049843d672a1d122c209362a3a278556b0e59ebb2c9cee1601feda6"
CHAIR = "chair_push"
OVEN = "putin_oven2"
GRAPH = "8022fb53f9d73d35ec6f15d92d7d9f8046c30ff7e98a0df35ff38eb42e5b9344"
CAMERA = "ef0d06f612e0cd2c03e2bc0ea8bcbbb6536bf4b36a2ff91d2003e47cee50713a"
MOVES = frozenset({"move_bimanual", "change_stance", "push_bimanual",
                   "fine_translation", "release_bimanual"})
CONFIRMED = MOVES | {"hold"}


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def require(value, message):
    if not value:
        raise ValueError(message)


@dataclass(frozen=True)
class Spec:
    name: str
    task: str
    scope: str
    version: str
    job: str
    tool_contract: str
    initial_program: str
    archive: str

    @property
    def base(self):
        return ROOT / "data/validation" / self.scope

    @property
    def receipt(self):
        return self.base / "jobs" / self.job / "receipt"

    @property
    def release(self):
        return self.base / "records" / self.version

    @property
    def budgets(self):
        if self.name == CHAIR:
            return dict(observe=10, change_stance=8, push_bimanual=4)
        return dict(observe=24, change_stance=16, generate_grasps=64, preview_bimanual=80)


SPECS = {
    CHAIR: Spec(CHAIR, CHAIR, "compact-push-20261224", "r08", "push-r08-13314",
                "d34d1986a9eacf6f7a5a0767e5cf3e65e744e46cbdab6f8d22804a1d4178f6c5",
                "cf7125a8712f68bc4313a6bb022c5d1e5da9bd47269959c925e705c03223129b",
                "e12d255707fbd38730e8665ec4d288081bb6a03f894a4da3bc86f35022d5a356"),
    OVEN: Spec(OVEN, "cam4_putin_oven2", "onecode-a4-putin-oven2", "sim25w", "oven2-25w",
               "8bb4368da419bfaeac0a65ef147bea8a0b7b478e51de9b3c050fded995bdcc6e",
               "76d3fb5a7cf35ccb847c4e730e619c28dc69bb23b29537bb49ca7c721af21708",
               "219878bd5d6abf5125abca92dce078b03e24fcc5a5ebb7d456cba2eefa64f31e"),
}


def verify_inputs():
    manifest = INPUTS / "INPUTS.sha256"
    require(sha(manifest) == PIN, "input list changed")
    for line in manifest.read_text().splitlines():
        expected, path = line.split(maxsplit=1)
        require(sha(INPUTS / path) == expected, "input changed: " + path)


class Contract:
    def __init__(self, name, *, archived_run=None, current=False, original=False, public_run=None,
                 supplement=False):
        verify_inputs()
        require(sum([current, original, supplement, archived_run is not None, public_run is not None]) <= 1,
                "ambiguous_source")
        self.spec = spec = SPECS[name]
        source = PROJECT if current else INPUTS
        folder = source / "candidates" / name
        if supplement:
            # Public source captured between development runs. Do not depend on
            # the mutable working tree to reproduce this fixture-only comparison.
            require(name == OVEN, "unknown supplement")
            self.source_file = INPUTS / "supplement/putin_oven2.py"
            self.program_file = None
            document = read(folder / "onecode.json")
            document["stages"][1]["cells"][0]["code"] = self.source_file.read_text()
            require(Program(document).version == SUPPLEMENT, "supplement revision changed")
        elif original or public_run is not None:
            run = "r3-c0001-13314" if name == CHAIR else "r3-m0001-17203"
            folder_run = public_run or PROJECT / "runs" / run
            require(folder_run.resolve().parent == PROJECT / "runs" and
                    (folder_run / "scope-closed.json").is_file(), "unclosed public candidate")
            self.source_file = folder_run / (name + ".py")
            # The original public candidate is identified by the digest in
            # the first closed run, prior to the run-local controller rebind.
            # Its complete template (except for the cell text) is unchanged.
            self.program_file = None
            document = read(folder / "onecode.json")
            document["stages"][1]["cells"][0]["code"] = self.source_file.read_text()
            version = Program(document).version
            require(version == read(folder_run / "offline-audit.json")["candidate"]
                    == read(folder_run/"binding.json")["program"]
                    and (not original or version == spec.initial_program), "handoff version mismatch")
        elif archived_run is None:
            self.program_file = folder / "onecode.json"
            self.source_file = source / "programs" / (name + ".py")
        else:
            require(archived_run.resolve().parent == PROJECT / "runs"
                    and (archived_run / "scope-closed.json").is_file(), "not_a_closed_run")
            self.program_file = archived_run / "job/candidate.json"
            self.source_file = archived_run / (name + ".py")
        self.program = program = Program(document if self.program_file is None else read(self.program_file))
        self.api = read(folder / "tools.json")
        deps = program.dependencies
        require(program.document["task_id"] == spec.task
                and deps["task"] == spec.task and program.document["origin"]["simulation_only"] is True,
                "candidate or task identity changed")
        require(program.document["stages"][1]["cells"][0]["code"] == self.source_file.read_text(),
                "cell source changed")
        audit_document(program.document)
        self.cell_sha256 = sha(self.source_file)
        # A concurrent OneCode revision must match the complete official build.
        # Closed runs use the exact archived cell and their own pool release.
        from onecode import build
        built, public = build(name)
        template = json.loads(canonical(built.document))
        if not current:
            template["stages"][1]["cells"][0]["code"] = self.source_file.read_text()
        release_dir = spec.release
        if archived_run is not None:
            template["stages"][1]["cells"][0]["code"] = self.source_file.read_text()
            release_dir = archived_run
            require(read(archived_run / "offline-audit.json")["candidate"] == Program(template).version,
                    "unbound archived candidate")
            template["dependencies"]["controller"] = sha(release_dir / "release.json")
            report_path = archived_run / "job/report.json"
            if report_path.is_file():
                require(read(report_path)["program_version"] == program.version,
                        "archived executable version differs")
            else:
                require(read(archived_run / "offline-audit.json")["classification"] == "interrupted",
                        "missing report")
                events = (archived_run / "job/evidence/events.jsonl").read_text().splitlines()
                started = [e["program_version"] for e in map(json.loads, events) if e["kind"] == "attempt_started"]
                require(started == [program.version], "interruption identity changed")
        require(Program(template).version == program.version and public == self.api,
                "candidate differs from audited assembly")
        require(digest(self.api) == deps["tool_contract"] == spec.tool_contract,
                "complete Toolkit declaration changed")
        require(sha(release_dir / "release.json") == deps["controller"], "release changed")
        release = read(release_dir / "release.json")
        require(release["models"][name] == deps["model_sha256"] and
                release["robot_output"] is False and release["graph"] == GRAPH
                and release["control"] == read(spec.release / "release.json")["control"],
                "simulation dependency mismatch")
        self.validators = {n: Draft202012Validator(v["parameters"]) for n, v in self.api.items()}

    def validate(self, name, args):
        require(name in self.validators, "unknown_tool")
        # Validate the representation that will actually cross the JSON boundary.
        wire = json.loads(canonical(args))
        error = next(self.validators[name].iter_errors(wire), None)
        require(error is None, "invalid_arguments")
        return wire

    def archive_rows(self):
        src = self.spec.receipt
        require(sha(src / "closed.json") == self.spec.archive, "archive index changed")
        files = read(src / "closed.json")["files"]
        require(sha(src / "tools.json") == files["tools.json"], "archived tool responses changed")
        return read(src / "tools.json")

