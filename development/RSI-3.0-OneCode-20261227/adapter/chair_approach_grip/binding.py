"""Receive the pinned g0001 bundle without extracting or importing code from it."""
from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
from io import BytesIO
from pathlib import Path, PurePosixPath
import json
import stat
from zipfile import ZipFile

from jsonschema import Draft202012Validator
from rsi_code.contracts import Program, canonical, clone, digest
from rsi_code.experiment_access import audit_document
from bridge3.contracts import PROJECT, CAMERA, GRAPH, require

TASK = "chair_approach_grip"
LABEL = TASK + "-g0001"
DIRECTORY = PROJECT / "examples" / LABEL
PACKAGE = DIRECTORY.parent / "OneCode-chair-approach-grip-g0001.zip"
PACKAGE_SHA = "a54e68d8d5781a4463986c90e1a9b59b81e5d4bd82980b32f48f2134f3cbbb09"
MANIFEST_SHA = "3a6c85c205d5a600fbfb6982dcec72f1d28e51bcb0a99b7fed6519433c295bfb"
PROGRAM = "2ac81dc2c60e52a75cb4a937a8d2f7bc60a9fea65bd99773152e7bf9f6932325"
TOOLSET = "7e7d3d0c66edd391473cb109371870913288ca4ac8ee9e889ebd266442cee44c"
MODEL = "f0c5b5ed571b4d532a60a613258347642b6ec75e389da7c3f846c1213059d385"
TOOLS = frozenset(("observe", "change_stance", "preview_bimanual", "move_bimanual"))
STEPS = ["raise", "over", "lower", "grip", "secure"]


def unpack(data, prefix=""):
    """All inputs here descend from a byte-pinned outer file. No disk extraction."""
    files = {}
    with ZipFile(BytesIO(data)) as archive:
        for item in archive.infolist():
            path = item.filename
            require(path.startswith(prefix) and stat.S_ISREG(item.external_attr >> 16),
                    "unexpected archive entry")
            key = path[len(prefix):]
            parts = PurePosixPath(key)
            require(key not in files and not parts.is_absolute() and ".." not in parts.parts
                    and str(parts) == key and "\\" not in key, "ambiguous archive path")
            files[key] = archive.read(item)
    return files


def local_match(root, name, data):
    p = root / name
    require(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(root.resolve())
            and p.read_bytes() == data, "source differs from delivery: " + name)


def check_program(document, api, version):
    program = Program(document)
    audit_document(document)
    require(document["schema_version"] == 2 and document["task_id"] == TASK
            and document["origin"]["simulation_only"] is True
            and document["initial_observation_required"] is True
            and program.version == version and program.dependencies["task"] == TASK
            and program.dependencies["model_sha256"] == MODEL
            and program.dependencies["tool_contract"] == digest(api) == TOOLSET
            and set(api) == TOOLS, "program/tool/model binding")
    for tool in api.values():
        schema = tool["parameters"]
        Draft202012Validator.check_schema(schema)
        require(schema["additionalProperties"] is False, "open tool schema")
    return program


@dataclass(frozen=True)
class Trial:
    folder: Path
    program: Program
    api: dict
    info: dict
    rows: list
    frames: dict
    audit: dict
    member_count: int

    @property
    def receipt(self):
        return self.folder / "job/receipt"


def trial(files, version, ref, source, api):
    from grip.check import check, eligible
    name = ref["run"]
    folder = PROJECT / "runs" / name
    inner = unpack(files["evidence/" + name + ".zip"])
    for key, data in inner.items():
        local_match(folder, key, data)
    prefix = "job/receipt/"
    closed = json.loads(inner[prefix+"closed.json"])
    require(sha256(inner[prefix+"closed.json"]).hexdigest() == ref["receipt_closed"]
            and closed["episode"] == ref["episode"] and len(closed["files"]) == ref["files"],
            "wrong receipt identity")
    for key, pin in closed["files"].items():
        require(sha256(inner[prefix+key]).hexdigest() == pin, "unsealed receipt " + key)
    original = clone(source)
    original["dependencies"]["controller"] = ref["bound_release"]
    runtime = json.loads(inner["job/candidate.json"])
    require(canonical(runtime) == canonical(original) and inner["tools.json"] == files["tools.json"]
            and inner[TASK+".py"] == files[TASK+".py"], "deployment changed public program")
    bound = check_program(runtime, api, ref["bound_program"])
    release = json.loads(inner["release.json"])
    require(sha256(inner["release.json"]).hexdigest() == ref["bound_release"]
            and release["models"] == {TASK: MODEL} and release["control"] == version["control"]
            and release["grip"]["end"] == "secure" and release["grip"]["evaluator"] == version["assessment_module"]
            and release["robot_output"] is False and release["restore"] is False
            and release["scene_truth"] is False, "execution profile drift")
    report = clone(check(folder))
    key = "offline-audit.json" if ref["accepted"] else "occluded-audit.json"
    require(digest(report) == digest(json.loads(files[key])) == digest(json.loads(inner["offline-audit.json"]))
            and eligible(report) is ref["accepted"] and report["accepted"] is ref["accepted"]
            and report["outcome"] == ref["outcome"] and report["timed_accepted"] is None,
            "independent evaluation differs")
    rows = json.loads(inner[prefix+"tools.json"])
    frames = {}
    for item in report["frames"]:
        sensor = json.loads(inner[prefix+"frames/"+item["phase"]+"/sensor.json"])
        frame = sensor["hashes"]["rgb.png"]
        require(frame == item["frame_id"] and frame not in frames, "duplicate frame")
        frames[frame] = sensor["time_s"]
    require(len(frames) == sum(r["skill"] == "observe" for r in rows), "frame count")
    return Trial(folder, bound, clone(api), clone(ref), rows, frames, report, len(inner))


class Binding:
    """Source and both deployment identities are separate, even for identical cells."""
    def __init__(self, package=PACKAGE):
        path = Path(package)
        require(path.is_file() and path.stat().st_size == 26818868, "expected g0001 archive size")
        data = path.read_bytes()
        require(sha256(data).hexdigest() == PACKAGE_SHA, "unapproved g0001 archive")
        files = unpack(data, LABEL+"/")
        manifest = files["SHA256SUMS"]
        require(len(files) == 37 and sha256(manifest).hexdigest() == MANIFEST_SHA, "wrong delivery manifest")
        local_match(DIRECTORY, "SHA256SUMS", manifest)
        for line in manifest.decode().splitlines():
            expected, name = line.split("  ")
            require(sha256(files[name]).hexdigest() == expected, "manifest mismatch " + name)
            local_match(DIRECTORY, name, files[name])
        for key, body in files.items():
            if key.startswith("workspace/"):
                local_match(PROJECT, key.removeprefix("workspace/"), body)
        self.version = v = json.loads(files["version.json"])
        require(v["task"] == TASK and v["program_version"] == PROGRAM and v["tool_contract"] == TOOLSET
                and v["model"] == MODEL and v["camera_profile"] == CAMERA and v["graph"] == GRAPH
                and v["hardware_ready"] is v["robot_output"] is v["calibration_qualified"] is False
                and v["auto_release"] is False and v["control"]["simulation_only"] is True
                and v["classification"] == "simulation_development_only"
                and (v["accepted_terminal"],v["terminal_phase"]) == ("secure","grip")
                and v["video_sha256"] == sha256(files["media/views.mp4"]).hexdigest(), "wrong grip profile")
        self.api = api = json.loads(files["tools.json"])
        source = json.loads(files["onecode.json"])
        self.program = check_program(source, api, PROGRAM)
        require(source["dependencies"]["controller"] == v["source_release"]
                and source["stages"][1]["cells"][0]["code"].encode() == files[TASK+".py"],
                "candidate identity")
        from onecode import build
        derived, current = build(TASK)
        require(derived.version == PROGRAM and digest(current) == TOOLSET, "local assembler differs")
        self.trials = tuple(trial(files,v,ref,source,api) for ref in v["runs"])
        self.expectations = json.loads(files["offline-cases.json"])
        self.members = len(files)
        self.manifest_files = len(manifest.splitlines())

    def summary(self):
        return dict(task=TASK, package_sha256=PACKAGE_SHA, manifest_sha256=MANIFEST_SHA,
                    members=self.members, manifest_files=self.manifest_files,
                    program=PROGRAM, tools=sorted(self.api), tool_contract=TOOLSET, model=MODEL,
                    source_release=self.version["source_release"], graph=GRAPH, camera_profile=CAMERA,
                    calibration_qualified=False, control=self.version["control"],
                    recordings=[dict(**t.info,archive_entries=t.member_count) for t in self.trials])
