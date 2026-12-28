"""Read OneCode v2 delivery data without extracting, importing or dispatching it."""
from __future__ import annotations

from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path, PurePosixPath
import re
import stat
import sys
from zipfile import BadZipFile, ZipFile, ZIP_DEFLATED, ZIP_STORED
from zlib import error as ZipError

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path[:0] = [str(ROOT/"src"), str(ROOT/"data/validation/rsi-compact-20261224/agent-deps"),
                str(HERE.parent)]
from jsonschema import Draft202012Validator, SchemaError
from rsi_code.contracts import Program, digest
from rsi_code.experiment_access import audit_document
from bridge3.ports import METHODS, service_for

MIB = 1 << 20
CORE = {"onecode.json", "tools.json"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(blob):
    return sha256(blob).hexdigest()


def strict(raw):
    def unique(items):
        obj = dict(items)
        require(len(obj) == len(items), "duplicate_json_key")
        return obj
    def reject(value):
        raise ValueError("nonfinite_json")
    require(len(raw) <= 4*MIB, "metadata_too_large")
    obj = json.loads(raw.decode("utf8"), object_pairs_hook=unique, parse_constant=reject)
    require(isinstance(obj, dict), "expected_json_object")
    digest(obj)  # also reject overflowing JSON floats
    return obj


def members(path):
    """Never read through a package-provided link. No nested archive execution."""
    require(not path.is_symlink(), "package_link")
    if path.is_dir():
        files = {}
        total = 0
        for item in path.rglob("*"):
            require(not item.is_symlink(), "package_link")
            if item.is_dir():
                continue
            require(item.is_file() and len(files)<512, "unexpected_package_member")
            total += item.stat().st_size
            require(total <= 128*MIB, "package_too_large")
            files[item.relative_to(path).as_posix()] = item.read_bytes()
        package_sha = None
    else:
        require(path.is_file() and path.stat().st_size <= 128*MIB, "package_missing_or_large")
        raw = path.read_bytes()
        package_sha = sha(raw)
        files = {}
        with ZipFile(BytesIO(raw)) as archive:
            listing = archive.infolist()
            require(len(listing) <= 512 and sum(x.file_size for x in listing) <= 128*MIB,
                    "excessive_archive_size")
            for item in listing:
                name = item.filename
                key = PurePosixPath(name)
                require(name == item.orig_filename == key.as_posix() and name not in files and
                        not key.is_absolute() and ".." not in key.parts and "\\" not in name and
                        item.compress_type in (ZIP_STORED, ZIP_DEFLATED) and not (item.flag_bits & 1) and
                        stat.S_IFMT(item.external_attr >> 16) in (0, stat.S_IFREG) and not item.is_dir(),
                        "unexpected_archive_member")
                files[name] = archive.read(item)
    roots = [name[:-len("onecode.json")] for name in files if PurePosixPath(name).name=="onecode.json"]
    require(len(roots)==1 and all(name.startswith(roots[0]) for name in files), "ambiguous_package_root")
    files = {name[len(roots[0]):]: raw for name,raw in files.items()}
    require(CORE <= files.keys(), "onecode_and_tools_required")
    return package_sha, files


def decode_package(path):
    package_sha, files = members(Path(path))
    hashes = {name:sha(data) for name,data in files.items()}
    listed = {}
    if "SHA256SUMS" in files:
        for line in files["SHA256SUMS"].decode().splitlines():
            value, name = line.split("  ", 1)
            require(name not in listed and hashes.get(name)==value, "invalid_checksum "+name)
            listed[name] = value
        require(CORE <= listed.keys(), "incomplete_checksums")
    doc, tools = (strict(files[name]) for name in ("onecode.json","tools.json"))
    require(doc["schema_version"]==2 and doc["initial_observation_required"] is True and
            doc["frame_policy"]=="single_exposure_per_action_state", "onecode_v2_initial_exposure")
    program = Program(doc)
    audit_document(doc)
    deps = program.dependencies
    task = doc["task_id"]
    require(re.fullmatch(r"[a-zA-Z0-9_.-]{1,120}", task) and task==deps["task"] and
            tools and digest(tools)==deps["tool_contract"], "task_or_tool_contract_mismatch")
    for definition in tools.values():
        Draft202012Validator.check_schema(definition["parameters"])
    registry = strict((HERE/"capabilities.json").read_bytes())
    contract = deps["tool_contract"]
    protocol = registry["protocols"].get(contract)
    selector = registry["aliases"].get(task,task)
    identity = dict(program_version=program.version, task_id=task, tool_contract=contract,
                    program_file_sha256=hashes["onecode.json"], tools_file_sha256=hashes["tools.json"])
    extensions = {name:doc[name] for name in doc if name.endswith("_harness") or name=="transit_palms"}
    origin = doc.get("origin", {})
    if isinstance(origin, dict):
        source = {"simulation_only": origin.get("simulation_only")}
    else:
        # The D01 export uses a string provenance marker. It is an offline
        # input only, never an alias for the oven protocol or a motor binding.
        require(origin == "rsi3-d01-parity" and task == "d01_right_lift" and
                contract == "79850c5dbbe653a82926eead456d14ae642337fab19953f11a31458cd97a6957"
                and protocol is None, "unsupported_origin")
        source = {"simulation_only": True, "robot_output": False}
    for name in ("manifest.json", "version.json"):
        if name not in files:
            continue
        meta = strict(files[name])
        if name=="manifest.json":
            require(meta["manifest_version"]==1 and meta["program"]=="onecode.json" and
                    meta["tools"]=="tools.json" and meta["task_id"]==task and
                    meta["program_version"]==program.version and meta["tool_contract"]==contract,
                    "manifest_identity")
            selected = meta["selector"]
            require(re.fullmatch(r"[a-zA-Z0-9_.-]{1,120}",selected) and
                    registry["aliases"].get(task,selected)==selected,"selector_mismatch")
            selector = selected
            if "file_hashes" in meta:
                require(meta["file_hashes"] == {k:v for k,v in hashes.items() if k not in
                        ("SHA256SUMS","manifest.json")} and set(listed)==set(files)-{"SHA256SUMS"},
                        "resource_digest_mismatch")
            if "extensions" in meta:
                require(all(meta["extensions"].get(k)==v for k,v in extensions.items()), "extension_mismatch")
        expected = dict(**identity, dependencies=deps, onecode_version=2, tool_names=sorted(tools),
                        model=deps.get("model_sha256"), source_release=deps.get("controller"))
        if protocol:
            expected.update({k:protocol[k] for k in ("terminal_phase","accepted_terminal","auto_release")
                             if k in protocol})
        for k, v in expected.items():
            require(k not in meta or digest(meta[k])==digest(v), "declaration_mismatch "+k)
        require(meta.get("task",task) in (task,selector), "task_disagreement")
        for k in ("simulation_only","robot_output","hardware_ready","calibration_qualified"):
            if k in meta:
                require(k not in source or meta[k] is source[k], "source_permission_conflict")
                source[k] = meta[k]
        control = meta.get("control", {})
        require(control.get("graph",registry["graph"])==meta.get("graph",registry["graph"])==registry["graph"]
                and control.get("owner","Metatron")=="Metatron" and control.get("body_dofs",29)==29 and
                control.get("arm_servo",False) is False and control.get("auxiliary_torque",False) is False,
                "incompatible_controller")
    if "offline-audit.json" in files:
        audit = strict(files["offline-audit.json"])
        require(audit["candidate"]==program.version and audit["task"] in (task,selector), "audit_disagrees")
    identity.update(package_sha256=package_sha, content_sha256=digest(hashes), selector=selector)
    binding = registry["preview"]
    installed = all(identity[key]==binding[key] for key in
                    ("task_id","package_sha256","tool_contract","program_version"))
    mappings = {}
    for name, definition in tools.items():
        service = None
        if protocol:
            route = protocol["route"]
            service = service_for(route,name)
            require(METHODS[route].get(service)==name,"unmapped_service "+name)
        mappings[name] = dict(service=service, required=definition["parameters"].get("required",[]),
                              declaration_sha256=digest(definition),
                              field_scope="preview_only" if installed and service in binding["services"]
                                          else "unbound")
    info = dict(schema="rsi3-intake/1", **identity, files=len(files), listed_checksums=len(listed),
                source=source, dependencies=deps, toolkit=mappings, tool_count=len(tools),
                protocol_known=bool(protocol), terminal={k:v for k,v in (protocol or {}).items()
                    if k in ("terminal_phase","accepted_terminal","auto_release")},
                extensions={k:digest(v) for k,v in extensions.items()},
                runtime_sha256=sha((HERE/"runtime.sha256").read_bytes()),
                registry_sha256=digest(registry), preview_installed=installed,
                readiness=binding["readiness"] if installed else None,
                device_status="not_queried", motion_authorized=False, dispatchable=False,
                unbound=registry["unbound"]+sorted(extensions),
                needs=protocol["needs"] if protocol else ["unregistered_tool_contract"])
    return info, program, tools


def inspect_package(path):
    try:
        return decode_package(path)[0]
    except (BadZipFile, ZipError, EOFError, RecursionError, IndexError, AttributeError,
            SchemaError, OverflowError, SyntaxError) as exc:
        raise ValueError("invalid_onecode_delivery "+type(exc).__name__) from exc

