"""Generic loader for delivered RSI 3.0 OneCode v2 ZIP packages (chair, door, cup, future tasks).

Extracts sealed `OneCode/{candidate.json, tools.json, release.json,
candidate-seal.json}`, `OneCode/worker-sources.json.xz`, and any bundled
`host/*.py` helper overrides into a private content-addressed cache inside
`adapter-sim2real/.pkg_cache/` (never touching `delivery/` or
`RSI3-OneCode-to-Metatron-20261229/`), resolving base cases dynamically from
`CASES.json` / worker namespace and verifying every imported worker module's
SHA-256 against the package's own `release.json`.
"""
from __future__ import annotations

import hashlib
import importlib
import json
import lzma
import os
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
import zipfile

from .config import (
    ADAPTER_ROOT,
    PROJECT_ROOT,
    PUREFIVE_EXPORT_ROOT,
    PUREFIVE_PROTOCOL,
    REPO_ROOT,
    SIM_EXPORT_ROOT,
    WS_ROOT,
    ensure,
    sha256_file,
)

_WS_DELIVERY_DIR = WS_ROOT / "development" / "RSI-3.0-OneCode-20261227" / "delivery"
DELIVERY_DIR = _WS_DELIVERY_DIR if _WS_DELIVERY_DIR.is_dir() else (PROJECT_ROOT / "delivery")
REPO_DELIVERIES_DIR = REPO_ROOT / "deliveries"
_EXPORT_PASSED_PROGRAMS = WS_ROOT / "exports" / "RSI-3.0-Passed-OneCodes-20261228" / "programs"
_REPO_PASSED_PROGRAMS = REPO_ROOT / "onecodes" / "programs"
PASSED_PROGRAMS_DIR = _EXPORT_PASSED_PROGRAMS if _EXPORT_PASSED_PROGRAMS.is_dir() else _REPO_PASSED_PROGRAMS
PKG_CACHE_DIR = ADAPTER_ROOT / ".pkg_cache"
EXTRACT_MARKER = ".extracted_ok_v2"

# First-class purefive (`onecode-pure-five/1`, support51/52) cases from RSI3-PureFive-Deploy-20261230
# or the repo-bundled `deliveries/d12-purefive-standing-grip` snapshot.
PUREFIVE_CASE_ALIASES: dict[str, dict] = {
    "D12": dict(
        root=PUREFIVE_EXPORT_ROOT,
        candidate_rel="example/OneCode.json",
        tools_rel="example/tools.json",
        task="chair_approach_grip",
        base_case="D0449",
        support_extension="support51",
    ),
}

# Named shortcuts for delivered RSI 3.0 OneCode packages outside SIM_EXPORT_ROOT/CASES.json.
DELIVERY_CASE_ALIASES: dict[str, Path] = {
    "D0444": DELIVERY_DIR / "RSI3-D0444-DirectGrip.zip",
    "D0457": DELIVERY_DIR / "RSI3-D0457-UprightCup.zip",
    "D0468": DELIVERY_DIR / "RSI3-D0468-StationaryGrip.zip",
    "D0477": DELIVERY_DIR / "RSI3-D0477-AdaptiveLeftGrip.zip",
    "D0488": DELIVERY_DIR / "RSI3-D0488-UprightCup-HandsClear.zip",
    "D0499": DELIVERY_DIR / "RSI3-D0499-UprightCup-Recovery.zip",
    "D0280": REPO_DELIVERIES_DIR / "d0280-standing-grip-r3-13316" / "RSI3-StandingGrip-r3-d0280-13316.zip",
    "D0281": REPO_DELIVERIES_DIR / "d0281-standing-grip-r3-13316" / "RSI3-StandingGrip-r3-d0281-13316.zip",
    "D0306": REPO_DELIVERIES_DIR / "d0306-microwave-open-only-r3-512231" / "OneCode-microwave_open_only-r3-d0306-512231.zip",
    "D0334": REPO_DELIVERIES_DIR / "d0334-standing-grip-agent-candidate" / "RSI3-D0334-StandingGrip-Agent-Candidate.zip",
}

# Named shortcuts for verified standalone OneCode program directories (onecode.json + tools.json + manifest.json).
PROGRAM_DIR_ALIASES: dict[str, Path] = {
    "C0020": PASSED_PROGRAMS_DIR / "c0020-chair-push",
}

# Explicit base export case for legacy/passed OneCode tasks whose task_id differs from SIM_EXPORT_ROOT/CASES.json.
TASK_BASE_OVERRIDES: dict[str, str] = {
    "chair_push": "D0449",
}

# Fallback namespace -> export base case when a brand-new unseen task name arrives.
NAMESPACE_DEFAULT_BASE: dict[str, str] = {
    "rsi_chair_push": "D0449",
    "rsi_oven2": "D0452",
    "rsi_cola": "D0453",
}


def _export_cases() -> dict:
    return json.loads((SIM_EXPORT_ROOT / "CASES.json").read_bytes())


def _support_num(ver: str | None) -> int:
    if not ver or not isinstance(ver, str):
        return 0
    digits = "".join(ch for ch in ver if ch.isdigit())
    return int(digits) if digits else 0


def _resolve_base_case(task_id: str, extracted_root: Path | None = None) -> str:
    """Dynamically pick the best matching export base case for any task_id or worker namespace."""
    cases = _export_cases()
    if task_id in TASK_BASE_OVERRIDES and TASK_BASE_OVERRIDES[task_id] in cases:
        return TASK_BASE_OVERRIDES[task_id]
    # 1. Exact task match from SIM_EXPORT_ROOT/CASES.json (prefer highest supportXX + candidate/full_records).
    matches = [
        (
            _support_num(meta.get("version")),
            1 if meta.get("full_records") else 0,
            1 if meta.get("candidate") else 0,
            cid,
        )
        for cid, meta in cases.items()
        if meta.get("task") == task_id
    ]
    if matches:
        matches.sort(reverse=True)
        return matches[0][3]

    # 2. Brand-new unseen task name: infer from extracted worker-sources namespace (e.g. rsi_oven2 / rsi_chair_push).
    if extracted_root is not None:
        w_dir = extracted_root / "worker"
        for ns, base_cid in NAMESPACE_DEFAULT_BASE.items():
            if (w_dir / ns).is_dir() and base_cid in cases:
                return base_cid
        # Any worker package containing motion_direct.py falls back to D0452 (most complete modern base).
        if list(w_dir.glob("*/motion_direct.py")) and "D0452" in cases:
            return "D0452"

    # 3. Last-resort modern fallback (never block a new task on a stale whitelist).
    return "D0452" if "D0452" in cases else sorted(cases.keys())[-1]


def _build_host_overlay(zip_names: set[str], zf: zipfile.ZipFile, dest_root: Path) -> Path | None:
    """Overlay package-bundled host/*.py onto support23 rsi_code/helpers so source_digest() matches bit-for-bit."""
    host_py = [n for n in zip_names if n.startswith("host/") and n.endswith(".py")]
    if not host_py:
        return None
    base_src = SIM_EXPORT_ROOT / "development" / "RSI-3.0-OneCode-20261227" / "support23" / "src"
    base_rsi_code = base_src / "rsi_code"
    if not base_rsi_code.is_dir():
        return None

    overlay = dest_root / "host_overlay"
    shutil.copytree(base_rsi_code, overlay / "rsi_code")
    base_recovery = base_src / "rsi_sim2real" / "recovery.py"
    if base_recovery.is_file():
        (overlay / "rsi_sim2real").mkdir(parents=True, exist_ok=True)
        shutil.copy2(base_recovery, overlay / "rsi_sim2real" / "recovery.py")

    helpers_dir = overlay / "rsi_code" / "helpers"
    existing_helpers = {p.name for p in helpers_dir.glob("*.py")}
    for n in host_py:
        fname = n.split("/", 1)[1]
        if fname == "__init__.py":
            continue
        if fname in existing_helpers:
            (helpers_dir / fname).write_bytes(zf.read(n))
    return overlay


def _purefive_checksums(root: Path) -> dict[str, str]:
    manifest = root / "SHA256SUMS"
    ensure(manifest.is_file(), f"missing_purefive_sha256sums_{manifest}")
    out = {}
    for line in manifest.read_text().splitlines():
        digest_hex, rel = line.split("  ", 1)
        out[rel] = digest_hex
    return out


def resolve_case_or_package(case_name: str, package_path: Path | None = None) -> dict:
    """Resolve a PureFive case (D12), SIM_EXPORT_ROOT case, delivered ZIP package, or program dir."""
    if package_path is None and case_name in PUREFIVE_CASE_ALIASES:
        spec = PUREFIVE_CASE_ALIASES[case_name]
        pf_root = Path(spec["root"]).resolve()
        sums = _purefive_checksums(pf_root)
        cand_p = pf_root / spec["candidate_rel"]
        tools_p = pf_root / spec["tools_rel"]
        ensure(cand_p.is_file(), f"missing_purefive_candidate_{cand_p}")
        ensure(tools_p.is_file(), f"missing_purefive_tools_{tools_p}")
        ensure(sha256_file(cand_p) == sums[spec["candidate_rel"]], "purefive_candidate_sha_mismatch")
        ensure(sha256_file(tools_p) == sums[spec["tools_rel"]], "purefive_tools_sha_mismatch")
        base_case = spec["base_case"]
        return dict(
            kind="purefive_case",
            case=case_name,
            base_case=base_case,
            task=spec["task"],
            support_extension=spec["support_extension"],
            translation_protocol=PUREFIVE_PROTOCOL,
            strict_purefive=True,
            package_path=str(pf_root),
            package_sha256=sums[spec["candidate_rel"]],
            extracted_root=str(pf_root),
            candidate_path=str(cand_p),
            tools_path=str(tools_p),
            seal_path=str(pf_root / "SHA256SUMS"),
            release_path=str(SIM_EXPORT_ROOT / "cases" / base_case / "release.json"),
            worker_overlay=None,
            host_overlay=None,
        )

    if package_path is None and case_name in DELIVERY_CASE_ALIASES:
        package_path = DELIVERY_CASE_ALIASES[case_name]
    elif package_path is None and case_name in PROGRAM_DIR_ALIASES:
        package_path = PROGRAM_DIR_ALIASES[case_name]

    if package_path is not None:
        pkg = Path(package_path).resolve()
        if pkg.is_dir():
            onecode_p = pkg / "onecode.json"
            tools_p = pkg / "tools.json"
            manifest_p = pkg / "manifest.json"
            ensure(onecode_p.is_file(), f"missing_program_onecode_{onecode_p}")
            ensure(tools_p.is_file(), f"missing_program_tools_{tools_p}")
            ensure(manifest_p.is_file(), f"missing_program_manifest_{manifest_p}")
            manifest = json.loads(manifest_p.read_bytes())
            ensure(
                sha256_file(onecode_p) == manifest["program_file_sha256"],
                f"program_onecode_sha_mismatch_{onecode_p}",
            )
            ensure(
                sha256_file(tools_p) == manifest["tool_file_sha256"],
                f"program_tools_sha_mismatch_{tools_p}",
            )
            task_id = manifest["task_id"]
            base_case = _resolve_base_case(task_id)
            return dict(
                kind="program_dir",
                case=case_name,
                base_case=base_case,
                task=task_id,
                support_extension=manifest.get("original_selector") or task_id,
                package_path=str(pkg),
                package_sha256=manifest["program_file_sha256"],
                extracted_root=str(pkg),
                candidate_path=str(onecode_p),
                tools_path=str(tools_p),
                seal_path=str(manifest_p),
                release_path=str(SIM_EXPORT_ROOT / "cases" / base_case / "release.json"),
                worker_overlay=None,
                host_overlay=None,
                manifest=manifest,
            )

        ensure(pkg.is_file(), f"missing_package_{pkg}")
        extracted = extract_package(pkg)
        rel = json.loads((extracted / "OneCode" / "release.json").read_bytes())
        task_id = rel["task"]
        base_case = _resolve_base_case(task_id, extracted)
        host_overlay = extracted / "host_overlay"
        return dict(
            kind="package",
            case=case_name,
            base_case=base_case,
            task=task_id,
            support_extension=rel.get("support_extension"),
            package_path=str(pkg),
            package_sha256=extracted.name,
            extracted_root=str(extracted),
            candidate_path=str(extracted / "OneCode" / "candidate.json"),
            tools_path=str(extracted / "OneCode" / "tools.json"),
            seal_path=str(extracted / "OneCode" / "candidate-seal.json"),
            release_path=str(extracted / "OneCode" / "release.json"),
            worker_overlay=str(extracted / "worker"),
            host_overlay=str(host_overlay) if host_overlay.is_dir() else None,
        )

    cases = _export_cases()
    ensure(case_name in cases, f"unknown_case_{case_name}")
    meta = cases[case_name]
    folder = SIM_EXPORT_ROOT / "cases" / case_name
    return dict(
        kind="export_case",
        case=case_name,
        base_case=case_name,
        task=meta["task"],
        support_extension=meta.get("version"),
        package_path=None,
        package_sha256=None,
        extracted_root=str(folder),
        candidate_path=str(folder / "job" / "candidate.json"),
        tools_path=str(folder / "tools.json"),
        seal_path=str(folder / "job" / "candidate-seal.json"),
        release_path=str(folder / "release.json"),
        worker_overlay=None,
        host_overlay=None,
        case_meta=meta,
    )


def extract_package(zip_path: Path) -> Path:
    """Atomically extract OneCode metadata, worker-sources overlay, and host helper overlay."""
    pkg = Path(zip_path).resolve()
    digest = sha256_file(pkg)[:16]
    dest = PKG_CACHE_DIR / digest
    marker = dest / EXTRACT_MARKER
    if marker.is_file():
        return dest

    PKG_CACHE_DIR.mkdir(parents=True, exist_ok=True)
    tmp_dir = Path(tempfile.mkdtemp(prefix=f".tmp-{digest}-", dir=PKG_CACHE_DIR))
    try:
        with zipfile.ZipFile(pkg) as zf:
            names = set(zf.namelist())
            for req in (
                "OneCode/candidate.json",
                "OneCode/tools.json",
                "OneCode/release.json",
                "OneCode/worker-sources.json.xz",
            ):
                ensure(req in names, f"package_missing_{req}")

            oc_dir = tmp_dir / "OneCode"
            oc_dir.mkdir(parents=True, exist_ok=True)
            for item in (
                "OneCode/candidate.json",
                "OneCode/tools.json",
                "OneCode/release.json",
                "OneCode/candidate-seal.json",
                "OneCode/harness.json",
                "OneCode/binding.json",
            ):
                if item in names:
                    (tmp_dir / item).write_bytes(zf.read(item))

            rel = json.loads((oc_dir / "release.json").read_bytes())
            ws_doc = json.loads(lzma.decompress(zf.read("OneCode/worker-sources.json.xz")).decode("utf-8"))
            files = ws_doc.get("files") or {}
            ensure(isinstance(files, dict) and bool(files), "empty_worker_sources")

            w_dir = tmp_dir / "worker"
            w_dir.mkdir(parents=True, exist_ok=True)
            for rel_path, content in files.items():
                p = Path(rel_path)
                ensure(not p.is_absolute() and ".." not in p.parts, f"unsafe_worker_path_{rel_path}")
                out_f = w_dir / p
                out_f.parent.mkdir(parents=True, exist_ok=True)
                data = content.encode("utf-8") if isinstance(content, str) else bytes(content)
                out_f.write_bytes(data)
                expected_sha = (rel.get("files") or {}).get(rel_path)
                if expected_sha is not None:
                    actual_sha = hashlib.sha256(data).hexdigest()
                    ensure(actual_sha == expected_sha, f"worker_source_sha_mismatch_{rel_path}")

            # Build host_overlay so newer supportXX packages (D0488/D0499/future) use their exact helpers.
            _build_host_overlay(names, zf, tmp_dir)

        (tmp_dir / EXTRACT_MARKER).write_text(str(pkg) + "\n")
        if dest.exists() and not marker.is_file():
            # Upgrade older v1 cache atomically via swap-aside cleanup.
            old_dir = PKG_CACHE_DIR / f".old-{digest}-{os.getpid()}"
            try:
                os.rename(dest, old_dir)
                shutil.rmtree(old_dir, ignore_errors=True)
            except OSError:
                pass
        try:
            os.rename(tmp_dir, dest)
        except OSError:
            if not marker.is_file():
                raise
            shutil.rmtree(tmp_dir, ignore_errors=True)
        return dest
    except Exception:
        shutil.rmtree(tmp_dir, ignore_errors=True)
        raise


def load_worker_context(case_name: str, package_path: Path | None = None):
    """Load the exact sealed worker conversion modules (export case or delivered ZIP overlay).

    Must be called inside the isolated worker subprocess (Process 2).
    Returns `(worker_ctx, sim_model, resolved_info)`.
    """
    info = resolve_case_or_package(case_name, package_path)
    if str(SIM_EXPORT_ROOT) not in sys.path:
        sys.path.insert(0, str(SIM_EXPORT_ROOT))

    if info["kind"] == "export_case":
        from import_case import worker_api
        from portable import model as load_sim_model

        w_api = worker_api(case_name)
        sim_model = load_sim_model(w_api.case)
        return w_api.case, sim_model, info

    if info["kind"] in ("program_dir", "purefive_case"):
        from import_case import worker_api
        from portable import model as load_sim_model

        w_api = worker_api(info["base_case"])
        sim_model = load_sim_model(w_api.case)
        base_ctx = w_api.case
        patched = SimpleNamespace(**vars(base_ctx))
        patched.release = dict(base_ctx.release, task=info["task"])
        patched.strict_purefive = bool(info.get("strict_purefive", False))
        if info["kind"] == "program_dir":
            patched.program_dir = Path(info["extracted_root"])
            patched.program_manifest = info.get("manifest") or {}
        return patched, sim_model, info

    # Delivered ZIP package: overlay `extracted/worker` on top of matching base export worker,
    # keeping exact `rsi_sim2real` locator and verifying SHA-256 against the package's release.json.
    from portable import ROOT as EXPORT_ROOT, case as export_case, check, model as load_sim_model, read, sha

    base = export_case(info["base_case"])
    pkg_root = Path(info["extracted_root"])
    pkg_worker = Path(info["worker_overlay"])
    rel = read(info["release_path"])
    check(rel.get("simulation_only") and not rel.get("robot_output"), "Simulation release required")

    local_sim2real = EXPORT_ROOT / "src" / "rsi_sim2real"
    expected_mr = (rel.get("files") or {}).get("rsi_sim2real/metatron_runtime.py")
    if expected_mr is not None:
        check(sha(local_sim2real / "metatron_runtime.py") == expected_mr, "Unbound locator")
    os.environ["RSI_CONTROL_PATH"] = str(EXPORT_ROOT / "data/validation/demos1216-20261217/v12/worker")
    sys.path[:0] = [str(pkg_worker), str(base.worker), str(EXPORT_ROOT / "parent/runtime")]

    packages = ["rsi_chair_mobile", "rsi_sim2real", "rsi_cola"]
    entry_src = (pkg_worker / "entry.py") if (pkg_worker / "entry.py").is_file() else (base.worker / "entry.py")
    if "rsi_revo2" in entry_src.read_text():
        packages.append("rsi_revo2")
    def _prioritize(ns_mod, *dirs: Path):
        for d in reversed(dirs):
            if d.is_dir():
                d_str = str(d)
                if d_str in ns_mod.__path__:
                    ns_mod.__path__.remove(d_str)
                ns_mod.__path__.insert(0, d_str)

    for pkg in packages:
        ns = importlib.import_module(pkg)
        _prioritize(ns, pkg_worker / pkg, base.worker / pkg)

    sim = importlib.import_module("rsi_sim2real")
    _prioritize(sim, pkg_worker / "rsi_sim2real", local_sim2real, base.worker / "rsi_sim2real")

    ns_candidates = list(pkg_worker.glob("*/motion_direct.py")) or list(base.worker.glob("*/motion_direct.py"))
    ensure(bool(ns_candidates), "missing_motion_direct_namespace")
    namespace = ns_candidates[0].parent.name
    task_ns = importlib.import_module(namespace)
    _prioritize(task_ns, pkg_worker / namespace, base.worker / namespace)

    x = SimpleNamespace(
        root=pkg_root / "OneCode",
        worker=pkg_worker,
        base_worker=base.worker,
        job=pkg_root / "OneCode",
        receipt=None,
        version=rel.get("support_extension", base.version),
        status=info,
        release=rel,
        assets=base.assets,
        namespace=namespace,
    )
    for k in ("motion_direct", "motion_binding", "motion_reference", "motion_bridge"):
        setattr(x, k, importlib.import_module(f"{namespace}.{k}"))
    for k in ("metatron_runtime", "minimal", "tracking", "native_plant", "compact_approach", "metatron_walk", "sensors"):
        setattr(x, k, importlib.import_module(f"rsi_sim2real.{k}"))

    for mod in (
        x.motion_direct,
        x.motion_reference,
        x.motion_binding,
        x.motion_bridge,
        x.metatron_runtime,
        x.minimal,
        x.tracking,
        x.native_plant,
        x.metatron_walk,
    ):
        rel_key = mod.__name__.replace(".", "/") + ".py"
        if rel_key in rel["files"]:
            check(sha(mod.__file__) == rel["files"][rel_key], "Source identity mismatch " + rel_key)
    check(x.minimal.control_manifest() == rel["control"], "Wrong control contract")

    sim_model = load_sim_model(x)
    return x, sim_model, info
