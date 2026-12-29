"""Fresh, self-checking evidence directory. Never replace an old report."""
from __future__ import annotations

import gzip
import json
from pathlib import Path

import numpy as np

from bridge3.contracts import INPUTS, PROJECT, ROOT, canonical, read, require, sha

ADAPTER = PROJECT / "adapter"


def check_manifest(root):
    root = Path(root).resolve()
    manifest = root / "SHA256SUMS"
    listed = set()
    for line in manifest.read_text().splitlines():
        expected, file = line.split(maxsplit=1)
        path = root / file
        require(path.resolve().is_relative_to(root) and not path.is_symlink()
                and file not in listed and sha(path) == expected, "evidence mismatch: " + file)
        listed.add(file)
    actual = {str(p.relative_to(root)) for p in root.rglob("*") if p.is_file() and p != manifest}
    require(listed == actual and "summary.json" in listed and "sources.json" in listed, "file list changed")
    return dict(files=len(listed), sha256=sha(manifest))


def source_files():
    result = [ADAPTER / "verify.sh", PROJECT / "ADAPTER_HANDOFF.zh-CN.md", PROJECT / "onecode.py"]
    for name in ("bridge3", "checks"):
        result.extend((ADAPTER / name).glob("*.py"))
    result.extend(p for p in INPUTS.rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    for key in ("rsi_onepass_a4/experiment", "rsi_middle_adapter/routes/r08",
                "rsi_code/contracts", "rsi_code/runner", "rsi_code/experiment_access",
                "rsi_code/operation_state", "rsi_code/execution_budget", "rsi_code/executor",
                "rsi_code/store", "rsi_code/planning", "rsi_chair_push/public",
                "rsi_oven2/public", "rsi_oven2/routing"):
        result.append(ROOT / "src" / (key + ".py"))
    legacy = ROOT / "tmp/baseline2-20261226-1652/adapter"
    result.extend([legacy/"rsi_middle_adapter/routes/oven2_api.json",
                   legacy/"evidence/oven2-route-replay.json", legacy/"evidence/r08-replay-rebind.json"])
    return {str(p.relative_to(ROOT)): sha(p) for p in sorted(result)}


def check_inputs(root):
    """Recheck the receipt manifests, worker payloads, host ledgers and bound programs."""
    from bridge3.contracts import Contract, SPECS
    from .history import CLOSED, INTERRUPTED, additional_closed, deployment, verify_receipt
    from .host import HostLedger
    summary = read(root / "summary.json")
    known = {spec.job:spec for spec in SPECS.values()}
    other = summary.get("additional_closed_inputs", {})
    count = calls = 0
    for item in summary.get("archives", []):
        key = item["run"]
        require(key in known or key in CLOSED or key in INTERRUPTED or key in other, "archive selection")
        if key in other:
            require(other[key] == additional_closed(key), "additional archive changed")
        data = read(root / "archives" / (key + ".json"))
        if key in known:
            spec = known[key]
            folder, pin, release = spec.receipt, spec.archive, spec.release
            Contract(spec.name)
        else:
            release = PROJECT / "runs" / key
            folder = release / "job/receipt"
            pin = {**CLOSED, **INTERRUPTED, **other}[key]
            bound = Contract(item["route"], archived_run=release)
            require(deployment(release,bound) == data["binding"], "deployment changed")
        verified = verify_receipt(folder,pin,read(release / "release.json"))
        require(verified == data["verified"], "recorded archive drift")
        require(gzip.decompress((root / "raw" / (key+".json.gz")).read_bytes())
                == (folder/"tools.json").read_bytes(), "worker raw bytes differ")
        require(HostLedger(folder).hashes == data["host_ledger"]["input_hashes"], "host ledger changed")
        if "original_report_sha256" in data:
            require(sha(folder.parent/"report.json") == data["original_report_sha256"]
                    and sha(folder.parent/"service-times.json") == data["wall"]["service_times_sha256"],
                    "original timing or judgment changed")
        count += verified["files_verified"]
        calls += item["records"]
    return dict(receipt_files=count, recorded_calls=calls)


class Output:
    def __init__(self, directory):
        self.root = None if directory is None else Path(directory).resolve()
        if self.root:
            self.root.mkdir(exist_ok=False, parents=True)

    def path(self, key):
        path = self.root / key
        require(path.resolve().is_relative_to(self.root) and not path.exists(), "unsafe evidence path")
        path.parent.mkdir(exist_ok=True, parents=True)
        return path

    def save(self, key, value):
        if self.root:
            path = self.path(key)
            if key.endswith(".gz"):
                data = canonical(value).encode("utf8")
                path.write_bytes(gzip.compress(data, compresslevel=6, mtime=0))
                require(gzip.decompress(path.read_bytes()) == data, "compressed evidence differs")
            else:
                path.write_text(json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2,
                                           allow_nan=False) + "\n")
                require(canonical(json.loads(path.read_bytes())) == canonical(value), "evidence differs")

    def raw(self, key, original):
        if self.root:
            path = self.path(key)
            blob = original.read_bytes()
            path.write_bytes(gzip.compress(blob, compresslevel=6, mtime=0))
            require(gzip.decompress(path.read_bytes()) == blob, "raw recording differs")

    def arrays(self, key, values):
        if self.root:
            path = self.path(key)
            np.savez_compressed(path, **values)
            with np.load(path, allow_pickle=False) as z:
                require(all(np.array_equal(z[k],v) for k,v in values.items()), "array evidence differs")

    def seal_files(self):
        # Checksums only, no A4 signature, grant or publication.
        if not self.root:
            return
        files = sorted(p for p in self.root.rglob("*") if p.is_file())
        self.path("SHA256SUMS").write_text("".join(
            sha(p) + "  " + str(p.relative_to(self.root)) + "\n" for p in files))
        return check_manifest(self.root)
