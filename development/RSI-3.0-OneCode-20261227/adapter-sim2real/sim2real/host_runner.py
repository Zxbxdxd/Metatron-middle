"""Isolated OneCode v2 host process using the exact simulation host_api.

Runs in its own Python process so host modules (rsi_code, harness_releases,
RPent) never collide with worker modules (rsi_sim2real, rsi_oven2, rsi_chair_push).
Communicates with the worker/field process via JSON lines on stdin/stdout.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sys
import tempfile

from .config import SIM_EXPORT_ROOT, ensure, plain
from .package_loader import resolve_case_or_package


class _MemoryLog:
    def __init__(self):
        self.count = 0
        self.events = []

    def event(self, kind, **kwargs):
        self.count += 1
        self.events.append(dict(id=str(self.count), kind=kind, **kwargs))
        return str(self.count)


class PipeBackend:
    """RPC client backend speaking exact simulation JSON-line commands to FieldPlant."""

    operation_simulation = False
    forward_only = True

    def __init__(self, contract: dict, initial_obs: dict, tx, rx):
        self.catalog = copy.deepcopy(contract)
        self.obs = copy.deepcopy(initial_obs)
        self.tx = tx
        self.rx = rx
        self.calls = []

    def api(self):
        return copy.deepcopy(self.catalog)

    def observe(self):
        return copy.deepcopy(self.obs)

    def call(self, name: str, **args):
        pkt = dict(command=name, args=args)
        self.tx.write(json.dumps(pkt, default=plain, allow_nan=False) + "\n")
        self.tx.flush()
        line = self.rx.readline()
        ensure(bool(line), "worker_rpc_closed")
        msg = json.loads(line)
        if "error" in msg and "result" not in msg:
            raise RuntimeError(msg["error"])
        result = msg["result"]
        if result.get("observation") is not None:
            self.obs = copy.deepcopy(result["observation"])
        self.calls.append(dict(seq=msg.get("seq"), command=name, args=args, status=result.get("status")))
        return result


def run_host(
    case_name: str,
    *,
    package_path: Path | None = None,
    candidate_path: Path | None = None,
    tools_path: Path | None = None,
    tx=None,
    rx=None,
) -> dict:
    """Execute any sealed or custom OneCode v2 Program through exact simulation Runner/Robot."""
    tx = tx or sys.stdout
    rx = rx or sys.stdin

    resolved = resolve_case_or_package(case_name, package_path)
    if str(SIM_EXPORT_ROOT) not in sys.path:
        sys.path.insert(0, str(SIM_EXPORT_ROOT))
    from portable import host, read, sha

    x = host(resolved["base_case"])
    host_overlay = resolved.get("host_overlay")
    if host_overlay and Path(host_overlay).is_dir():
        for mod_name in [k for k in list(sys.modules) if k == "rsi_code" or k.startswith("rsi_code.")]:
            sys.modules.pop(mod_name, None)
        if str(host_overlay) not in sys.path:
            sys.path.insert(0, str(host_overlay))
    from rsi_code.contracts import Program
    from rsi_code.executor import RpentExecutor
    from rsi_code.experiment_access import guard_executor
    from rsi_code.helpers import source_digest
    from rsi_code.runner import Robot

    tools_file = tools_path if tools_path is not None else Path(resolved["tools_path"])
    cand_file = candidate_path if candidate_path is not None else Path(resolved["candidate_path"])
    seal_file = Path(resolved["seal_path"])
    ensure(tools_file.is_file(), f"missing_tools_{tools_file}")
    ensure(cand_file.is_file(), f"missing_candidate_{cand_file}")
    contract = read(tools_file)
    doc = read(cand_file)
    if "cell_helpers" in doc and resolved["kind"] != "purefive_case":
        ensure(source_digest() == doc["cell_helpers"]["source"], "helper_source_digest_mismatch")
    program = Program(doc)
    if candidate_path is None and seal_file.is_file():
        if resolved["kind"] == "purefive_case":
            # Already SHA-256 verified against PUREFIVE_EXPORT_ROOT/SHA256SUMS in resolve_case_or_package.
            pass
        elif resolved["kind"] == "program_dir":
            seal = read(seal_file)
            expected_ver = seal.get("program_version") or seal.get("program_sha256")
            ensure(
                program.version == expected_ver
                and sha(cand_file) == seal["program_file_sha256"]
                and (tools_path is not None or sha(tools_file) == seal["tool_file_sha256"]),
                "program_dir_manifest_mismatch",
            )
        else:
            seal = read(seal_file)
            ensure(program.version == seal["program"] and sha(cand_file) == seal["sha256"], "candidate_seal_mismatch")

    # Wait for worker ready handshake with initial real/mock observation.
    ready_line = rx.readline()
    ensure(bool(ready_line), "missing_worker_ready")
    ready = json.loads(ready_line)
    ensure(ready.get("kind") == "ready" and "observation" in ready, "bad_worker_ready")

    backend = PipeBackend(contract, ready["observation"], tx, rx)
    log = _MemoryLog()
    context: dict = {}
    stage_reports = []
    error = None

    with tempfile.TemporaryDirectory(prefix="sim2real-host-exec-") as tmp:
        executor = guard_executor(RpentExecutor(Path(tmp)))
        for stage in doc["stages"]:
            stage_id = stage["id"]
            cells = stage.get("cells") or []
            if not cells:
                continue
            for cell in cells:
                code = cell.get("code", "")
                if not code.strip():
                    continue
                robot = Robot(backend, log, f"field-{stage_id}-{cell['id']}", lambda: None, lambda: None)
                res = executor.run(code, robot, backend.observe(), context)
                exc = res.get("exception")
                stage_reports.append(
                    dict(
                        stage=stage_id,
                        cell=cell["id"],
                        exception=str(exc) if exc else None,
                    )
                )
                if exc:
                    error = f"{stage_id}/{cell['id']}: {str(exc)[:400]}"
                    break
                context = res["context"]
            if error:
                break

    # Signal clean close to worker.
    try:
        tx.write(json.dumps({"command": "close"}) + "\n")
        tx.flush()
    except OSError:
        pass

    return dict(
        case=case_name,
        package=resolved["package_path"],
        support_extension=resolved["support_extension"],
        program_version=program.version,
        task_id=doc.get("task_id"),
        stages=stage_reports,
        tools=[c["command"] for c in backend.calls],
        call_count=len(backend.calls),
        calls=backend.calls,
        error=error,
        physical_acceptance=None,
        task_success=False,
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--case", default="D12")
    ap.add_argument("--package", type=Path, default=None)
    ap.add_argument("--candidate", type=Path, default=None)
    ap.add_argument("--tools", type=Path, default=None)
    ap.add_argument("--summary-out", type=Path, default=None)
    args = ap.parse_args()
    summary = run_host(
        args.case,
        package_path=args.package,
        candidate_path=args.candidate,
        tools_path=args.tools,
    )
    if args.summary_out:
        args.summary_out.write_text(json.dumps(summary, default=plain, ensure_ascii=False, indent=2) + "\n")
    return 0 if summary["error"] is None else 2


if __name__ == "__main__":
    raise SystemExit(main())
