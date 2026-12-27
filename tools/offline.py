"""Read-only checks for the public source snapshot. No DDS, cameras or motion."""
import argparse
import contextlib
import io
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "development/RSI-3.0-OneCode-20261227"
ADAPTER = PROJECT / "adapter"
RUNTIME = ADAPTER / "runtime3"


def offline_only(name, args):
    if name in {"subprocess.Popen", "os.system", "socket.connect", "socket.bind", "socket.sendto"}:
        raise RuntimeError(f"Offline operation refused: {name}")


def r1_contract():
    """Check the published R1 schema without importing a site or motion module."""
    from packages import strict
    from rsi_code.contracts import digest
    from jsonschema import Draft202012Validator

    profile = strict((ADAPTER / "r1/profile.json").read_bytes())
    tools = strict((PROJECT / "candidates/ready_grip/tools.json").read_bytes())
    if set(tools) != {"observe", "change_stance", "preview_bimanual", "move_bimanual"}:
        raise ValueError("R1 tool set changed")
    for definition in tools.values():
        Draft202012Validator.check_schema(definition["parameters"])
    if digest(tools) != profile["dependencies"]["tool_contract"]:
        raise ValueError("R1 profile and tool schema differ")
    return profile["dependencies"]


def verify_contracts():
    from packages import METHODS, service_for, strict
    from rsi_code.contracts import digest
    from jsonschema import Draft202012Validator

    registry = strict((RUNTIME / "capabilities.json").read_bytes())
    seen = set()
    names = set()
    for selector, folder, count in (
        ("chair_approach_grip", "examples/chair_approach_grip-g0001", 4),
        ("chair_push", "examples/chair_push-c0006", 8),
        ("putin_oven2", "candidates/putin_oven2", 9),
    ):
        tools = strict((PROJECT / folder / "tools.json").read_bytes())
        fingerprint = digest(tools)
        route = registry["protocols"][fingerprint]["route"]
        if len(tools) != count:
            raise ValueError(f"Unexpected tool count for {selector}")
        for name, definition in tools.items():
            Draft202012Validator.check_schema(definition["parameters"])
            if METHODS[route].get(service_for(route, name)) != name:
                raise ValueError(f"Service mismatch: {selector}/{name}")
        seen.add(fingerprint)
        names.update(tools)
        print(f"{selector}: {len(tools)} tools, contract {fingerprint[:12]}")
    if len(names) != 12 or seen != set(registry["protocols"]):
        raise ValueError("Public contract matrix changed")
    print("R1 ready_grip: 4 tools, contract", r1_contract()["tool_contract"][:12])


def check():
    verify_contracts()
    sys.path[:0] = [str(RUNTIME / "tests"), str(ADAPTER / "stationary/ready3")]
    import test_custody
    import test_preflight

    loader = unittest.TestLoader()
    suite = unittest.TestSuite([loader.loadTestsFromModule(test_preflight)])
    # The remaining custody test uses raw field traces intentionally omitted here.
    for name in loader.getTestCaseNames(test_custody.Custody):
        if name != "test_prior_records":
            suite.addTest(test_custody.Custody(name))
    report = unittest.TextTestRunner(stream=sys.stderr)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        result = report.run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)
    print("No device was queried. Historical trace test excluded.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path, help="Inspect an existing OneCode v2 ZIP or folder locally")
    opts = parser.parse_args()
    sys.addaudithook(offline_only)
    sys.path.insert(0, str(RUNTIME))
    if opts.package is None:
        check()
    else:
        from packages import inspect_package
        info = inspect_package(opts.package)
        summary = {k: info[k] for k in (
            "task_id", "selector", "program_version", "tool_contract", "tool_count",
            "protocol_known", "needs", "unbound", "device_status", "motion_authorized", "dispatchable"
        )}
        # Keep runtime3's routing and permissions unchanged. A matching R1 schema
        # says nothing about the task shell, local build, evidence or deployment.
        reference = r1_contract()
        summary["r1_tool_schema_match"] = (
            info["task_id"] == reference["task"]
            and info["tool_contract"] == reference["tool_contract"]
        )
        print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
