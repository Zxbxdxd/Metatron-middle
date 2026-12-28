"""Read-only checks for the public source snapshot. No DDS, cameras or motion."""
import argparse
import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "development/RSI-3.0-OneCode-20261227"
ADAPTER = PROJECT / "adapter"
RUNTIME = ADAPTER / "runtime3"
CATALOG = ROOT / "onecodes"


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


def inspect(path):
    from packages import inspect_package
    info = inspect_package(path)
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
    return summary


def trial_summary(folder, trial):
    """Link the recorded numbers to the verified receipts without scoring again."""
    from packages import strict
    evidence = folder / "evidence" / trial["id"]
    result = strict((evidence / "result.json").read_bytes())
    if result["task"] == "d01_right_lift":
        review = strict((evidence / "review.json").read_bytes())
        metrics = {key: result["metrics"][key] for key in
                   ("terminal_rise_mm", "hand_table_s", "independent_hold")}
        metrics.update({key: review["measured"][key] for key in
                        ("hold_s", "scope", "stage_accepted", "full_accepted")})
    else:
        metrics = {key: result[key] for key in ("both", "samples", "wheel_m", "stable_hold_s")
                   if key in result}
    return dict(trial, evidence=evidence.relative_to(ROOT).as_posix(), recorded_metrics=metrics)


def verified_catalog():
    """Verify bundled records only. Never import an external package or its verifier."""
    from packages import strict
    pins = {"SHA256SUMS": "52d6253c9de27934fba0497a69d38fac0f569e9f4b199c09adedef7c22fa68c2",
            "verify.py": "94b425207f24966cba4d320b4b32c3764c27d95279b466ffbfb999b8c6773a4c"}
    for name, pin in pins.items():
        path = CATALOG / name
        if path.resolve() != path or hashlib.sha256(path.read_bytes()).hexdigest() != pin:
            raise ValueError(f"Unexpected bundled file: {name}")
    spec = importlib.util.spec_from_file_location("_sealed_catalog", CATALOG / "verify.py")
    verifier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(verifier)
    with contextlib.redirect_stdout(io.StringIO()):
        verifier.verify()
    index = strict((CATALOG / "index.json").read_bytes())
    registry = strict((RUNTIME / "capabilities.json").read_bytes())
    if index["production_release"] is not False or index["graph"] != registry["graph"]:
        raise ValueError("Unexpected release scope or graph")
    catalog = {}
    for entry in index["programs"]:
        folder = CATALOG / entry["folder"]
        code = folder.name.split("-", 1)[0]
        if code in catalog or entry["simulation_only"] is not True or entry["robot_output"] is not False:
            raise ValueError(f"Invalid catalog scope: {code}")
        summary = inspect(folder)
        for field in ("task_id", "tool_contract", "tool_count", "program_version", "selector"):
            if summary[field] != entry[field]:
                raise ValueError(f"{code}: adapter and index disagree on {field}")
        if summary["motion_authorized"] or summary["dispatchable"] or summary["device_status"] != "not_queried":
            raise ValueError("Offline intake cannot authorize execution")
        catalog[code] = dict(summary, id=code, group=entry["group"], path=folder.relative_to(ROOT).as_posix(),
                             simulation_only=True, robot_output=False, production_release=False,
                             tools=entry["tool_names"], accepted_terminal=entry["accepted_terminal"],
                             release_in_task=entry["release_in_task"],
                             trials=[trial_summary(folder, row) for row in entry["runs"]])
    return catalog


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--package", type=Path, help="Inspect one OneCode v2 ZIP or folder locally")
    source.add_argument("--onecode", metavar="ID", help="Check catalog and inspect one ID, or all")
    opts = parser.parse_args()
    sys.addaudithook(offline_only)
    sys.path.insert(0, str(RUNTIME))
    try:
        if opts.package is not None:
            report = inspect(opts.package)
        elif opts.onecode is not None:
            catalog = verified_catalog()
            if opts.onecode == "all":
                report = catalog
            elif opts.onecode in catalog:
                report = catalog[opts.onecode]
            else:
                parser.error("Choose all or " + ", ".join(catalog))
        else:
            check()
            catalog = verified_catalog()
            print(f"Verified {len(catalog)} OneCodes / {sum(len(x['trials']) for x in catalog.values())} "
                  "archived trials. No tasks executed.")
            return
        print(json.dumps(report, ensure_ascii=False, indent=2))
    except (OSError, ValueError, TypeError, KeyError, SyntaxError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
