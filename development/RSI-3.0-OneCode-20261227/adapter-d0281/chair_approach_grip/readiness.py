"""Local file evidence only. A matching model never grants a robot session."""
import sys

from bridge3.contracts import PROJECT, ROOT, GRAPH, read, require, sha
from .binding import TASK, MODEL, PROGRAM, TOOLSET

ADAPTER = PROJECT / "adapter"
STATION = ADAPTER/"stationary"
G1 = ROOT/"data/hardware"
PRECHECK = G1/"chair3-preflight-dllz9xnz/receipt.json"
TRAFFIC = G1/"chair3-preflight-a7sfb74h/traffic.json"
V1 = "f16d5ce74f9fbf4306a7f81f98d02e66f8dbe52f3fe295df6f293585c13da531"
C6 = "79f20dd8d94387090610f2b6cadc629dd4ff505b15261d260cb501d0e138a045"
STANDING = "eb7e66a70758b9ca9c59b20c8f6d7cb9fbbec988f7a7c92164f4ed62072fd167"


def listed(folder, path, pin):
    require(sha(path) == pin, "wrong manifest " + str(path))
    index = {}
    for line in path.read_text().splitlines():
        expected, name = line.split("  ",1)
        p = folder/name
        require(p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(folder)
                and name not in index and sha(p) == expected, "file drift: "+name)
        index[name] = expected
    return index


def site_evidence(binding):
    """Re-evaluate saved receipts. Do not invoke the earlier probe or bring up any device."""
    ready = STATION/"ready3"
    previous = listed(STATION, STATION/"SHA256SUMS", STANDING)
    src = listed(ROOT, ready/"SOURCE.sha256", "a0defd0ca80ef1c7d1447ddc42eca862684f623593d1dea1a28ea0ce82366676")
    binfiles = listed(ROOT, ready/"bin/targets.sha256", "4094a77c0d397cb5cda1a668090f7109cee59afb37af6f70459683a86536aa4b")
    require(sha(PRECHECK) == "709f856592a955a0f37a13417139aec273e0c5878597d10852951e96acb82de0"
            and sha(TRAFFIC) == "65339a66265ea5076d587bdb4bbca79e862c902c8468fa116e5ad56433887c1c",
            "field receipt drift")
    check, traffic = read(PRECHECK),read(TRAFFIC)
    old = check["verification"]
    measured, shadow = read(STATION/"measured.json"),read(STATION/"native_shadow.json")
    registry = read(G1/"put_cup-20261217/metatron/robot37.json")
    require(check["exit"] == measured["first_full_exit"] == 3
            and check["physical_commands"] == traffic["physical_commands"] == 0
            and not check["control_acquired"] and not traffic["acquired"]
            and measured["field_exclusive"] is None and not measured["concurrent_with_first_probe"]
            and shadow["alignment"]["support_load_verified"] is None and not shadow["closed_loop_tested"],
            "unexpected legacy evidence")
    require(old["program"] == binding.version["parent_program"] != PROGRAM
            and old["tool_contract"] != TOOLSET and old["controller"] != binding.version["source_release"]
            and old["registered_physical_owner"] is None, "previous precheck identity changed")
    require(old["graph"] == registry["graph_sha256"] == shadow["graph_sha256"] == GRAPH
            and len(set(registry["joint_names"])) == 29 and old["plant_model"] == MODEL
            and all(registry[key] in binfiles.values() for key in ("plan_sha256","fk_sha256","graph_sha256"))
            and MODEL in binfiles.values(), "shared local model or graph mismatch")
    return dict(task=TASK, program=PROGRAM, tool_contract=TOOLSET, classification="archived_site_review_only",
                local_files=dict(previous_stationary=len(previous),source_files=len(src),targets=len(binfiles),
                                 common_graph=GRAPH,common_simulation_model=MODEL,
                                 changes=["task","program","tool_contract","controller","terminal_condition"]),
                previous_preflight=dict(task="chair_push",program=old["program"],tool_contract=old["tool_contract"],
                    receipt=sha(PRECHECK), later_traffic=sha(TRAFFIC), exit=check["exit"],
                    blockers=measured["observed_blockers"], tick_skips=measured["tick_skips"],
                    historical_slots={hz:{k:row[k] for k in ("checks","at_start_valid","at_start_unavailable")}
                                      for hz,row in measured["slots"].items()},
                    separate_traffic_counts=traffic["counts"], simultaneous=False, transferable=False),
                current_site_probe=False, owner_binding=None, measured_feet=None,
                camera_registration=None, contact_and_slip=None, synchronized_fresh_streams=None,
                exclusive_writer=None, per_substep_ack=None, native_hold_and_handover=None,
                motion_confirmation=None, simulation_only=True, physical_commands=0,
                hardware_ready=False, action_authorized=False, automatic_recovery_performed=False)


def previous_stationary():
    """Exercise the pinned numeric parser and scope fixtures separately from the old revision assertion."""
    from bridge3.contracts import CHAIR, Contract
    saved = read(STATION/"checks.json")
    sys.path.insert(0,str(STATION))
    try:
        import adapter_checks as old
        require(old.HERE==STATION and old.parser_checks()==saved["receipt_tests"],"old parser tests")
        c6 = Contract(CHAIR,public_run=PROJECT/"runs/r3-c0006-13316")
        require(c6.program.version==saved["program"],"stationary candidate differs")
        counts = {}
        for name,case in saved["cases"].items():
            for _ in range(case["cases"]):
                require(dict(cases=case["cases"],**old.offline_case(c6,name))==case,"old fixture "+name)
            counts[name] = case["cases"]
        return dict(parser=len(saved["receipt_tests"]),fixtures=counts,
                    historical_source_assertion_satisfied=False)
    finally:
        sys.path.remove(str(STATION))


def previous_tasks():
    """Preserve v1 pins and report the exact upstream deltas separately."""
    from checks import verify as original
    from bridge3.contracts import SPECS, Contract
    v1 = listed(ADAPTER,ADAPTER/"DELIVERY.sha256",V1)
    prefix = ADAPTER/"approach_grip"
    c6 = listed(prefix,prefix/"SHA256SUMS",C6)
    root = ADAPTER/"evidence/v1"
    old, current = read(root/"sources.json"), original.source_files()
    changes = {k:dict(before=old.get(k),now=current.get(k)) for k in sorted(set(old)|set(current))
               if old.get(k) != current.get(k)}
    want = {str((PROJECT/name).relative_to(ROOT)):pin for name,pin in (
        ("ADAPTER_HANDOFF.zh-CN.md","b3526323604a3845ca1580b41dfa277a96a70548baac0e8070a2c268ece288d3"),
        ("onecode.py","7e40a7f7b844692b64402f6f5e5d64dd322e0bcaf6497078bb95102a0d8001fa"))}
    require({k:v["now"] for k,v in changes.items()} == want, "unreviewed change in previous inputs")
    out = original.Output(None)
    return dict(v1_files=len(v1), prefix_files=len(c6), archived_v1=original.check_manifest(root),
                stationary=previous_stationary(),
                inputs=original.check_inputs(root), v1_source_exact_match=False, source_changes=changes,
                v1_unit=original.unit_checks(out),
                v1_cases=original.safety_cases(out, {name:Contract(name) for name in SPECS}))

