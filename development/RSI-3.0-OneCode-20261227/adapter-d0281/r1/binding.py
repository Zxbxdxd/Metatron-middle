"""Strict intake for new view-ready OneCode v2. No import of delivered code."""
import ast
import copy
import json
from pathlib import Path
from common import (packages,site,PROJECT,ROOT,HERE,TASK,ensure,signature,RT,bindings)
from field_mount import field_platform
import field_view as view

API="2760b70498819aede63174d7da6e643452505325d56dbebd4992868120004d80"

def normalize(code):
    tree=ast.parse(code)
    assignments=[node for node in tree.body if isinstance(node,ast.Assign) and len(node.targets)==1
                 and isinstance(node.targets[0],ast.Name) and node.targets[0].id=="view_profiles"]
    ensure(len(assignments)==1,"unbound_profiles")
    node=assignments[0]
    profiles=ast.literal_eval(node.value)
    ensure(type(profiles) is list and 1<=len(profiles)<=3,"profile_count")
    for profile in profiles:view.validate_view_path(profile)
    node.value=ast.List(elts=[],ctx=ast.Load())
    for assign in ast.walk(tree):
        if isinstance(assign,ast.Assign) and any(isinstance(x,ast.Name) and x.id=="palms" for x in assign.targets):
            vals=ast.literal_eval(assign.value)
            limits=((.06,.20),(.14,.275),(-.04,.14),(-.45,.95),(1.2,2.8))
            ensure(isinstance(vals,list) and len(vals)==5 and
                   all(type(v) in (int,float) and a<=v<=b for (a,b),v in zip(limits,vals)),"palms_limits")
            assign.value=ast.List(elts=[],ctx=ast.Load())
    return ast.dump(tree,include_attributes=False),profiles

def load(path):
    """Strict intake. Fixed-stance full packages take the d-family boundary."""
    path=Path(path)
    raw,files=packages.members(path)
    probe=None
    if "manifest.json" in files:
        try:probe=packages.strict(files["manifest.json"])
        except (ValueError,TypeError,KeyError,IndexError):probe=None
    if ((isinstance(probe,dict) and probe.get("scope")=="fixed_stance_grip")
            or ("candidate-seal.json" in files and "recorded-grip.json" in files)):
        return load_fixed(path,raw,files)
    return load_g0010(path)

def load_fixed(path,raw,files):
    """r3-d fixed-stance grip: one delivered program bound to its closed run.

    The OneCode program is frozen by its own digest and tool contract. No
    delivered source is imported or executed here. A new observation after A
    locates the backrest; the grip tool starts both hands from live FK and
    shifts the left first waypoint outward by the package's declared amount.
    """
    import re
    import fixed_grip
    from rsi_code.contracts import Program
    from rsi_code.experiment_access import audit_document
    registry=packages.strict((HERE/"profile.json").read_bytes())
    entry=registry["fixed_stance"]
    if raw!=entry["package_sha256"]:
        alt=registry.get("fixed_stance_d0280")
        if isinstance(alt,dict) and raw==alt.get("package_sha256"):entry=alt
    if raw!=entry["package_sha256"]:
        alt=registry.get("fixed_stance_d0334")
        if isinstance(alt,dict) and raw==alt.get("package_sha256"):entry=alt
    ensure(raw==entry["package_sha256"],"fixed_package_not_bound")
    single=bool(entry.get("single_frame",False))
    hashes={name:packages.sha(data) for name,data in files.items()}
    ensure("SHA256SUMS" in files,"missing_checksums")
    listed={}
    for line in files["SHA256SUMS"].decode().splitlines():
        value,name=line.split("  ",1)
        rel=Path(name)
        ensure(re.fullmatch("[a-f0-9]{64}",value) and not rel.is_absolute() and ".." not in rel.parts
               and str(rel)==name and name not in listed,"invalid_checksum_line")
        ensure(name in files and hashes[name]==value,"invalid_checksum "+name)
        listed[name]=value
    ensure(set(listed)==set(files)-{"SHA256SUMS"},"incomplete_checksums")
    doc=packages.strict(files["onecode.json"]); tools=packages.strict(files["tools.json"])
    ensure(hashes["onecode.json"]==entry["onecode_sha256"]
           and hashes["tools.json"]==entry["tools_sha256"],"fixed_package_changed")
    program=Program(doc); audit_document(doc)
    ensure(program.version==entry["program"],"fixed_program_changed")
    deps=program.dependencies
    if entry.get("agent_candidate"):
        ensure(doc.get("schema_version")==2 and doc.get("initial_observation_required") is True
               and doc.get("frame_policy")=="single_exposure_per_action_state"
               and doc.get("task_id")==TASK and doc.get("origin")==entry["origin"],
               "fixed_program_identity")
        core=registry["dependencies"]
        for key in ("agent_hand","agent_hand_main","environment","helper_hash","model_sha256",
                    "owner","simulation_space","task"):
            ensure(deps.get(key)==core[key],"different_release_"+key)
        ensure(deps.get("natural")==registry["view_ready"]["natural_start"],
               "different_release_natural")
        ensure(deps.get("controller")==entry["controller"]
               and deps.get("tool_contract")==entry["tool_contract"]
               and deps.get("continuation")==entry["continuation"]
               and deps.get("agent_runtime")==entry["agent_runtime"]
               and deps.get("phase_reference")==entry["phase_reference"]
               and deps.get("demonstration")==entry["demonstration"]
               and deps.get("foot_feedback") is False,"different_release")
        ensure(doc["task_id"]==deps["task"]==TASK
               and set(tools)=={"observe","preview_bimanual","move_bimanual"}
               and packages.digest(tools)==deps["tool_contract"],"fixed_toolkit")
        for definition in tools.values():
            packages.Draft202012Validator.check_schema(definition["parameters"])
        ensure([s["id"] for s in doc["stages"]]==entry["stage_ids"]
               and len(doc["stages"][0]["cells"])==len(doc["stages"][1]["cells"])==1,
               "fixed_stage_structure")
        cell=doc["stages"][1]["cells"][0]
        profiles=fixed_grip.view_profiles(cell["code"])
        ensure(profiles==entry["view_profiles"],"fixed_view_profiles_changed")
        candidates=fixed_grip.outward_candidates_from_code(cell["code"])
        ensure(candidates==entry["raise_outward_candidates"]
               and candidates[0]==entry["raise_outward_m"],"fixed_outward_changed")
        ensure(files["task.py"].decode()==cell["code"],"candidate_task_source_changed")
        seal=packages.strict(files["candidate-seal.json"])
        ensure(hashes["candidate-seal.json"]==entry["candidate_seal_sha256"]
               and seal.get("program")==program.version
               and seal.get("sha256")==entry["onecode_sha256"]
               and seal.get("seed")==entry["scene_seed"],"candidate_seal_changed")
        result=packages.strict(files["receipt/result.json"])
        ensure(hashes["receipt/result.json"]==entry["result_sha256"]
               and result.get("accepted") is True and all(result.get("gates",{}).values())
               and result.get("stopped") is None and result.get("error") is None
               and result.get("simulation_only") is True and result.get("robot_output") is False
               and result.get("task")==TASK and result.get("seed")==entry["scene_seed"]
               and result.get("frames")==entry["observation_count"]
               and result.get("previews")==1 and result.get("moves")==0,"candidate_result_not_accepted")
        rg=packages.strict(files["recorded-grip.json"])
        ensure(hashes["recorded-grip.json"]==entry["recorded_grip_sha256"]
               and hashes["receipt/closed.json"]==entry["closure_sha256"]
               and rg.get("program")==program.version and rg.get("tool_contract")==deps["tool_contract"]
               and rg.get("run")==entry["run"] and rg.get("seed")==entry["scene_seed"]
               and rg.get("capture_count")==1 and rg.get("closure")==entry["closure_sha256"]
               and rg.get("grasp_source")=="static_chair_with_live_bilateral_fk"
               and rg.get("independent_physical") is True and rg.get("initial_and_held") is True
               and rg.get("automatic_footsteps") is False,"candidate_grip_evidence_changed")
        frames=rg.get("measured_frames") or []
        ensure(len(frames)==1 and frames[0].get("frame_id")==entry["initial_frame"]
               and frames[0].get("calibration")=="unknown"
               and set(frames[0].get("registration_frames",{}))=={"chair"},
               "candidate_frame_evidence_changed")
        report=packages.strict(files["report.json"])
        physical=report.get("physical_result") or {}
        ensure(report.get("task_success") is True and report.get("error") is None
               and physical.get("accepted") is True and all(physical.get("gates",{}).values()),
               "candidate_report_not_accepted")
        info=dict(schema="rsi3-intake/1",program_version=program.version,task_id=TASK,
            tool_contract=deps["tool_contract"],program_file_sha256=entry["onecode_sha256"],
            tools_file_sha256=entry["tools_sha256"],package_sha256=raw,
            content_sha256=packages.digest(hashes),selector=TASK,files=len(files),
            listed_checksums=len(listed),source=dict(simulation_only=True,origin=doc["origin"]),
            dependencies=deps,toolkit={name:dict(service=None,
                required=list(definition.get("parameters",{}).get("required",[])),
                declaration_sha256=packages.digest(definition),field_scope="unbound")
                for name,definition in tools.items()},
            tool_count=len(tools),protocol_known=True,
            terminal=dict(terminal_phase="grip",accepted_terminal="secure",auto_release=False),
            extensions={},runtime_sha256=packages.sha((RT/"runtime.sha256").read_bytes()),
            registry_sha256=packages.digest(registry),preview_installed=False,readiness=None,
            device_status="not_queried",motion_authorized=False,dispatchable=False,
            unbound=["field_extrinsics","task_motion_owner","physical_acceptance","fixed_stance_outward"],
            needs=["operator_keys","fixed_stance_grip","outward_preview","independent_physical_judgement"])
        info.update(r1_binding="fixed-stance-grip/1",r1_helper=view.UPSTREAM,r1_intake="closed_simulation",
            candidate_profiles=len(profiles),host_type="operator_feet_only",
            control_family="R1 / FK11 / R1",physical_acceptance=None,
            terminal={"terminal_phase":"grip","accepted_terminal":"secure","auto_release":False},
            protocol_known=True,
            needs=["operator_keys","fixed_stance_grip","outward_preview","independent_physical_judgement"],
            fixed_stance=True,fixed_single_frame=True,fixed_profiles=profiles,
            fixed_outward_m=candidates[0],fixed_outward_candidates=candidates,
            bound_simulation_run=entry["run"],agent_candidate=True,
            candidate_classification="complete_agent_exploration")
        return info,program,tools
    ensure(doc.get("schema_version")==2 and doc.get("initial_observation_required") is True
           and doc.get("frame_policy")=="single_exposure_per_action_state"
           and doc.get("task_id")==TASK and doc.get("required_method")=="observed_agent_hand_b74"
           and doc.get("origin")==entry["origin"],"fixed_program_identity")
    ensure(doc["view_ready"]==registry["view_ready"] and doc["view_ready"]["helper"]==view.UPSTREAM
           and doc["feedback_policy"]==registry["feedback_policy"],"view_or_feedback_version_unbound")
    ensure(set(deps)==set(registry["dependencies"])|{"controller"}
           and {k:v for k,v in deps.items() if k not in ("controller","tool_contract")}==
               {k:v for k,v in registry["dependencies"].items() if k!="tool_contract"}
           and deps["controller"]==entry["controller"]
           and deps["tool_contract"]==entry["tool_contract"],"different_release")
    ensure(doc["task_id"]==deps["task"]==TASK
           and set(tools)=={"observe","preview_bimanual","move_bimanual"}
           and packages.digest(tools)==deps["tool_contract"],"fixed_toolkit")
    for definition in tools.values():
        packages.Draft202012Validator.check_schema(definition["parameters"])
    ensure([s["id"] for s in doc["stages"]]==["__initial_rgb","chair_approach_grip"]
           and len(doc["stages"][0]["cells"])==len(doc["stages"][1]["cells"])==1,
           "fixed_stage_structure")
    cell=doc["stages"][1]["cells"][0]
    profiles=fixed_grip.view_profiles(cell["code"])
    ensure(profiles==entry["view_profiles"],"fixed_view_profiles_changed")
    outward=fixed_grip.outward_from_code(cell["code"])
    ensure(outward==entry["raise_outward_m"],"fixed_outward_changed")
    meta=packages.strict(files["manifest.json"]); review=packages.strict(files["review.json"])
    run=entry["run"]; analysis=PROJECT/entry["analysis"]; closed=PROJECT/"runs"/run
    ensure(meta["run"]==run and meta["scope"]=="fixed_stance_grip" and meta["independently_accepted"] is True
           and meta["hardware"] is False and meta["program"]==program.version
           and meta["source"]==entry["onecode_sha256"] and meta["tools"]==deps["tool_contract"]
           and meta["release"]==entry["release"] and meta["frame"]==entry["frame"]
           and meta["scene"]=="office" and meta["scene_seed"]==entry["scene_seed"]
           and meta["observation_count"]==entry["observation_count"]
           and meta["used_after_raise_image"] is (not single)
           and meta["active_tools"]==["observe","preview_bimanual","move_bimanual"]
           and meta["terminal"]=="secure, owner holds" and meta["controller"]=="Metatron S0"
           and meta["foot_feedback"] is False and meta["foot_force_observer_only"] is True,
           "fixed_manifest_mismatch")
    frames=review.get("frames") or []
    ensure(review["accepted"] is True and review["verified_complete_grip"] is True
           and review["program"]==program.version and review["tools"]==deps["tool_contract"]
           and review["program_sha256"]==entry["onecode_sha256"] and review["task"]==TASK
           and review["simulation_only"] is True and review["hardware"] is False
           and review["outcome"]==dict(status="verified",phase="secure",reason="independent_grip_verified")
           and review["perception"]==("single_before_raise" if single else "after_raise")
           and review["method_verified"] is True
           and review["task_success"] is True and review["run"]==run
           and review["closure_sha256"]==entry["closure_sha256"]
           and hashes["receipt/closed.json"]==entry["closure_sha256"]
           and hashes["review.json"]==entry["review_sha256"]
           and hashes["manifest.json"]==entry["manifest_sha256"]
           and len(frames)==entry["observation_count"]
           and ([f.get("frame_id") for f in frames]==[entry["initial_frame"]]
                if single else
                [f.get("frame_id") for f in frames]==[entry["initial_frame"],entry["frame"]])
           and set(frames[0].get("registration_frames",{}))=={"chair"}
           and (single or (set(frames[1].get("registration_frames",{}))=={"chair","left","right"}
                           and frames[1].get("calibration")=="current")),
           "fixed_review_not_accepted")
    ensure(closed.resolve()==closed and closed.is_dir() and analysis.resolve()==analysis and analysis.is_dir(),
           "fixed_closed_run_missing")
    scope=packages.strict((closed/"scope-closed.json").read_bytes())
    ensure(scope.get("experiments_paused") is True,"fixed_experiments_not_paused")
    allowed=[a for a in scope.get("scoped_authorizations",[]) if a.get("run")==run]
    ensure(len(allowed)==1 and allowed[0].get("enabled") is False
           and allowed[0].get("automatic_dispatch") is False
           and allowed[0].get("program")==program.version
           and allowed[0].get("program_file")==entry["onecode_sha256"]
           and allowed[0].get("tool_contract")==deps["tool_contract"]
           and allowed[0].get("pool")==entry["pool"] and allowed[0].get("task")==TASK
           and allowed[0].get("seed")==entry["scene_seed"],"fixed_run_not_closed")
    rb=packages.strict((closed/"binding.json").read_bytes())
    fc=rb["fixed_chair"]
    ensure(rb.get("program")==program.version and rb.get("program_file")==entry["onecode_sha256"]
           and rb.get("release_sha")==entry["release"] and rb.get("task")==TASK
           and rb.get("run")==run and rb.get("seed")==entry["scene_seed"] and rb.get("pool")==entry["pool"]
           and rb.get("model_sha")==deps["model_sha256"] and rb.get("owner")==deps["owner"]
           and rb.get("tool_contract")==deps["tool_contract"]
           and rb.get("simulation_only") is True and rb.get("robot_output") is False
           and (rb.get("pair") or {}).get("seed")==entry["scene_seed"]
           and fc["support"]=="fixed" and fc["version"]=="chair-standing/1"
           and fc["profile"]==entry.get("profile","sweep2") and fc["natural"]=="natural-inward/2"
           and fc["release"]=="hold_by_owner" and fc["body"]=="Metatron S0"
           and fc["fingers"]=="Revo2" and fc["foot_force_feedback"] is False
           and fc["model"]==deps["model_sha256"]
           and fc["active_harness"].get("view_ready.py")==view.UPSTREAM
           and fc["parameters"]["direct"] is bool(entry.get("direct",False))
           and fc.get("initial_frame_locked",False) is single
           and fc["parameters"]["elbow_m"]==entry["raise_outward_m"]
           and fc["parameters"]["spawn"]==[-0.013,0.026,0.035],"fixed_run_parameters")
    pairs=(("onecode.json",closed/"job/candidate.json"),("tools.json",closed/"tools.json"),
           ("review.json",analysis/"review.json"),("manifest.json",analysis/"manifest.json"),
           ("task.py",analysis/"task.py"),("report.json",closed/"job/report.json"),
           ("execution.json",closed/"job/execution.json"),
           ("calls.jsonl",closed/"monitor.jsonl"),("motion-log.jsonl",closed/"guidance.jsonl"),
           ("deployment/release.json",closed/"release.json"),
           ("initial-posture.json",closed/"post-initialization.json"),
           ("receipt/binding.json",closed/"job/receipt/binding.json"),
           ("receipt/closed.json",closed/"job/receipt/closed.json"),
           ("receipt/observations.json",closed/"job/receipt/observations.json"),
           ("receipt/result.json",closed/"job/receipt/result.json"))
    for name,target in pairs:
        ensure(target.resolve()==target and target.is_file() and target.read_bytes()==files[name],
               "fixed_run_content_changed "+name)
    result=packages.strict(files["receipt/result.json"])
    ensure(result["accepted"] is True and all(result["gates"].values())
           and result.get("stopped") is None and result.get("error") is None
           and result["simulation_only"] is True and result["robot_output"] is False
           and result["task"]==TASK and result["seed"]==entry["scene_seed"]
           and result["frames"]==entry["observation_count"]
           and result["previews"]==1 and result["moves"]==0,"fixed_result_not_accepted")
    info=dict(schema="rsi3-intake/1",program_version=program.version,task_id=TASK,
        tool_contract=deps["tool_contract"],program_file_sha256=entry["onecode_sha256"],
        tools_file_sha256=entry["tools_sha256"],package_sha256=raw,
        content_sha256=packages.digest(hashes),selector=TASK,files=len(files),
        listed_checksums=len(listed),source=dict(simulation_only=True,origin=doc["origin"]),
        dependencies=deps,toolkit={name:dict(service=None,
            required=list(definition.get("parameters",{}).get("required",[])),
            declaration_sha256=packages.digest(definition),field_scope="unbound")
            for name,definition in tools.items()},
        tool_count=len(tools),protocol_known=True,
        terminal=dict(terminal_phase="grip",accepted_terminal="secure",auto_release=False),
        extensions={},runtime_sha256=packages.sha((RT/"runtime.sha256").read_bytes()),
        registry_sha256=packages.digest(registry),preview_installed=False,readiness=None,
        device_status="not_queried",motion_authorized=False,dispatchable=False,
        unbound=["field_extrinsics","task_motion_owner","physical_acceptance","fixed_stance_outward"],
        needs=["operator_keys","fixed_stance_grip","outward_preview","independent_physical_judgement"])
    info.update(r1_binding="fixed-stance-grip/1",r1_helper=view.UPSTREAM,r1_intake="closed_simulation",
                candidate_profiles=len(profiles),host_type="operator_feet_only",
                control_family="R1 / FK11 / R1",physical_acceptance=None,
                terminal={"terminal_phase":"grip","accepted_terminal":"secure","auto_release":False},
                protocol_known=True,
                needs=["operator_keys","fixed_stance_grip","outward_preview","independent_physical_judgement"],
                fixed_stance=True,fixed_single_frame=single,fixed_profiles=profiles,
                fixed_outward_m=outward,bound_simulation_run=run)
    return info,program,tools

def load_g0010(path):
    info,program,tools=packages.decode_package(path)
    doc=program.document
    ensure(info["task_id"]==TASK and info["selector"]==TASK and info["tool_contract"]==API and
           set(tools)=={"observe","preview_bimanual","move_bimanual","change_stance"},"not_ready_grip_toolkit")
    registry=packages.strict((HERE/"profile.json").read_bytes())
    ensure(doc["view_ready"]==registry["view_ready"] and
           doc["view_ready"]["helper"]==view.UPSTREAM and doc["feedback_policy"]==registry["feedback_policy"],
           "view_or_feedback_version_unbound")
    deps={k:v for k,v in program.dependencies.items() if k!="controller"}
    ensure(deps==registry["dependencies"] and program.dependencies["controller"] in registry["controllers"],
           "different_release")
    staged=copy.deepcopy(doc)
    cell=staged["stages"][1]["cells"][0]
    base,profiles=normalize(cell["code"])
    cell["code"]=base
    staged["dependencies"].pop("controller")
    ensure(packages.digest(staged)==registry["shell"],"unregistered_program_structure")
    raw,files=packages.members(Path(path))
    ensure(raw==info["package_sha256"] and packages.sha(files["onecode.json"])==info["program_file_sha256"]
           and packages.sha(files["tools.json"])==info["tools_file_sha256"],"package_changed")
    state="development"
    if "manifest.json" in files:
        meta=packages.strict(files["manifest.json"])
        closure=packages.strict(files["evidence/offline-audit.json"])
        run=meta["run"]
        import re
        ensure(re.fullmatch(r"r3-g[0-9]{4}-[0-9]{5}",run),"delivery_run")
        closed=PROJECT/"runs"/run
        ensure(closed.resolve()==closed and (closed/"scope-closed.json").is_file() and
               (closed/"offline-audit.json").is_file() and closure==packages.strict((closed/"offline-audit.json").read_bytes())
               and closure["candidate"]==program.version and closure["task"]==TASK and
               signature(closed/"chair_approach_grip.py")==packages.sha(files["source/chair_approach_grip.py"]) and
               signature(closed/"tools.json")==info["tools_file_sha256"],"simulation_release_not_bound")
        ctrl=meta["control"]
        ensure(meta["receipt_format"]=="rsi3-ready-grip-closure/1" and
               ctrl["graph"]==site.GRAPH and ctrl["planted"]=="R1-direct-pose" and
               ctrl["gait"]=="FK11" and ctrl["history"]=="submitted" and ctrl["actor_hz"]==50 and
               ctrl["ik"]=="preview_only" and ctrl["fingers"]=="Revo2" and
               meta["extensions"]=={"feedback_policy":doc["feedback_policy"],"view_ready":doc["view_ready"]}
               and meta["accepted"] is True and closure["accepted"] is True and
               closure["verified_complete_grip"] is True and meta["terminal_phase"]=="grip" and
               meta["accepted_terminal"]=="secure" and meta["auto_release"] is False and
               meta["closure_sha256"]==packages.sha(files["evidence/closed.json"]) and
               packages.sha(files["source/view_ready.py"])==view.UPSTREAM and
               files["source/chair_approach_grip.py"].decode()==doc["stages"][1]["cells"][0]["code"] and
               meta["camera_profile"]==registry["camera_profile"] and
               packages.sha(files["resources/vision/chair.obj"])==registry["chair"],"unbound_delivery")
        state="closed_simulation"
        info["bound_simulation_run"]=run
    info.update(r1_binding="fixed-stance-view/1",r1_helper=view.UPSTREAM,r1_intake=state,
                candidate_profiles=len(profiles),host_type="operator_feet_only",
                control_family="R1 / FK11 / R1",physical_acceptance=None,
                terminal={"terminal_phase":"grip","accepted_terminal":"secure","auto_release":False},
                protocol_known=True,needs=["operator_keys","live_previews","independent_physical_judgement"])
    return info,program,tools

def verify_local():
    # Initializing the layout also exposes stationary/ready3/main.py.
    # Resolve the pinned Toolkit by filename regardless of import order.
    import importlib.util
    import local_verify
    local_verify.verify_list(RT/"runtime.sha256")
    spec=importlib.util.spec_from_file_location("r1_runtime_toolkit",RT/"main.py")
    toolkit=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(toolkit)
    toolkit.toolkit_identity()
    bundle=field_platform()
    ops=bindings()
    registry=packages.strict((HERE/"profile.json").read_bytes())
    ensure(signature(ops.scene.CAD)==registry["chair"] and site.fingerprint(site.MODEL)==registry['dependencies']['model_sha256'],
           "hardware_model_changed")
    return bundle

