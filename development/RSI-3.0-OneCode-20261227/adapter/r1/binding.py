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
    return verify_platform()


def verify_platform():
    """Shared after the caller has verified its own host and toolkit manifests."""
    bundle=field_platform()
    ops=bindings()
    registry=packages.strict((HERE/"profile.json").read_bytes())
    ensure(signature(ops.scene.CAD)==registry["chair"] and site.fingerprint(site.MODEL)==registry['dependencies']['model_sha256'],
           "hardware_model_changed")
    return bundle

