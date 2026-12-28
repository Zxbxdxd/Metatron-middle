"""Public contact vocabulary. Numbers refer to the registered object unless stated."""
from copy import deepcopy
import math

import numpy as np

from . import FAMILIES, FINGERS, PHASES, SIDES
from .anytime import DESCRIPTION, KEY, validate_search
from .early_capacity import SCHEMA, THRESHOLD, validate as validate_capacity
from .common import axis, canonical, require, scalar, vector

CATEGORIES=("required","preferred","allowed","forbidden")
SURFACES=("pad","distal","proximal","palm","any")
ROLES=("stabilize","lift","turn","manipulate","pull","push","transfer")
LOADS=("gravity","counter_torque","lateral","pull","push")
INTENTS=("grasp","grasp_and_push","push","pull")
DIGITS=(*FINGERS,"palm")
BASE_BUDGET=dict(starts=10, iterations=32, max_candidates=5, timeout_ms=2000)
LIMITS=dict(starts=96, iterations=120, max_candidates=20, timeout_ms=30000, stop_after_valid=20)


def enum(names):
    return dict(type="string", enum=list(names))


def contact_schema():
    xyz=dict(type="array",items={"type":"number"},minItems=3,maxItems=3)
    entry=dict(type="object",additionalProperties=False,required=["digit"],
       properties=dict(digit=enum(DIGITS),surface=enum(SURFACES),region=dict(type="string"),
           point_object_m=xyz,normal_object=xyz,distal_direction_object=xyz,
           tolerance_m=dict(type="number",exclusiveMinimum=0,maximum=.08),
           angular_tolerance_rad=dict(type="number",exclusiveMinimum=0,maximum=math.pi)))
    return dict(type="object",additionalProperties=False,
        description=("Optional per-digit constraints. XYZ in registered object metres, unit normals outward, "
                     "distal_direction_object points from the distal joint to the fingertip. "
                     "Forbidden contacts are hard constraints. Allowed contacts do not require touch."),
        properties=dict(role=enum(ROLES),
          reserve_for=dict(type="string",enum=list(SIDES),
              description="Optional upper-edge wrap preference. Propose a grip on your own side to leave space for the opposite hand. A second measured clearance preview is still required."),
          max_closure_correction_rad=dict(type="number",minimum=0,maximum=.065,
               description="Explicit simulation-only limit on extra flexion per required digit during settle. Default zero. Uses encoder residuals, no inference of touch or pressure."),
          loads=dict(type="array",items=enum(LOADS),uniqueItems=True),
          avoid_regions=dict(type="array",items=dict(type="string"),uniqueItems=True),
          **{k:dict(type="array",items=entry,maxItems=16) for k in CATEGORIES}))


def configure_api(api, info):
    """Modify a copy of the *installed* API. Preserve support, place and handover modes."""
    api=placement_api(api)
    if info["provider"]!="agent_hand":
        return api
    for key in ("prepare_grasp","synthesize_grasps"):
        q=api[key]
        p=q["parameters"]["properties"]
        p["contact_intent"]=contact_schema()
        p["grasp_type"]=enum(info["families"])
        p["intent"]=enum(INTENTS)
        p["budget"]=dict(type="object",properties={k:dict(type="integer",minimum=1,maximum=n)
                                                       for k,n in LIMITS.items()}, additionalProperties=False)
        p["budget"]["properties"][KEY]["description"]=DESCRIPTION
        p["budget"]["properties"][THRESHOLD]=deepcopy(SCHEMA)
        p["seed"]=dict(type="integer",minimum=0,maximum=2**32-1)
        p["contact_point_ids"]=dict(type="array", minItems=1,uniqueItems=True,
                                     items=enum(info["hand_contact_ids"]),
                                     description="IDs on the current hand, not object surface points.")
        p["continuation"]=continuation_schema()
        q["description"]=("At the current registered observation, generate AgentHand contact candidates "
            "from geometry and preview the requested continuation. Read only unless auto_raise is explicitly set. Use the exact returned id "
            "for plan_grasp_approach, then grasp_object. Hand-frame contact_template is 11 coupled radians "
            "and [x,y,z,nx,ny,nz] per link at that pose. contact_intent points are in the object frame. "
            "Keep role and loads separate from intent. Load estimates do not prove lift.")
    cp=api["synthesize_grasps"]["parameters"]["properties"]
    op=api["prepare_grasp"]["parameters"]["properties"]
    op["contact_template"]=deepcopy(cp["contact_template"])
    op["pull_opening_rad"]=dict(type="number",minimum=0.,maximum=math.tau,
       description="Absolute opening for pull. Requires registered hinge geometry and an angle in the same observation. Otherwise use a relative rotation in continuation with its axis and pivot.")
    api["prepare_grasp"]["description"]+=(
        " Submit side and a grasp type, with optional preferred/required digit contacts. "
        "Contact intent is optional. The surface fit uses target geometry and current depth. "
        "The 'worktop' object is optional unless planning an explicit bracing palm. "
        "ready means an approach is available. Check separate grip_options[].continuation_possible "
        "and predicted_capture_margin_m. A negative margin calls for a new stance. "
        "raise_hand_required refers to the measured free wrist, not a reason to change the contact intent. "
        "auto_raise=true authorizes bounded pre-approach wrist corrections only. "
        "Inspect assessments before choosing a grasp_arguments packet.")
    api["inspect_grasp"]=dict(description="Inspect a verified immutable AgentHand candidate.",
        parameters=dict(type="object",required=["candidate_id","observation_id"],additionalProperties=False,
                        properties=dict(candidate_id=dict(type="string"),observation_id=dict(type="string"))))
    xyz=dict(type="array",items=dict(type="number"),minItems=3,maxItems=3)
    quat=dict(type="array",items=dict(type="number"),minItems=4,maxItems=4)
    edit=dict(type="object",additionalProperties=False,required=["stage","index"],minProperties=3,
       properties=dict(stage=enum(PHASES),index=dict(type="integer",minimum=0),
        position_in_object_m=xyz, orientation_in_object_xyzw=quat,
        joints_rad=dict(type="object",minProperties=6,maxProperties=6,additionalProperties=dict(type="number")),
        time_s=dict(type="number",exclusiveMinimum=0)))
    api["edit_grasp"]=dict(description="Edit object-frame XYZ/XYZW, six named active joints or time_s. Replan and verify under a new ID. No physical movement.",
        parameters=dict(type="object",additionalProperties=False,required=["candidate_id","observation_id","edits"],
        properties=dict(candidate_id=dict(type="string"),observation_id=dict(type="string"),
                        edits=dict(type="array",items=edit,minItems=1,maxItems=32))))
    for name in ("plan_grasp_approach","grasp_object"):
        api[name]["description"]=api[name]["description"].replace("Dexonomy","AgentHand").replace("native candidate","verified candidate")
    api["lift_grasp"]["description"]=("Lift a grasp with all required contacts confirmed at squeeze. "
          "Check stable_hold separately from completed. A failed hold requires reobservation or controlled recovery.")
    return api


def placement_api(api):
    """Add an identical read-only placement query to both providers."""
    api=deepcopy(api)
    matrix={"type":"array","minItems":4,"maxItems":4,
            "items":{"type":"array","items":{"type":"number"},"minItems":4,"maxItems":4}}
    api["grasp_object"]["parameters"]["properties"]["placement_preview_id"]=dict(type="string",
        description="For action=place, copy this identifier together with ALL place_arguments. Re-preview on any motion, stance change or refreshed scene. Never apply a stale proposal.")
    api["preview_held_placement"]=dict(description="Check 1-6 proposed object poses with the held offset. Uses planted feet, planned unload and withdrawal. No physics or automatic substitution. Check registered_clearance for likely wrist or arm interference. The optional clearance gate requires sampled clearance against registered neighbors. Choose the complete place_arguments explicitly.",
            parameters=dict(type="object",additionalProperties=False,required=["side","world_T_objects"],
                properties=dict(side=enum(SIDES),require_neighbor_clearance=dict(type="boolean"),world_T_objects=dict(type="array",minItems=1,maxItems=6,items=matrix),
                     acceptance=enum(("pose","supported")),approach_clearance_m=dict(type="number",minimum=0,maximum=.4))))
    return api


def continuation_schema():
    from .gaze import SCHEMA as view_schema
    xyz=dict(type="array",items=dict(type="number"),minItems=3,maxItems=3)
    return dict(type="object",additionalProperties=False,
        description="Read-only fixed-feet preview after grasp. place_world_m is the object origin. Alternative world yaw offsets are shown for review, never substituted. Retreat is an extra endpoint relative to the opened wrist.",
        properties=dict(view_goal=deepcopy(view_schema),alternative_yaws_rad=dict(type="array",items=dict(type="number"),maxItems=4,uniqueItems=True),
            place_clearance_m=dict(type="number",minimum=0,maximum=.4),lift_m=dict(type="number",minimum=0,maximum=.5),
            translation_world_m=xyz, rotation_axis_object=xyz, rotation_pivot_object_m=xyz, rotation_rad=dict(type="number"),
            place_world_m=xyz, retreat_world_m=xyz, pull_world_m=xyz, push_world_m=xyz))


def validate_contact_intent(ci, regions):
    require(isinstance(ci,dict) and set(ci)<=set(contact_schema()["properties"]), "contact_intent_fields")
    require(ci.get("role","lift") in ROLES,"unsupported_role")
    scalar(ci.get("max_closure_correction_rad",0.),"max_closure_correction_rad",0.,.065)
    for k,opts in (("loads",LOADS),("avoid_regions",regions)):
        items=ci.get(k,[])
        require(isinstance(items,list) and all(isinstance(i,str) and i in opts for i in items)
                and len(set(items))==len(items),"unknown_or_repeated_"+k)
    permitted={"digit","surface","region","point_object_m","normal_object","distal_direction_object",
               "tolerance_m","angular_tolerance_rad"}
    for category in CATEGORIES:
        items=ci.get(category,[])
        require(isinstance(items,list) and len(items)<=16,"contact_list_"+category)
        for item in items:
            require(isinstance(item,dict) and set(item)<=permitted and item.get("digit") in DIGITS,
                    "contact_digit_or_fields")
            surf=item.get("surface","any")
            require(surf in SURFACES and (surf=="any" or (item["digit"]=="palm")==(surf=="palm")),
                    "incompatible_contact_surface",digit=item["digit"])
            if "point_object_m" in item:vector(item["point_object_m"])
            if "region" in item:require(item["region"] in regions,"unregistered_region")
            for field in ("normal_object","distal_direction_object"):
                if field in item:axis(item[field])
            scalar(item.get("tolerance_m",.006),"tolerance_m",1e-6,.08)
            scalar(item.get("angular_tolerance_rad",.65),"angular_tolerance_rad",1e-6,math.pi)
    for item in ci.get("required",[]):
        for ban in ci.get("forbidden",[]):
            if item["digit"]!=ban["digit"]: continue
            if ban.get("surface","any") not in ("any",item.get("surface")): continue
            if any(k in ban and ban[k]!=item.get(k) for k in ("region","normal_object","distal_direction_object","point_object_m")):continue
            require(False,"required_contact_forbidden","no_solution",finger=item["digit"],
                    adjustable=["forbidden","required"], minimum_residual_m=None)
        require(item.get("region") not in ci.get("avoid_regions",[]),"required_region_forbidden",
                "no_solution",finger=item["digit"],adjustable=["avoid_regions","region"])


def normalized(arguments,binding,regions,side=None):
    canonical(arguments)
    q=deepcopy(arguments)
    q.setdefault("side",side or binding["side"])
    require(q["side"] in SIDES and q["side"]==binding["side"],"registered_side_mismatch")
    require(q.get("object_id")==binding["identity"]["object_id"] and
            q.get("observation_id")==binding["observation_id"],"registered_object_changed","stale_observation")
    q.setdefault("intent","grasp")
    require(q["intent"] in INTENTS,"unsupported_intent",legal=list(INTENTS))
    q.setdefault("grasp_type","hook" if q["intent"]=="pull" else "power_wrap")
    require(q["grasp_type"] in FAMILIES,"unsupported_grasp_type",legal=list(FAMILIES))
    require(not ("contact_template" in q and "contact_point_ids" in q),"one_hand_contact_source_only")
    q.setdefault("contact_intent",{})
    validate_contact_intent(q["contact_intent"],regions)
    q.setdefault("seed",0)
    require(type(q["seed"]) is int and 0<=q["seed"]<2**32,"seed")
    b=q.setdefault("budget",{})
    require(isinstance(b,dict) and set(b)<=set(LIMITS)|{THRESHOLD} and
            all(type(v) is int and 1<=v<=LIMITS[k] for k,v in b.items() if k!=THRESHOLD),"budget_limits")
    q["budget"]={**BASE_BUDGET,**b}
    validate_search(q["budget"])
    validate_capacity(q["budget"])
    region=q.get("object_region")
    if isinstance(region,dict):
        match=[name for name,r in regions.items() if all(r.get(k)==v for k,v in region.items())]
        require(len(match)==1 and {"part","region"}<=set(region),"ambiguous_object_region")
        region=q["object_region"]=match[0]
    require(region is None or (isinstance(region,str) and region in regions),"unregistered_object_region")
    if "reserve_for" in q["contact_intent"]:
        other=q["contact_intent"]["reserve_for"]
        require(other in SIDES and other!=q["side"],"opposite_hand_required")
        patch=regions.get(region,{})
        require(q["grasp_type"]=="power_wrap" and q["intent"] in ("grasp","grasp_and_push") and
                q["contact_intent"].get("role")!="turn" and patch.get("region")=="top_edge" and
                patch.get("approach")=="from_above" and
                all(k in patch for k in ("grip_point_object_m","up_object","push_direction_object")),
                "reserve_requires_registered_top_edge")
    continuation=q.get("continuation",{})
    require(isinstance(continuation,dict) and set(continuation)<=set(continuation_schema()["properties"]),
            "continuation_fields")
    for k,v in continuation.items():
        if k=="lift_m":scalar(v,k,0,.5)
        elif k=="view_goal":
            from .gaze import validate as validate_view
            validate_view(v)
            require(q["intent"]=="grasp" and scalar(continuation.get("lift_m"),"lift_m",0.,.5)>0,
                    "view_goal_requires_explicit_planted_lift")
        elif k=="place_clearance_m":scalar(v,k,0,.4)
        elif k=="alternative_yaws_rad":
            require(isinstance(v,list) and len(v)<=4 and "place_world_m" in continuation,"yaw_requires_place")
            for yaw in v:scalar(yaw,k,-math.pi,math.pi)
        elif k=="rotation_rad":scalar(v,k,-8*math.pi,8*math.pi)
        elif k=="rotation_axis_object":axis(v)
        else:require(np.linalg.norm(vector(v))<5.,"continuation_workspace")
    require(("rotation_rad" in continuation)==("rotation_axis_object" in continuation),
            "rotation_requires_axis_and_angle")
    require("rotation_pivot_object_m" not in continuation or "rotation_rad" in continuation,
            "rotation_pivot_requires_axis_and_angle")
    return q
