"""Content-addressed candidates, immutable requests and state-bound approvals."""
from copy import deepcopy
import json
from pathlib import Path

import numpy as np

from . import CANDIDATE, FAMILIES, FINGERS, PHASES, SIDES
from .common import (Rejection, canonical, digest, frame, is_hash, require, rigid,
                     rotation_distance, scalar, seal)

UNITS = {"length":"m","angle":"rad","orientation":"xyzw","time":"s",
         "position_frame":"object","origin":"hand_base"}


def binding_for(side, objects, target, observation_id, support_names, *, space):
    """Use the release's own identity check first, then bind the exact observation."""
    from rsi_vision.identity import verified_pose

    require(side in SIDES, "hand_side")
    require(space in ("vision","full_truth"), "observation_mode")
    expected = "sam3_wapr_rgbd" if space == "vision" else "simulator_truth"
    def verified(name, oid):
        obj=objects.get(name)
        require(obj and obj.get("source")==expected and verified_pose(obj,name,oid),
                "same_frame_registration_required","stale_observation",object_id=name)
        ident=obj["identity"]
        require(is_hash(ident["mesh_sha256"]) and
                (space!="vision" or is_hash(ident["mask_sha256"])),
                "invalid_observation_identity","source_mismatch")
        return {"identity":deepcopy(ident), "observation_id":oid, "source":expected,
                "world_T_object":rigid(obj["world_T_object"]).tolist()}
    out=verified(target, observation_id)
    supports={name:verified(name,objects[name]["observation_id"])
              for name in sorted(set(support_names)-{target}) if name in objects}
    out.update(side=side, supports=supports,
               support_observations={name:row["observation_id"] for name,row in supports.items()})
    return out


def check_binding(binding):
    ident = binding["identity"]
    require(binding["side"] in SIDES and ident["object_id"] and binding["observation_id"]
            and ident["frame_id"] and is_hash(ident["mesh_sha256"])
            and (ident.get("instance_id") or is_hash(ident.get("mask_sha256"))),
            "incomplete_binding","stale_observation")
    rigid(binding["world_T_object"])
    require(binding["support_observations"]=={
        k:v["observation_id"] for k,v in binding["supports"].items()},
        "incomplete_support_binding","stale_observation")
    for row in binding["supports"].values():
        rigid(row["world_T_object"])
        require(row["source"]==binding["source"],"mixed_observations","stale_observation")


def active(profile, joints):
    require(isinstance(joints,dict) and set(joints)==set(profile.active),
            "all_and_only_six_active_joints")
    for v in joints.values():
        scalar(v,"joints_rad")
    try:
        return profile.vector(joints)
    except ValueError as exc:
        raise Rejection("invalid_request","coupled_joint_limit",diagnostic=str(exc)) from exc


def check_timing(c, profile, scale=1.):
    scale = scalar(scale,"positive_time_scale",.01,100.)
    elapsed, last, previous = 0., None, None
    for stage in PHASES:
        require(isinstance(c[stage], list) and 1<=len(c[stage])<=32, "empty_or_long_phase", stage=stage)
        for row in c[stage]:
            stamp = scalar(row["time_s"],"time_s",0,120)
            duration = (stamp-elapsed)*scale
            require(duration>=.02-1e-8, "non_monotonic_time", stage=stage)
            pose=frame(row)
            q=active(profile,row["joints_rad"])
            if last is not None:
                need = max(float(np.max(np.abs(q-last)/profile.speed)),
                           float(np.linalg.norm(pose[:3,3]-previous[:3,3]))/.28,
                           rotation_distance(previous,pose)/1.8)
                require(need<=duration+1.e-8,"velocity_limit", stage=stage,
                        required_s=need, available_s=duration)
            elapsed, last, previous = stamp, q, pose


def validate(c, profile):
    check_binding(c["binding"])
    require(c["schema"]==CANDIDATE and c["units"]==UNITS and c["side"]==profile.side==c["binding"]["side"]
            and c["grasp_type"] in FAMILIES and is_hash(c["request_sha256"]),
            "candidate_semantics","source_mismatch")
    require(c["profile_sha256"]==profile.document["profile_sha256"] and
            c["model_sha256"]==profile.document["model_sha256"],"model_or_profile","source_mismatch")
    if c["provider"]=="agent_hand":
        require(not any(k.startswith("native_") for k in c), "unexpected_provenance","source_mismatch")
        check_timing(c,profile)
    valid_bodies = set(sum(profile.document["body_groups"].values(),[])) | {profile.document["base_body"]}
    groups=c["constraints"]["required_contact_groups"]
    require(groups and all(g and set(g)<=valid_bodies for g in groups),
            "contact_group","source_mismatch")
    require(c["contacts"] and all(contact["side"]==profile.side and
            contact["digit"] in (*FINGERS,"palm") and contact["link"] in valid_bodies
            and set(contact["active_stages"])<=set(PHASES)
            for contact in c["contacts"]), "contact_side_or_link","source_mismatch")


def approval_key(candidate, stance, hand_resources, next_action):
    return digest({"candidate":candidate["id"],"stance":stance,"hands":hand_resources,
                   "next":next_action})


class Archive:
    """An archive alone is not authority. Active IDs belong to the current branch."""

    def __init__(self, directory, provider, version, profiles):
        self.root=Path(directory)
        self.provider,self.version,self.profiles=provider,version,profiles
        self.allowed=set()
        self.approvals={}

    def store(self, request, binding, payload):
        p=self.profiles[binding["side"]]
        c=dict(deepcopy(payload), schema=CANDIDATE, provider=self.provider,version=self.version,
               side=binding["side"], binding=deepcopy(binding), units=dict(UNITS),
               profile_sha256=p.document["profile_sha256"],model_sha256=p.document["model_sha256"],
               seed=request["seed"],budget=deepcopy(request["budget"]),request_sha256=digest(request))
        require("id" not in c, "untrusted_candidate_id")
        validate(c,p)
        ref=self.provider+"-"+digest(c)
        c["id"]=ref
        seal(self.root/(ref+".json"), canonical({"request":request,"candidate":c}))
        self.allowed.add(ref)
        return c

    def verify(self, candidate, binding, *, request=None):
        try:
            c=dict(candidate)
            ref=c.pop("id")
            require(ref==self.provider+"-"+digest(c) and c["provider"]==self.provider
                    and c["version"]==self.version,"candidate_digest","source_mismatch")
            require(ref in self.allowed,"candidate_inactive_branch","stale_observation")
            path=self.root/(ref+".json")
            require(not path.is_symlink(),"archive_path","source_mismatch")
            body=path.read_bytes()
            record=json.loads(body)
            require(body==canonical({"request":record["request"],"candidate":candidate})
                    and digest(record["request"])==c["request_sha256"]
                    and (request is None or canonical(request)==canonical(record["request"])),
                    "archive_or_request_digest","source_mismatch")
            validate(c,self.profiles[c["side"]])
            require(canonical(c["binding"])==canonical(binding),
                    "reregister_and_synthesize","stale_observation")
            return {"status":"verified","provider":self.provider,"sha256":ref.split("-",1)[1],
                    "verified_load_N":None,"request_sha256":c["request_sha256"]}
        except Rejection:
            raise
        except (OSError,ValueError,KeyError,TypeError,IndexError) as exc:
            raise Rejection("source_mismatch","candidate_archive_or_format",exception=type(exc).__name__) from exc

    def permit(self, c, stance, resources, action, preview):
        require(preview.get("executable") is True,"preview_blocked","no_solution")
        key=approval_key(c,stance,resources,action)
        self.approvals[c["id"]]=key
        return key

    def check_permit(self, c, stance, resources, action):
        require(self.approvals.get(c["id"])==approval_key(c,stance,resources,action),
                "stance_or_hand_changed_repreview","stale_preview")

    def checkpoint(self):
        return {"allowed":sorted(self.allowed),"approvals":dict(self.approvals)}

    def restore(self, state):
        self.allowed=set(state["allowed"])
        self.approvals=dict(state["approvals"])
