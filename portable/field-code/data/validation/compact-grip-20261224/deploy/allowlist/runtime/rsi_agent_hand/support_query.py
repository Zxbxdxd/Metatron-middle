"""Bound, read-only query for a possible horizontal landing height."""

import json
import re
from pathlib import Path

import numpy as np

from .common import Rejection, canonical, digest, file_hash, is_hash, require
from .geometry import Surface
from .support_depth import estimate
from . import surface_instance as masks

NAME = "estimate_placement_surface"


def schema():
    ident = {"type": "string", "pattern": "^[A-Za-z0-9_]{1,96}$"}
    token = {"type": "string", "pattern": "^[a-f0-9]{32}$"}
    fields = {
        "payload_id": ident,
        "payload_observation_id": token,
        "support_id": ident,
        "support_observation_id": token,
        "world_T_object": {
            "type": "array",
            "minItems": 4,
            "maxItems": 4,
            "items": {
                "type": "array",
                "minItems": 4,
                "maxItems": 4,
                "items": {"type": "number"},
            },
        },
        "gap_m": {"type": "number", "minimum": 0, "maximum": 0.015},
    }
    return {
        "description": (
            "Read-only Z estimate for an upright flat circular base on a visible near-horizontal inner surface. "
            "After a stable lift, supply the original registered payload observation ID and "
            "the new support observation ID. The held candidate verifies only local geometry. "
            "Provide the registered payload identity (only its CAD is used), a fresh separately registered support "
            "in the current RGB-D frame, your proposed world_T_object and desired nominal gap in metres. "
            "Optional support_center.xy_m fits the visible bowl profile in world coordinates. "
            "This does not change the target or registration. If choosing new XY, query the footprint again. "
            "XY and rotation remain yours. Check the returned target via preview_held_placement and explicitly "
            "choose the actual placement. Cannot certify contact or motion. Reobserve after a disturbance."
        ),
        "parameters": {
            "type": "object",
            "additionalProperties": False,
            "properties": {**fields,masks.KEY:masks.fields()},
            "required": list(fields),
        },
    }


def bound_file(root, key, name):
    path = root / key / name
    require(
        path.is_file()
        and not path.is_symlink()
        and path.resolve().parent == (root / key)
        and path.stat().st_size <= 32 * 2**20,
        "unavailable_sensor_input",
        "source_mismatch",
    )
    return path


def _query(session, q):
    from rsi_vision.identity import POSE_SOURCE, verified_pose

    require(
        type(q) is dict and set(q)-{masks.KEY} == set(schema()["parameters"]["required"]),
        "placement_estimate_fields",
    )
    canonical(q)
    use_class=masks.requested(q)
    for k in ("payload", "support"):
        name, token = q[k + "_id"], q[k + "_observation_id"]
        require(
            isinstance(name, str)
            and re.fullmatch("[a-zA-Z0-9_]{1,96}", name)
            and isinstance(token, str)
            and re.fullmatch("[a-f0-9]{32}", token),
            "identity_fields",
        )
    require(q["payload_id"] != q["support_id"], "distinct_support_required")
    root = Path(session.runtime_directory).resolve() / "registered"
    require(not root.is_symlink(), "registered_assets_required", "source_mismatch")
    sensor = Path(session.output).resolve() / "vision"
    require(not sensor.is_symlink(), "verified_frame_root", "source_mismatch")
    views = {}
    models = {}
    for k in ("payload", "support"):
        name = q[k + "_id"]
        obj = session.visual_objects.get(name)
        if k == "payload" and obj is None:
            from .held_cad import from_grip
            obj = from_grip(session,name,q["payload_observation_id"])
        require(
            obj
            and obj.get("source") == POSE_SOURCE
            and verified_pose(obj, name, q[k + "_observation_id"]),
            "registered_" + k + "_required",
            "stale_observation",
            next_skill="locate_visible_object",
        )
        pin = obj["identity"]["mesh_sha256"]
        require(is_hash(pin), "registration_mesh_digest", "source_mismatch")
        models[k] = Surface.read(bound_file(root, name, "shape.obj"), pin)
        views[k] = obj
    support = views["support"]
    fid = support["frame_id"]
    oid = q["support_observation_id"]
    now = float(session.data.time)
    rec = session.visual_frames.get(fid)
    require(
        rec
        and isinstance(fid, str)
        and re.fullmatch("[a-f0-9]{32}", fid)
        and rec["time_s"] == now
        and support["time_s"] == now
        and q["support_id"]
        not in (getattr(session, "disturbed_visual_objects", {}) or {}),
        "support_frame_expired",
        "stale_observation",
        next_skill="observe",
    )
    require(
        Path(rec["directory"]).resolve() == sensor / fid
        and Path(support["artifact_directory"]).resolve() == sensor / oid,
        "capture_binding",
        "source_mismatch",
    )
    files = {
        n: bound_file(sensor, fid, n)
        for n in ("depth.npy", "camera.json", "robot_depth_matches.npy")
    }
    files["selected_mask.npy"] = bound_file(sensor, oid, "selected_mask.npy")
    cam = json.loads(files["camera.json"].read_text())
    require(cam["time_s"] == now, "camera_time_mismatch", "stale_observation")
    pins = {k: file_hash(p) for k, p in files.items()}
    pixels = {
        k: np.load(p, allow_pickle=False)
        for k, p in files.items()
        if k.endswith(".npy")
    }
    mask = pixels["selected_mask.npy"]
    import hashlib

    require(
        mask.dtype == np.bool_
        and hashlib.sha256(mask.tobytes()).hexdigest()
        == support["identity"]["mask_sha256"]
        and all(pins[k] == file_hash(p) for k, p in files.items())
        and json.loads(files["camera.json"].read_text()) == cam,
        "capture_changed",
        "source_mismatch",
    )
    if use_class:
        mask,mask_evidence=masks.sample(session,q["support_id"])
    result = estimate(
        camera=cam,
        depth=pixels["depth.npy"],
        instance=mask,
        robot=pixels["robot_depth_matches.npy"],
        payload=models["payload"],
        support=models["support"],
        world_T_support=support["world_T_object"],
        world_T_payload=q["world_T_object"],
        gap_m=q["gap_m"],
    )
    evidence = {
        "payload_mesh": models["payload"].sha,
        "support_mesh": models["support"].sha,
        "capture": fid,
        "support_time_s": now,
        "support_pose": support["world_T_object"],
        "frame_files": pins,
        "source": POSE_SOURCE,
        "request": q,
    }
    if use_class:
        evidence["support_sampling"]=mask_evidence
    if views["payload"].get("cad_only") is True:
        evidence["payload_reference"] = views["payload"]["reference"]
    result.update(evidence=evidence, evidence_sha256=digest(evidence))
    return result


def query(session, arguments):
    try:
        return _query(session, arguments)
    except Rejection as e:
        row = e.receipt()
    except (ValueError, TypeError, KeyError, IndexError, AttributeError, OverflowError):
        row = Rejection("invalid_request", "malformed_registered_support").receipt()
    except (OSError, EOFError):
        row = Rejection("source_mismatch", "sensor_artifact_unavailable").receipt()
    return {
        **row,
        "authorizes_motion": False,
        "measured_support": None,
        "release_verified": False,
    }
