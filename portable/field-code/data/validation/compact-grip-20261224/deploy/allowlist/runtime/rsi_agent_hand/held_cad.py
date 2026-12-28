"""Transport *identity* for the CAD footprint of one stable grasp.

A disturbed observation never supplies an object pose or support surface.
The active verified candidate binds its original mask, ID and local mesh.
The old transform is not returned and cannot become the current target.
"""

from . import SIDES
from .common import digest, is_hash, require, rigid, scalar


def from_grip(session, name, token):
    """Check the active slot and archived candidate before returning its mesh identity."""
    from rsi_vision.identity import POSE_SOURCE, verified_pose

    old = (getattr(session, "disturbed_visual_objects", None) or {}).get(name) or {}
    event = old.get("disturbance") or {}
    require(
        session.runtime.get("simulation_space") == "vision"
        and name == getattr(session, "manipulation_id", None)
        and name not in session.visual_objects
        and token == getattr(session, "registered_observation", None)
        and old.get("source") == POSE_SOURCE
        and verified_pose(old, name, token)
        and event.get("reason") == "robot_contact",
        "registered_payload_required",
        "stale_observation",
        next_skill="locate_visible_object",
    )
    observed = scalar(old["time_s"], "registration_time_s", 0.0)
    contact = scalar(event["time_s"], "disturbance_time_s", 0.0)
    require(
        observed <= contact <= float(session.data.time),
        "grip_event_order",
        "stale_observation",
    )
    held = getattr(session.robot, "held_object_reference", None) or {}
    side = held.get("side")
    cid = held.get("candidate_id")
    require(
        held.get("stable_hold") is True
        and side in SIDES
        and side == getattr(session, "active_side", None)
        and held.get("object_id") == name
        and isinstance(cid, str)
        and cid.startswith("agent_hand-")
        and cid == session.candidate_reference
        and held.get("source") == "bound_visual_pose_and_measured_hand_at_squeeze",
        "stable_grip_identity_required",
        "stale_observation",
    )
    rigid(held["hand_T_object"])
    rows = [c for c in session.catalog["candidates"] if c.get("id") == cid]
    require(len(rows) == 1, "held_candidate_missing_or_ambiguous", "source_mismatch")
    c = rows[0]
    binding = c["binding"]
    check_id = binding["identity"]
    require(
        c["side"] == binding["side"] == side
        and binding.get("source") == POSE_SOURCE
        and binding.get("observation_id") == token
        and is_hash(check_id.get("mesh_sha256"))
        and is_hash(check_id.get("mask_sha256"))
        and check_id == old["identity"],
        "held_payload_registration_changed",
        "source_mismatch",
    )
    # Signed bytes, catalog membership and the full original binding are all
    # verified. Never sign a new candidate using the contents of the live slot.
    session._agent_hand.verify(c, binding)
    return {
        "source": POSE_SOURCE,
        "frame_id": check_id["frame_id"],
        "identity": dict(check_id),
        "observation_id": token,
        "cad_only": True,
        "reference": {
            "side": side,
            "candidate_id": cid,
            "bound_observation_id": token,
            "identity_sha256": digest(check_id),
            "disturbance_s": contact,
            "use": "local_geometry_only",
        },
    }


def proof(session):
    """Same CAD permission at issue and at consumption of a reviewed offer."""
    name = session.manipulation_id
    if name in session.visual_objects:
        return None
    return from_grip(session, name, session.registered_observation)["reference"]
