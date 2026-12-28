"""Optional posture cost for a future view of one registered neighbor.

It has no role in contact, load, clearance or task acceptance. Projection is
still reported against the whole CAD envelope after the lift preview.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Aim:
    body: int
    offset: np.ndarray
    axis: np.ndarray
    center: np.ndarray
    weight: float

    @classmethod
    def calibrated(cls, body, cfg, center, weight):
        p, look, center = (
            np.asarray(x, dtype=float)
            for x in (cfg["position_m"], cfg["look_at_m"], center)
        )
        if (
            any(x.shape != (3,) or not np.isfinite(x).all() for x in (p, look, center))
            or not 0 < weight <= 0.2
            or np.linalg.norm(look - p) < 1e-6
            or not isinstance(body, int)
            or body <= 0
        ):
            raise ValueError("invalid camera goal")
        return cls(
            body, p.copy(), (look - p) / np.linalg.norm(look - p), center.copy(), weight
        )

    def cost(self, position, rotation, translation, angular):
        """Residual and analytic derivative using world-frame twist columns.

        Moving the mount translates the optical centre by ω × offset. The change
        to the unit ray is projected onto its tangent plane. The optical axis
        is independent of the calibrated horizon convention.
        """
        r = rotation @ self.offset
        front = rotation @ self.axis
        ray = self.center - position - r
        size = float(np.linalg.norm(ray))
        if not np.isfinite(size) or size < 1.0e-6:
            raise ValueError("singular camera goal")
        ray = ray / size
        dc = translation + np.cross(angular.T, r).T
        turn = np.cross(angular.T, front).T
        jac = turn + (dc - np.outer(ray, ray @ dc)) / size
        return self.weight * (front - ray), self.weight * jac

    def add(self, m, d, jp, jr, selection, errors, rows):
        import mujoco

        mujoco.mj_jacBody(m, d, jp, jr, self.body)
        value, jac = self.cost(
            d.xpos[self.body],
            d.xmat[self.body].reshape(3, 3),
            jp @ selection,
            jr @ selection,
        )
        errors.append(value)
        rows.append(jac)


KEY = "view_goal"
INDEX = "agent_hand_view_goals"
SCHEMA = {
    "type": "object",
    "description": (
        "Copy the view_goal of a stationary neighbor localized in the same RGB-D frame as the grasp target. "
        "For an unassisted planted grasp with lift_m>0, request a posture aimed at that neighbor. "
        "A soft objective only. Check diagnostics.view_posture and continuation.lift_camera, then reobserve after motion."
    ),
    "required": ["object_id", "observation_id", "signature"],
    "additionalProperties": False,
    "properties": {
        "object_id": {"type": "string", "pattern": "^[a-zA-Z0-9_]{1,96}$"},
        "observation_id": {"type": "string", "pattern": "^[0-9a-f]{32}$"},
        "signature": {"type": "string", "pattern": "^[0-9a-f]{64}$"},
    },
}
ERRORS = (
    AttributeError,
    IndexError,
    ValueError,
    KeyError,
    OSError,
    TypeError,
    OverflowError,
)


def validate(goal):
    import re

    from .common import require

    fields = SCHEMA["properties"]
    require(
        isinstance(goal, dict)
        and set(goal) == set(fields)
        and all(
            type(goal[k]) is str and re.fullmatch(fields[k]["pattern"], goal[k])
            for k in fields
        ),
        "invalid_view_goal",
    )


def _read(session, key):
    from .common import digest, require, rigid
    from .lift_view import _neighbor, mounted

    require(
        session.runtime["simulation_space"] == "vision"
        and key != session.manipulation_id,
        "not_a_neighbor",
    )
    obj = session.visual_objects[key]
    conf = session.vision_config["camera"]
    body = conf["body"]
    require(body.startswith("robot_1/"), "camera_mount")
    part = session.data.body(body)
    mount = mounted(conf, part.xpos, part.xmat)
    proof = _neighbor(session, key, obj, conf, mount)
    signature = digest(
        {
            "object_id": key,
            "observation": obj["observation_id"],
            "mesh": proof["mesh_sha256"],
            "identity": obj["identity"],
            "camera": proof["camera_sha256"],
            "mount": conf,
            "frame": obj["frame_id"],
            "pose": obj["world_T_object"],
        }
    )
    goal = {
        "object_id": key,
        "observation_id": obj["observation_id"],
        "signature": signature,
    }
    validate(goal)
    center = rigid(obj["world_T_object"])[:3, 3]
    return goal, session.visual_frames[obj["frame_id"]], center


def offer(session, result):
    """Pin the optional aim at localization. It never authorizes a grasp."""
    key = result.get("object_id")
    if (
        result.get("status") != "localized"
        or result.get("completed") is not True
        or not key
        or key == getattr(session, "manipulation_id", None)
    ):
        return
    try:
        bound, frame, _ = _read(session, key)
        if (
            bound["observation_id"] == result["observation_id"]
            and session.visual_objects[key]["frame_id"] == result["frame_id"]
        ):
            frame.setdefault(INDEX, {})[bound["observation_id"]] = bound["signature"]
            result[KEY] = bound
    except ERRORS:
        return


def resolve(session, continuation):
    """Recheck the current observation and digest before cache lookup, after restore and before execution."""
    from .common import Rejection, require

    if not isinstance(continuation, dict) or KEY not in continuation:
        return None
    item = continuation[KEY]
    validate(item)
    key = item["object_id"]
    require(key != session.manipulation_id, "view_goal_is_payload")
    try:
        actual, frame, center = _read(session, key)
        target = session.visual_objects[session.manipulation_id]
        if (
            item != actual
            or frame[INDEX][actual["observation_id"]] != actual["signature"]
            or target["frame_id"] != session.visual_objects[key]["frame_id"]
            or target["source"] != "sam3_wapr_rgbd"
        ):
            raise ValueError("view changed")
        cfg = session.vision_config["camera"]
        return Aim.calibrated(
            int(session.model.body(cfg["body"]).id), cfg, center, 0.07
        )
    except ERRORS as exc:
        raise Rejection(
            "stale_observation", "view_goal_changed", next_skill="locate_visible_object"
        ) from exc


def from_candidate(session, candidate, arguments=None):
    from .common import require

    spec = (candidate.get("preview") or {}).get("continuation")
    aim = resolve(session, spec)
    if aim is None or arguments is None:
        return aim
    require(
        arguments.get("support_mode", "natural") == "natural"
        and not any(
            arguments.get(k) is not None
            for k in ("idle_hand", "body_positions_world_m")
        )
        and not arguments.get("support_assistance")
        and not arguments.get("preserve_existing_grasp")
        and not arguments.get("body_adjustment"),
        "view_goal_requires_planted_grasp",
    )
    return aim


def request(session, args):
    from .common import require, scalar

    continuation = args.get("continuation")
    if not isinstance(continuation, dict) or KEY not in continuation:
        return
    lift = continuation.get("lift_m")
    scalar(lift, "lift_m", 0.0, 0.5)
    require(
        lift > 0
        and args.get("intent", "grasp") == "grasp"
        and not args.get("preserve_existing_grasp")
        and not args.get("auto_raise")
        and args.get("object_id") == session.manipulation_id,
        "view_goal_requires_explicit_planted_lift",
    )
    resolve(session, continuation)
