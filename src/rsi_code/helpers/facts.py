"""Independent views of caller-supplied public facts. No side effects or decision policy."""

from __future__ import annotations

from math import isfinite


def _row(value):
    return value if isinstance(value, dict) else {}


def _flag(value):
    return value if type(value) is bool else None


def _text(value):
    return value if isinstance(value, str) and value else None


def _value(value):
    return value if type(value) is int or (type(value) is float and isfinite(value)) else None


def _and(*vals):
    if any(x is False for x in vals):
        return False
    return True if all(x is True for x in vals) else None


def hand_facts(obs, side, object_id):
    """The raw ID can outlive the grasp. Do not merge evidence across hands."""
    if side not in ("left", "right") or not _text(object_id):
        raise ValueError("explicit side and object_id required")
    row = _row(_row(_row(obs).get("hand_resources")).get(side))
    occupied, state = _flag(row.get("occupied")), _text(row.get("state"))
    actual = _text(row.get("object_id"))
    matches = actual == object_id if actual else None
    lost = (state == "lost") if state else None
    bound = _and(occupied, matches, False if lost is True or state == "free" else True)
    raw = row.get("fingers")
    digits = None
    if isinstance(raw, (list, tuple)) and all(_text(x) for x in raw):
        names = set(raw)
        if names <= {"thumb", "index", "middle", "ring", "pinky", "little"}:
            digits = "thumb" in names and bool(names - {"thumb"})
    return dict(
        side=side,
        time_s=_value(_row(obs).get("time_s")),
        state=state,
        observed_id=actual,
        id_matches=matches,
        occupied=occupied,
        bound=bound,
        lost=lost,
        opposed_touch=_flag(row.get("opposed_touch")),
        thumb_plus_other=digits,
        stable_hold=_flag(row.get("stable_hold")),
        conflict=bool(
            (occupied is True and (state in ("lost", "free") or actual is None))
            or (occupied is False and row.get("stable_hold") is True)
        ),
    )


def placement_facts(receipt):
    """Independent optional fields. Unknown fields remain None. Deliberately no aggregate success flag."""
    r = _row(receipt)
    flags = {
        k: _flag(r.get(k))
        for k in (
            "completed",
            "physics_advanced",
            "opening_started",
            "fully_opened",
            "detached",
            "released",
            "supported",
            "stable",
            "inside_destination",
            "exact_pose_matched",
            "withdrawn",
        )
    }
    contacts = r.get("support_contacts")
    if not isinstance(contacts, (list, tuple)) or not all(_text(x) for x in contacts):
        contacts = None
    raw = _row(r.get("release_motion"))
    return dict(
        **flags,
        quiet_2s=_flag(raw.get("quiet_2s")),
        support_contacts=list(contacts) if contacts is not None else None,
        status=_text(r.get("status")),
        error=_text(r.get("error")),
        failed_phase=_text(r.get("failed_phase")),
        support_window_s=_value(r.get("support_window_s")),
    )


def nav_facts(clearance, obs, *, carry_hand=None, target_xy_m=None, target_yaw_rad=None):
    """Expose the clearance check and steering readiness separately. Do not change the target."""
    if carry_hand not in (None, "left", "right"):
        raise ValueError("invalid carry_hand")
    row = _row(clearance)
    s = _text(row.get("status"))
    gate = row.get("movement_gate")
    gate_present = bool(gate) if "movement_gate" in row else None
    # The documented test allows absent or null movement_gate on observed_clear.
    clear = not bool(gate) if s == "observed_clear" else False if s == "blocked" else None
    sweep = _text(_row(row.get("held_sweep")).get("side"))
    settling = _row(_row(_row(obs).get("robot")).get("settling"))
    from .geometry import _arr, _number, yaw_delta

    target_matches = {}
    if target_xy_m is not None:
        expected = _arr(target_xy_m, (2,))
        try:
            target_matches["xy"] = bool((_arr(row.get("target_xy_m"), (2,)) == expected).all())
        except ValueError:
            target_matches["xy"] = None
    if target_yaw_rad is not None:
        yaw = _number(target_yaw_rad)
        try:
            target_matches["yaw"] = abs(yaw_delta(yaw, row.get("target_yaw_rad"))) <= 1e-12
        except ValueError:
            target_matches["yaw"] = None
    return dict(
        status=s,
        target_matches=target_matches,
        check_completed=_flag(row.get("completed")),
        gate_present=gate_present,
        observed_clear=clear,
        held_side=sweep,
        held_side_matches=(sweep == carry_hand) if carry_hand and sweep else None,
        settled=_flag(settling.get("settled")),
        steering_ready=_flag(settling.get("steering_ready")),
    )


def grasp_facts(prep, *, side, object_id, observation_id):
    """Compare receipt identifiers with explicit current public identifiers. No re-plan or arg editing."""
    if side not in ("left", "right") or not _text(object_id) or not _text(observation_id):
        raise ValueError("explicit side, object_id and observation_id required")
    r = _row(prep)
    args, query = _row(r.get("grasp_arguments")), _row(r.get("query"))
    matches = {}
    for k, v in (("side", side), ("object_id", object_id), ("observation_id", observation_id)):
        values = [item[k] for item in (r, query, args) if item.get(k) is not None]
        matches[k] = all(x == v for x in values) if values else None
    branches = [
        k
        for k in (
            "grasp_arguments",
            "repeat_prepare_arguments",
            "approach_grasp_arguments",
            "current_grasp_arguments",
            "planted_preview_arguments",
            "settle_base_arguments",
            "move_hand_arguments",
        )
        if _row(r.get(k))
    ]
    return dict(
        ready=_flag(r.get("ready")),
        status=_text(r.get("status")),
        next_skill=_text(r.get("next_skill")),
        present=branches,
        matches=matches,
        has_candidate=bool(_text(args.get("candidate_id"))),
    )


def settling_facts(obs, *, target_xy_m=None, target_yaw_rad=None):
    """Do not use steering readiness as evidence of arrival or of continuous support."""
    from math import hypot

    from .geometry import _arr, _number, yaw_delta

    r = _row(_row(obs).get("robot"))
    s = _row(r.get("settling"))
    unmet = s.get("unmet")
    result = dict(
        time_s=_value(_row(obs).get("time_s")),
        settled=_flag(s.get("settled")),
        steering_ready=_flag(s.get("steering_ready")),
        window_s=_value(s.get("window_s")),
        max_speed_m_s=_value(s.get("max_speed_m_s")),
        unmet=(list(unmet) if isinstance(unmet, (list, tuple)) and all(_text(x) for x in unmet) else None),
        position_m=None,
        yaw_rad=None,
        delta_xy_m=None,
        distance_m=None,
        delta_yaw_rad=None,
    )
    if target_xy_m is not None:
        target_xy_m = _arr(target_xy_m, (2,))
    if target_yaw_rad is not None:
        target_yaw_rad = _number(target_yaw_rad)
    try:
        position = _arr(r.get("position_m"), (3,))
        result["position_m"] = position.tolist()
        if target_xy_m is not None:
            delta = target_xy_m - position[:2]
            result.update(delta_xy_m=delta.tolist(), distance_m=hypot(*delta))
    except ValueError:
        pass
    try:
        result["yaw_rad"] = _number(r.get("yaw_rad"))
        if target_yaw_rad is not None:
            result["delta_yaw_rad"] = yaw_delta(target_yaw_rad, result["yaw_rad"])
    except ValueError:
        pass
    return result


def hinge_facts(obs, object_id):
    """Keep measured opening, joint coordinates and predicted free coast distinct."""
    from .geometry import Unavailable, _arr, _number, _unit

    if not _text(object_id):
        raise Unavailable("object_id_required")
    row = _row(_row(_row(obs).get("objects")).get(object_id))
    h = _row(row.get("hinge_motion"))
    if not h:
        raise Unavailable("missing_hinge")
    try:
        same_time = abs(_number(obs.get("time_s")) - _number(row.get("time_s"))) <= 1e-7
        same_time = same_time and abs(_number(row.get("age_s", 0.0))) <= 1e-7
    except ValueError:
        same_time = None
    if row.get("disturbed") is True or row.get("current") is False:
        same_time = False
    out = {k: _value(h.get(k)) for k in ("opening_rad", "opening_speed_rad_s", "max_opening_rad")}
    out.update(
        object_id=object_id,
        observation_id=_text(row.get("observation_id")),
        time_s=_value(row.get("time_s")),
        current=same_time,
        joint_rad=_value(row.get("joint_rad")),
        joint_velocity_rad_s=_value(row.get("joint_velocity_rad_s")),
        estimate=_text(h.get("estimate")),
        free_stop_opening_rad=_value(h.get("free_stop_opening_rad")),
    )
    for key, read in [
        ("pivot_world_m", lambda x: _arr(x, (3,))),
        ("opening_axis_world", lambda x: _unit(x, 3)),
    ]:
        try:
            out[key] = read(h.get(key)).tolist()
        except ValueError:
            out[key] = None
    return out
