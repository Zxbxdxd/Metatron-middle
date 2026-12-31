"""Two public protocols. Only validate references to evidence; never choose a motion."""
from __future__ import annotations

from dataclasses import dataclass
from math import hypot, isfinite

from rsi_code.contracts import digest

from .contracts import require


def number(v):
    return type(v) in (int, float) and isfinite(v)


def pair(v):
    return isinstance(v, list) and len(v) == 2 and all(number(x) for x in v)


def vector(v, n):
    return isinstance(v, list) and len(v) == n and all(number(x) for x in v)


def measured_hands(obs):
    for side in ("left", "right"):
        hand = obs["robot"]["hands"][side]
        require(vector(hand.get("command_rad"), 6) and vector(hand.get("encoder_rad"), 6)
                and isinstance(hand.get("fk"), list) and len(hand["fk"]) == 4
                and all(vector(v, 4) for v in hand["fk"]), "missing_hand_feedback")


def held_record(args, result):
    """A4 reports occupied sides declared to the gait planner, not a load sensor."""
    robot = result.get("observation", {}).get("robot", {})
    return dict(declared=args.get("held"), echo=result.get("held"),
                clearance=result.get("held_clearance"), unverified=result.get("held_unverified_sides"),
                robot_report=robot.get("held"), independent_grasp_verified=None,
                hands_sha256=digest(robot["hands"]) if robot.get("hands") else None,
                segment_reads=len(result.get("hand_readbacks", [])))


def occupied(value):
    require(isinstance(value, list) and all(v in ("left", "right") for v in value)
            and len(set(value)) == len(value), "invalid_held_sides")
    return set(value)


def check_held(tool, args, result):
    """The owner may canonicalize side order. Preserve both lists verbatim."""
    report = held_record(args, result)
    claimed = report["declared"]
    if tool == "change_stance":
        require(occupied(claimed) == occupied(report["echo"]) and result.get("vision_stale") is True,
                "stance_feedback_mismatch")
        if report["clearance"] == "not_applicable":
            require(not claimed, "held_clearance_conflict")
        if report["unverified"] is not None:
            require(occupied(report["unverified"]) <= occupied(claimed)
                    and (not report["unverified"] or report["clearance"] == "unverified"),
                    "held_clearance_conflict")
    if report["robot_report"] is not None:
        actual = occupied(report["robot_report"])
        if report["echo"] is not None:
            require(actual == occupied(report["echo"]), "held_readback_conflict")


@dataclass(frozen=True)
class Plan:
    sequence: int
    binding: str        # session, program, lease, contract, frame and action epoch
    argument: str       # public plan_id or canonical digest of the exact executable rows
    source: str
    evidence: str       # preview request, candidate provenance, registration, scope
    registrations: str | None = None


class Chair:
    transitions = {"move_bimanual": "grip", "push_bimanual": "push",
                   "fine_translation": "push", "release_bimanual": "released"}

    def __init__(self):
        self.phase = "free"

    def invalidate(self):
        pass

    def check(self, tool, args, view):
        if tool in ("change_stance", "preview_bimanual", "move_bimanual"):
            require(self.phase == "free", "free_phase_required")
        if tool == "preview_bimanual":
            require(view.get("registered") is True and not view.get("navigation_only")
                    and view.get("source", "sam3_wapr_rgbd") == "sam3_wapr_rgbd"
                    and args["observation_id"] == view["frame_id"],
                    "current_chair_registration_required")
        if tool == "push_bimanual":
            require(self.phase in ("grip", "push"), "grip_required")
            require(.025 <= hypot(*args["xy_m"]) <= 2.75, "push_range")
        if tool in ("fine_translation", "release_bimanual"):
            require(self.phase == "push", "push_required")
        if tool == "fine_translation":
            require(.005 <= hypot(*args["xy_m"]) <= .10, "fine_range")

    @staticmethod
    def key(args):
        return args["plan_id"]

    def accept(self, tool, args, result, view, seq, binding, consumed):
        phase = self.transitions.get(tool, self.phase)
        require(result["observation"]["robot"]["control_phase"] == phase, "phase_mismatch")
        if tool == "preview_bimanual":
            require(result.get("observation_id") == view["frame_id"] and result.get("preview") is True,
                    "plan_not_bound_to_frame")
            if result["assessment"].get("feasible") is not True:
                return None
            plan = result.get("plan_id")
            require(isinstance(plan, str) and plan, "missing_plan")
            return Plan(seq, binding, plan, "plan_id", digest([args, view, plan]))
        if tool == "push_bimanual":
            require(pair(result.get("palm_mean_xy_m")) and len(result["estimated_weak"]) == 2
                    and all(type(v) is bool for v in result["estimated_weak"]), "push_feedback_missing")
        if tool == "release_bimanual":
            require(result.get("released") is True, "release_unconfirmed")
        if tool == "fine_translation":
            require(pair(result.get("actual_xy_m")), "fine_feedback_missing")
        self.phase = phase


class Oven:
    phase = "oven"
    ids = ("object_id", "instance_id", "frame_id", "observation_id", "pose_source",
           "frame_time_s", "depth_time_s", "source", "calibration")

    def __init__(self):
        self.candidates = {}

    def invalidate(self):
        self.candidates.clear()

    @staticmethod
    def key(args):
        return digest(args["segments"])

    def registration(self, view, object_id, observation_id, *, contact=False):
        item = view["registered"].get(object_id)
        nav = view.get("navigation_only", {})
        require(nav is not True and (not isinstance(nav, dict) or object_id not in nav),
                "navigation_only")
        require(item and item.get("object_id") == object_id and item.get("instance_id")
                and observation_id and item.get("observation_id") == observation_id
                and item.get("frame_id") == view["frame_id"]
                and item.get("pose_source") == "current" and object_id not in view.get("invalidated", {})
                and number(view["frame_time_s"])
                and item.get("frame_time_s") == item.get("depth_time_s") == view["frame_time_s"]
                and item.get("source") == view["source"] == "sam3_wapr_rgbd"
                and item.get("calibration") == view["calibration"], "registration_mismatch")
        if contact:
            require(view["calibration"] == "current" and item.get("cad")
                    and sum(o.get("cad") == item["cad"] and o.get("pose_source") == "current"
                            for o in view["registered"].values()) == 1,
                    "contact_requires_current_registration")
            if item.get("cad") == "door":
                target = view["targets"]["door"]
                instance = target["instances"][item["instance_id"]]
                component = instance.get("component", {})
                require(not target.get("reason") and not instance.get("reason")
                        and len(target["instances"]) == 1
                        and instance.get("object_id") == object_id
                        and component.get("supported") is True
                        and component.get("region") == "vertical_handle", "ambiguous_handle")
        return {k: item[k] for k in self.ids}

    def match(self, row, registration):
        require(all(row.get(k) == val for k, val in registration.items()), "registration_mismatch")

    def references(self, rows, view, bindings=None):
        if bindings is not None:
            require(isinstance(bindings, list) and len(bindings) == len(rows), "missing_segment_bindings")
        evidence = []
        for index, row in enumerate(rows):
            pair_binding = None if bindings is None else bindings[index]
            if "registration" in row:
                rigid = row["registration"]
                actual = self.registration(view, rigid["object_id"], rigid["observation_id"], contact=True)
                self.match(rigid, actual)
                if bindings is not None:
                    require(pair_binding.get("rigid") == rigid, "rigid_binding_mismatch")
                evidence.append(["rigid", actual])
            for side in ("left", "right"):
                target = row.get(side, {})
                link = {} if bindings is None else pair_binding.get(side, {})
                if "candidate" in target:
                    key = target["candidate"]
                    candidate = self.candidates.get(key)
                    require(candidate and candidate["side"] == side, "candidate_or_side_mismatch")
                    obj = candidate["registration"]
                    actual = self.registration(view, obj["object_id"], obj["observation_id"], contact=True)
                    self.match(obj, actual)
                    if bindings is not None:
                        require(link.get("candidate") == key, "candidate_binding_mismatch")
                    evidence.append([side, key, target.get("stage"), candidate])
                if "contact_object_id" in target or "contact_observation_id" in target:
                    actual = self.registration(view, target["contact_object_id"],
                                               target["contact_observation_id"], contact=True)
                    if bindings is not None:
                        require(all(link.get(k) == actual[k] for k in ("object_id", "observation_id")),
                                "contact_binding_mismatch")
                    evidence.append([side, actual])
        return evidence

    def check(self, tool, args, view):
        if "object_id" in args:
            self.registration(view, args["object_id"], args["observation_id"],
                              contact=tool == "rigid_hand_path")
        if "segments" in args:
            self.references(args["segments"], view)

    def accept(self, tool, args, result, view, seq, binding, consumed):
        if "object_id" in args:
            obj = self.registration(view, args["object_id"], args["observation_id"])
            self.match(result, obj)
            if tool == "generate_grasps":
                require(isinstance(result["candidates"], list)
                        and result["found"] is bool(result["candidates"]), "candidate_count_conflict")
                for c in result["candidates"]:
                    self.match(c["registration"], obj)
                    require(c["side"] == args["side"] and isinstance(c["id"], str) and c["id"],
                            "candidate_side_mismatch")
                    record = dict(side=c["side"], registration=obj, digest=digest(c))
                    require(self.candidates.get(c["id"], record) == record, "candidate_redefined")
                    self.candidates[c["id"]] = record
            if tool == "rigid_hand_path":
                for row in result["segments"]:
                    self.match(row["registration"], obj)
        if tool == "preview_bimanual":
            assessment = result["assessment"]
            if assessment.get("feasible") is not True or result.get("clear_path_ready") is False:
                return None
            require(assessment["environment"]["frame_id"] == view["frame_id"]
                    and assessment["environment"].get("stale") is False, "preview_frame_mismatch")
            direct = args.get("clearance_mode", "direct") == "direct"
            rows = args["segments"] if direct else result.get("clear_segments")
            require(isinstance(rows, list) and 1 <= len(rows) <= 14, "missing_expanded_path")
            registrations = result["registration_bindings"]
            refs = self.references(rows, view, registrations)
            require(direct or refs == self.references(args["segments"], view),
                    "expanded_contact_changed")
            # Bind the actual expansion, never fall back to the requested path.
            return Plan(seq, binding, digest(rows), "direct" if direct else "clear_segments",
                        digest([args, refs, registrations]), digest(registrations))
        if tool == "move_bimanual":
            self.endpoint(args, result, consumed, obstructed=False)
        if tool in ("move_bimanual", "change_stance", "hold"):
            check_held(tool, args, result)

    @staticmethod
    def endpoint(args, result, consumed, *, obstructed):
        require(consumed.registrations == digest(result.get("registration_bindings")),
                "executed_binding_mismatch")
        tracking = result.get("tracking") or {}
        reads = result.get("hand_readbacks")
        length = len(args["segments"])
        if "completed_segments" in result:
            done = result["completed_segments"]
            require(type(done) is int and (0 <= done < length if obstructed else done == length),
                    "invalid_confirmed_prefix")
        require(tracking.get("available") is True and tracking.get("stalled") is obstructed
                and result.get("execution_status") == ("obstructed" if obstructed else "completed")
                and isinstance(reads, list) and 1 <= len(reads) <= length
                and (obstructed or len(reads) == length), "execution_feedback_missing")
        for side in ("left", "right"):
            require(all(number(tracking[side].get(k)) for k in ("mm", "deg")),
                    "missing_wrist_tracking")
            for row in reads:
                require(all(vector(row[side].get(k), size) for k, size in
                            (("finger_error_rad", 6), ("remaining_mm", 3),
                             ("remaining_rotvec_rad", 3), ("measured_delta_mm", 3))),
                        "incomplete_hand_readback")
        if obstructed:
            check_held("move_bimanual", args, result)
            stop = result.get("obstruction") or tracking.get("obstruction") or {}
            require(not tracking.get("obstruction") or tracking["obstruction"] == stop,
                    "obstruction_mismatch")
            if "segment" in stop:
                require(type(stop["segment"]) is int and 1 <= stop["segment"] <= length
                        and len(reads) in (stop["segment"] - 1, stop["segment"]),
                        "invalid_stalled_prefix")
                require(result.get("completed_segments", stop["segment"]-1) == stop["segment"]-1,
                        "prefix_obstruction_conflict")
            if "tick" in stop:
                require(type(stop["tick"]) is int and stop["tick"] >= 0, "invalid_stalled_tick")

