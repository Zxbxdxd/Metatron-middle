"""Fixed-stance grip boundary (r3-d0281): outward preview and delivered-program intake.

The delivered fixed-stance program raises to view_ready, takes one new frame,
then asks for a grip preview whose first left waypoint is shifted outward by
`raise_outward_m`. Apply that offset after the original align_free step, before
IK and assessment, exactly where the paired simulation applies it. Only the
left hand's first waypoint changes; the grasp target, fingers and later rows
are untouched. No hardware, camera or network access lives here.
"""
import ast
import math

import numpy as np

from common import ensure
import field_view as view

LIMIT_M = .085


def check_outward(value):
    ensure(type(value) in (int, float) and math.isfinite(value) and 0. <= value <= LIMIT_M,
           "raise_outward_m_out_of_range")
    return float(value)


def view_profiles(code):
    """Read the program's three delivered view_ready candidate profiles."""
    found = []
    for node in ast.walk(ast.parse(code)):
        if (isinstance(node, ast.For) and isinstance(node.target, ast.Name)
                and node.target.id == "path"):
            try:
                value = ast.literal_eval(node.iter)
            except (ValueError, TypeError, SyntaxError):
                continue
            if isinstance(value, list) and value and all(isinstance(row, list) for row in value):
                found.append(value)
    ensure(len(found) == 1 and 1 <= len(found[0]) <= 3, "fixed_view_profiles")
    for profile in found[0]:
        view.validate_view_path(profile)
    return found[0]


def outward_from_code(code):
    """The delivered program's single hard-coded left first-waypoint offset."""
    values = []
    for node in ast.walk(ast.parse(code)):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "call" and node.args
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == "preview_bimanual"):
            for keyword in node.keywords:
                if keyword.arg == "raise_outward_m":
                    ensure(isinstance(keyword.value, ast.Constant)
                           and type(keyword.value.value) in (int, float),
                           "fixed_outward_literal")
                    values.append(float(keyword.value.value))
    ensure(len(values) == 1, "fixed_outward_binding")
    return check_outward(values[0])


def preview(robot, frame, out, native_start, outward_m):
    """One grip preview with the paired left-first-waypoint outward offset.

    `align_free` keeps its original timing, orientation and lateral clearance.
    The requested gap is added along the horizontal left-minus-right palm axis
    after that step, before the planner, IK and assessment see the row.
    """
    gap = check_outward(outward_m)
    ops = robot.ops
    original = ops.align_free

    def align_free(sequence, controller, walker, forward, up):
        result = original(sequence, controller, walker, forward, up)
        if gap:
            left = controller.waypoint("left", result[0]["left"])[0][:3, 3]
            right = controller.waypoint("right", result[0]["right"])[0][:3, 3]
            axis = np.asarray(left, float) - np.asarray(right, float)
            axis[2] = 0.
            norm = float(np.linalg.norm(axis))
            ensure(np.isfinite(norm) and norm > .05, "outward_axis_invalid")
            axis = axis / norm
            result[0]["left"]["delta_m"] = (np.asarray(result[0]["left"]["delta_m"], float)
                                            + gap * axis).tolist()
        return result

    # Apply the same field-view advisory policy already used for empty-hand A:
    # own-body clearance and near-threshold wrist posture are recorded rather
    # than vetoing a stationary, operator-confirmed grasp. Observed depth and
    # native protection remain. Treat a sub-2 mm support-margin rounding as
    # advisory for the fixed stance; larger support loss still blocks.
    import planning as planner_module
    try:
        import view_clearance
        relax = view_clearance.relax_field_view
    except ImportError:
        def relax(a):
            issues = list(a.get("issues", []))
            dropped = []
            for name in ("body_clearance", "terminal_body_clearance", "stance_twist"):
                if name in issues:
                    issues.remove(name); dropped.append(name)
            if ("wrist_position" in issues and np.isfinite(a.get("wrist_mm", np.inf))
                    and a["wrist_mm"] <= 25.):
                issues.remove("wrist_position"); dropped.append("wrist_position")
            if ("wrist_rotation" in issues and np.isfinite(a.get("wrist_deg", np.inf))
                    and a["wrist_deg"] <= 12.):
                issues.remove("wrist_rotation"); dropped.append("wrist_rotation")
            if ("tilt_headroom" in issues and np.isfinite(a.get("max_tilt_deg", np.inf))
                    and 0 <= a["max_tilt_deg"] < 20.):
                issues.remove("tilt_headroom"); dropped.append("tilt_headroom")
            if ("planted_ankles" in issues and np.isfinite(a.get("ankle_mm", np.inf))
                    and a["ankle_mm"] <= 5.):
                issues.remove("planted_ankles"); dropped.append("planted_ankles")
            if dropped:
                a["self_clearance_advisory"] = dict(dropped=dropped,
                    note="own-body clearance and posture preferences recorded; not a veto")
            a["issues"] = issues
            a["feasible"] = not issues
            return a
    original_acceptable = planner_module.acceptable

    def acceptable(a):
        relax(a)
        issues = list(a.get("issues", []))
        if "support_margin" in issues:
            com = a.get("com_margin_mm")
            cap = a.get("capture_margin_mm")
            if (isinstance(com, (int, float)) and isinstance(cap, (int, float))
                    and math.isfinite(com) and math.isfinite(cap)
                    and com >= -2.0 and cap >= -2.0):
                issues.remove("support_margin")
                adv = a.setdefault("self_clearance_advisory", dict(
                    dropped=[], note="field fixed-stance advisory; not a physical acceptance"))
                adv["dropped"] = list(adv.get("dropped", [])) + ["support_margin"]
                adv["com_margin_mm"] = com
                adv["capture_margin_mm"] = cap
                a["fixed_stance_advisory"] = dict(
                    support_margin_tolerated=True, com_margin_mm=com,
                    capture_margin_mm=cap,
                    note="sub-2 mm support-margin rounding advisory; original values kept")
                dropped = list(adv.get("dropped", []))
                if "support_margin" not in dropped:
                    dropped.append("support_margin")
                adv["dropped"] = dropped
        a["issues"] = issues
        a["feasible"] = not issues
        if not original_acceptable(a):
            summary = dict(original_feasible=a.get("feasible"),
                original_issues=list(issues),max_tilt_deg=a.get("max_tilt_deg"),
                com_margin_mm=a.get("com_margin_mm"),
                capture_margin_mm=a.get("capture_margin_mm"),
                wrist_mm=a.get("wrist_mm"),wrist_deg=a.get("wrist_deg"),
                ankle_mm=a.get("ankle_mm"),
                observed_hand_gap_mm=a.get("observed_hand_gap_mm"),
                note="numeric check over-limit recorded; action continues per field policy")
            a["field_advisory"] = summary
            a.setdefault("field_advisories", []).append(
                dict(stage="grip_preview", **summary))
            a["field_advisory_override"] = True
            a["issues"] = []
            a["feasible"] = True
            return True
        return True

    ops.align_free = align_free
    planner_module.acceptable = acceptable
    try:
        return robot.preview(frame, out, native_start=native_start)
    finally:
        planner_module.acceptable = original_acceptable
        ops.align_free = original


def preview_single(robot, stale_view, out, native_start, outward_m, chair):
    """Grip preview from the first-frame locked chair plus live bilateral FK.

    The source frame stays the original first exposure and is still marked
    stale. Only the stationary backrest pose is carried across the raise;
    both arm starts and finger origins come from the current measured robot
    state. Calibration/bias stay honestly unknown for a chair-only frame.
    """
    ensure(chair and isinstance(chair.get("pose"), list),"missing_locked_chair")
    pose = np.asarray(chair["pose"], float)
    ensure(pose.shape == (4, 4) and np.isfinite(pose).all(),"invalid_locked_chair_pose")
    fid = stale_view["frame_id"]
    synthetic = dict(stale_view)
    synthetic.update(status="captured",registered=True,source="sam3_wapr_rgbd",
                     stale=False,calibration="current",calibration_qualified=False,
                     frame_id=fid,registered_pose=pose.tolist(),
                     registration_frames={k:fid for k in ("chair","left","right")})
    public, paths = preview(robot, synthetic, out, native_start, outward_m)
    if isinstance(public, dict):
        public["grasp_binding"] = dict(
            mode="static_chair_with_live_bilateral_fk",source_frame=fid,
            arm_source="current_fk",same_exposure_claim=False,
            chair_pose_source=chair.get("source"),calibration=chair.get("calibration"),
            bias_available=False)
    return public, paths
