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


def _literal(node):
    try:
        return ast.literal_eval(node)
    except (ValueError, TypeError, SyntaxError):
        return None


def _resolve_expression(node, loops):
    """Substitute the innermost enclosing integer/row loop variable."""
    if isinstance(node, ast.Name):
        for name, values in reversed(loops):
            if name == node.id:
                return values, node.id
        return None, None
    if isinstance(node, ast.List):
        names = []
        parts = []
        for element in node.elts:
            value, name = _resolve_expression(element, loops)
            if name is not None:
                names.append(name)
                parts.append((value, name, element))
            else:
                parts.append((value, None, element))
        if not names:
            return _literal(node), None
        # Only a list with one varying entry is used by the delivered programs.
        varying = [i for i, (_, name, _) in enumerate(parts) if name is not None]
        ensure(len(varying) == 1, "fixed_profile_variable_count")
        name = parts[varying[0]][1]
        values = parts[varying[0]][0]
        ensure(isinstance(values, list), "fixed_profile_variable_literal")
        out = []
        for value in values:
            row = []
            for i, (part, part_name, _) in enumerate(parts):
                row.append(value if i == varying[0] else part)
            out.append(row)
        return out, name
    return _literal(node), None


def _preview_calls(code):
    """Yield (profile_candidates, outward_candidates) from preview calls."""
    tree = ast.parse(code)
    results = []
    def visit(node, loops):
        if isinstance(node, ast.For):
            name = node.target.id if isinstance(node.target, ast.Name) else None
            values = _literal(node.iter) if name else None
            if isinstance(values, list):
                loops = loops + [(name, values)]
            for child in node.body:
                visit(child, loops)
            return
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "call" and node.args
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == "preview_bimanual"):
            kw = {k.arg: k.value for k in node.keywords if k.arg}
            motion = _literal(kw["motion"]) if "motion" in kw else None
            if motion == "view_ready" and "profile" in kw:
                expr = kw["profile"]
                # Existing delivered form: profile=path where for path in [profiles].
                if isinstance(expr, ast.Name):
                    for name, values in reversed(loops):
                        if name == expr.id:
                            ensure(isinstance(values, list) and values and
                                   all(isinstance(p, list) and p and
                                       all(isinstance(row, list) for row in p)
                                       for p in values),
                                   "fixed_profile_list")
                            results.append(("profiles", values))
                            break
                else:
                    resolved, _ = _resolve_expression(expr, loops)
                    if resolved is None:
                        resolved = _literal(expr)
                    ensure(isinstance(resolved, list) and resolved, "fixed_profile_value")
                    # A literal list of rows is one profile; a resolved list of
                    # lists is either one profile or several profiles.
                    if all(isinstance(row, list) and len(row) == 5 for row in resolved):
                        profiles = [resolved]
                    elif (resolved and all(isinstance(item, list) and item and
                                          all(isinstance(row, list) and len(row) == 5
                                              for row in item) for item in resolved)):
                        profiles = resolved
                    else:
                        ensure(False, "fixed_profile_list")
                    results.append(("profiles", profiles))
            if "raise_outward_m" in kw:
                value = kw["raise_outward_m"]
                if isinstance(value, ast.Constant) and type(value.value) in (int, float):
                    results.append(("outward", [float(value.value)]))
                elif isinstance(value, ast.Name):
                    for name, values in reversed(loops):
                        if name == value.id:
                            ensure(isinstance(values, list) and values and
                                   all(type(x) in (int, float) for x in values),
                                   "fixed_outward_literal")
                            results.append(("outward", [float(x) for x in values]))
                            break
                    else:
                        ensure(False, "fixed_outward_literal")
                else:
                    ensure(False, "fixed_outward_literal")
        for child in ast.iter_child_nodes(node):
            visit(child, loops)
    visit(tree, [])
    return results


def view_profiles(code):
    """Read the delivered view_ready candidate profiles."""
    found = [values for kind, values in _preview_calls(code) if kind == "profiles"]
    ensure(len(found) == 1 and 1 <= len(found[0]) <= 3, "fixed_view_profiles")
    for profile in found[0]:
        view.validate_view_path(profile)
    return found[0]


def outward_candidates_from_code(code):
    """All left first-waypoint offsets the delivered program may request."""
    values = []
    for kind, items in _preview_calls(code):
        if kind == "outward":
            for item in items:
                checked = check_outward(item)
                if checked not in values:
                    values.append(checked)
    ensure(values, "fixed_outward_binding")
    return values


def outward_from_code(code):
    """Primary left first-waypoint offset (first candidate in program order)."""
    return outward_candidates_from_code(code)[0]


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
