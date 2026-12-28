"""RSI 3.0, v2 cell. Optional single forward approach, then the original r08 grasp to secure."""


def outcome(status, phase, reason):
    return {"status": status, "phase": phase, "reason": reason}


def stop_signal(row):
    # Only explicit owner/receipt fields. Do not inspect historical context
    # or infer a dispatch from time spent in planning.
    if not isinstance(row, dict):
        return "invalid_receipt"
    for key in ("physical_state_unknown", "stop_run", "physical_lock",
                "stop_reason", "stopped_reason", "error"):
        if row.get(key):
            return key
    for key in ("status", "code", "execution_status", "reason"):
        value = row.get(key)
        if value in ("emergency_stop", "control_stop", "attitude_protection",
                     "predicted_angle_protection", "hardware_angle_protection",
                     "simulation_angle_protection", "unknown", "execution_unknown",
                     "physical_state_unknown", "transport_lost", "timeout", "disconnected"):
            return value
    return None


def issue(reply, phase, expected, motion=False):
    # The worker also sets completed=True on declined. Never infer dispatch
    # from this bit or turn a lost RPC into a second physical action.
    sample = robo.observe()
    if not isinstance(reply, dict) or not isinstance(sample, dict):
        return outcome("locked", phase, "unconfirmed_state")
    detail = reply.get("outcome", {})
    observed = reply.get("observation", {})
    for row in (reply, observed, sample):
        signal = stop_signal(row) or stop_signal(row.get("outcome", {}))
        if signal:
            return outcome("locked", phase, signal)
    state = sample["robot"]["control_phase"]
    changed = reply.get("physical_state_changed")
    status = reply.get("status")
    declined = status == "declined"
    previous = "free" if phase == "grip" else expected
    robot = observed.get("robot", {})
    if not isinstance(robot, dict) or robot.get("control_phase", state) != state:
        return outcome("locked", phase, "phase_mismatch")
    # r08 advances physics while exposing, previewing. A cached
    # preview can be instantaneous. Neither case changes the action epoch.
    advanced = reply.get("physics_advanced")
    if not isinstance(advanced, bool) or (not declined and phase != "preview" and not advanced):
        return outcome("locked", phase, "unconfirmed_clock")
    dispatch = "complete" if motion and not declined else "none"
    execution = (None, "completed") if motion else (None, "not_applicable", "completed")
    if declined:
        execution = (None, "not_started", "not_applicable")
    for record in (reply, detail):
        tracking = record.get("tracking") or {}
        if (record.get("dispatch", dispatch) != dispatch
                or record.get("physical_state_changed", changed) is not changed
                or record.get("physics_advanced", advanced) is not advanced
                or record.get("execution_status") not in execution
                or record.get("obstruction") or not isinstance(tracking, dict) or tracking.get("stalled")):
            return outcome("locked", phase, "conflicting_receipt")
    if declined:
        if (reply.get("declined") is not True or reply.get("completed") is not True
                or changed is not False or state != previous or not reply.get("reason")
                or reply.get("recoverable") is False or detail.get("recoverable") is False
                or reply.get("plan_id") or reply.get("assessment") or reply.get("action_completed")
                or any(row.get("code") in ("execution_returned", "completed", "verified")
                       for row in (reply, detail))):
            return outcome("locked", phase, "ambiguous_decline")
        return outcome("blocked", phase, reply.get("reason") or "declined")
    if (status != "completed" or reply.get("completed") is not True
            or reply.get("declined") or detail.get("code") == "declined" or state != expected
            or changed is not motion):
        return outcome("locked", phase, reply.get("error") or status or "unknown")
    return None


def scalar(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def pair(values):
    return (isinstance(values, list) and len(values) == 2
            and all(scalar(x) for x in values))


def grasp_supported(robot):
    # Encoder resistance is a readiness signal. Only the independent judge
    # has the continuous bilateral contact record.
    hands = robot["hands"]
    for key in ("left", "right"):
        hand = hands[key]
        cmd, enc = hand["command_rad"], hand["encoder_rad"]
        if len(cmd) != 6 or len(enc) != 6:
            return False
        # Require simultaneous opposition of the thumb group and another digit.
        diff = [cmd[i] - enc[i] for i in range(6)]
        if not all(scalar(x) for x in diff) or min(max(diff[:2]), max(diff[2:])) < .01:
            return False
    span = math.sqrt(sum((hands["left"]["fk"][j][3] - hands["right"]["fk"][j][3]) ** 2
                         for j in range(3)))
    return .18 < span < .80


def standing(robot):
    rates, base = robot.get("dq_rad_s"), robot.get("base_T")
    return (robot.get("kinematic_ready") is True and isinstance(rates, list)
            and len(rates) == 29 and all(scalar(x) and abs(x) <= .20 for x in rates)
            and isinstance(base, list) and len(base) == 4 and isinstance(base[2], list)
            and len(base[2]) == 4 and scalar(base[2][2])
            and base[2][2] > math.cos(math.radians(20.)))


def validate_view(view, frames):
    key = view.get("frame_id")
    if (not key or key in frames or view.get("status") != "captured" or view.get("stale") is not False):
        return "fresh_frame_required"
    if view.get("registered") is not True:
        return view.get("reason") or "backrest_not_registered"
    if view.get("source") != "sam3_wapr_rgbd" or view.get("calibration") != "current":
        return "current_alignment_required"
    if view.get("calibration_qualified") is not False:
        return "unexpected_simulation_calibration"
    regs = view.get("registration_frames") or {}
    for name in ("chair", "left", "right"):
        if not isinstance(regs, dict) or regs.get(name) != key:
            return name + "_registration_missing_or_stale"
    g = view.get("guidance") or {}
    axis = g.get("normal_robot_xy")
    if (g.get("source") != "registered_region" or not pair(axis) or abs(math.hypot(*axis) - 1.) > .01
            or not all(scalar(g.get(k)) for k in ("target_distance_m", "range_m", "side_m", "max_extension_m"))
            or min(g["target_distance_m"], g["range_m"], g["max_extension_m"]) <= 0):
        return "invalid_reach_geometry"
    return None


def aligned(g):
    # Keep c0006 reach and yaw tests. A desk / parking route isn't a grip prerequisite.
    axis = g["normal_robot_xy"]
    center_y = g["range_m"] * axis[1] + g["side_m"] * axis[0]
    return (abs(g["range_m"] - g["target_distance_m"]) <= .08
            and g["range_m"] < g["max_extension_m"] and abs(g["side_m"]) <= .050
            and abs(center_y) <= .082 and abs(math.atan2(axis[1], axis[0])) <= .15)


def forward(g):
    xy = g.get("xy_m")
    axis = g["normal_robot_xy"]
    yaw = math.atan2(axis[1], axis[0])
    if (not pair(xy) or xy[0] < .02 or not .05 <= math.hypot(*xy) <= .56 or abs(yaw) > .35):
        return None
    space = (g.get("observed_side_distance_m") or {}).get("left" if xy[1] > 0 else "right")
    if abs(xy[1]) > .01 and space is not None and (not scalar(space) or space < .35):
        return None
    # On short diagonals, reserve a little more space in front of the
    # chair and allow for incomplete lateral progress. Recheck the new frame.
    if .07<=xy[0]<=.18 and .08<=abs(xy[1])<=.18 and abs(yaw)<.10:
        return [xy[0],1.13*xy[1]],0.
    return xy, 0. if abs(yaw)<.10 else yaw


def reach(frame):
    preview = robo.call("preview_bimanual", observation_id=frame)
    failure = issue(preview, "preview", "free")
    if failure:
        return failure
    state = robo.observe()
    view = state["vision"]
    if (view.get("frame_id") != frame or validate_view(view, []) or preview.get("observation_id") != frame
            or preview.get("preview") is not True):
        return outcome("locked", "preview", "plan_not_bound_to_frame")
    a = preview.get("assessment") or {}
    ctx["preview_issues"] = a.get("issues", [])
    if a.get("feasible") is not True or a.get("issues") != []:
        return outcome("blocked", "preview", "preview_infeasible")
    if (not scalar(a.get("max_tilt_deg")) or not 0 <= a["max_tilt_deg"] < 20.):
        return outcome("blocked", "preview", "preview_tilt_unacceptable")
    if (not all(scalar(a.get(k)) and a[k] > 0 for k in ("com_margin_mm", "capture_margin_mm"))
            or not standing(state["robot"])):
        return outcome("blocked", "preview", "kinematic_stance_unconfirmed")
    plan = preview.get("plan_id")
    if not isinstance(plan, str) or not plan:
        return outcome("locked", "preview", "plan_missing")
    ctx["plan_id"] = plan
    result = robo.call("move_bimanual", plan_id=plan)
    failure = issue(result, "grip", "grip", True)
    if failure:
        return failure
    final = robo.observe()
    ctx["terminal"] = "grip"
    if not grasp_supported(final["robot"]):
        return outcome("blocked", "secure", "grasp_unconfirmed")
    if final["task"].get("id") != "chair_approach_grip" or final["task"].get("success") is not True:
        return outcome("blocked", "secure", "independent_grip_not_verified")
    return outcome("verified", "secure", "independent_grip_verified")


# Explicit empty-hand choices. The same worker may preflight up to three
# options on the original single exposure. Only OneCode selects one to run.
view_profiles = [
    [[.153,.213,-.091,-.76,1.8],[.232,.184,-.048,-.30,1.7]],
    [[.215,.210,-.044,-.21,2.8]],
    [[.193,.211,-.037,-.30,2.7]]
]


def enter_view(initial,frame):
    robot=initial['robot']
    if not standing(robot):
        return outcome('blocked','entry','kinematic_stance_unconfirmed')
    if (not frame or initial['vision'].get('stale') is not False or
            initial['vision'].get('source')!='sam3_wapr_rgbd'):
        return outcome('blocked','entry','fresh_initial_frame_required')
    ctx['view_attempts']=[]
    for profile in view_profiles:
        preview=robo.call('preview_bimanual',observation_id=frame,motion='view_ready',profile=profile)
        failure=issue(preview,'preview','free')
        if failure:
            return failure
        if (preview.get('motion')!='view_ready' or preview.get('observation_id')!=frame or
                preview.get('reference_version')!='fixed-stance-view/1' or preview.get('prefix_ticks')!=35 or
                preview.get('preview') is not True or not preview.get('reference_sha256')):
            return outcome('locked','view_preview','view_reference_mismatch')
        assessment=preview.get('assessment') or {}
        ctx['view_attempts'].append(dict(profile=profile,issues=assessment.get('issues')))
        if assessment.get('feasible') is not True or assessment.get('issues')!=[]:
            continue
        if (not preview.get('plan_id') or not standing(robo.observe()['robot']) or
                not 0<=assessment.get('max_tilt_deg',21)<20 or
                min(assessment.get('capture_margin_mm',0),assessment.get('com_margin_mm',0))<=0):
            return outcome('blocked','view_preview','invalid_view_plan')
        result=robo.call('move_bimanual',plan_id=preview['plan_id'])
        failure=issue(result,'view_ready','free',True)
        if failure:
            return failure
        state=robo.observe()
        if (result.get('motion')!='view_ready' or result.get('plan_id')!=preview['plan_id'] or
                result.get('reference_sha256')!=preview['reference_sha256'] or
                state['vision'].get('stale') is not True):
            return outcome('locked','view_ready','unconfirmed_reference')
        metrics=result.get('assessment') or {}
        ctx['view_ready']=metrics
        if (result.get('view_ready') is not True or metrics.get('passed') is not True or
                not standing(state['robot'])):
            return outcome('blocked','view_ready','view_stability_not_verified')
        return issue(robo.call('observe',mode='capture'),'capture','free')
    return outcome('blocked','view_preview','no_safe_profile')


def approach_grip():
    initial = robo.observe()
    signal = stop_signal(initial)
    if signal or stop_signal(initial.get("outcome", {})):
        return outcome("locked", "entry", signal or "initial_stop")
    if (initial["task"].get("id") != "chair_approach_grip" or initial["task"].get("success") is not False
            or initial["robot"].get("control_phase") != "free"):
        return outcome("blocked", "entry", "fresh_grip_task_required")
    first = ctx.get("initial_rgb", {})
    if first.get("status") != "captured" or first.get("frame_id") != initial["vision"].get("frame_id"):
        return outcome("blocked", "entry", "initial_frame_mismatch")
    failure=enter_view(initial,first.get('frame_id'))
    if failure:
        return failure
    frames = [first.get('frame_id')]
    ctx["approach_frames"] = frames
    for step in range(2):
        sample = robo.observe()
        view, robot = sample["vision"], sample["robot"]
        if not standing(robot):
            return outcome("blocked", "stance", "kinematic_stance_unconfirmed")
        reason = validate_view(view, frames)
        if reason:
            return outcome("blocked", "registration", reason)
        frames.append(view["frame_id"])
        guide = view["guidance"]
        if aligned(guide):
            return reach(view["frame_id"])
        if step:
            return outcome("blocked", "stance", "landing_outside_grasp_range")
        request = forward(guide)
        if not request:
            return outcome("blocked", "approach", "outside_single_forward_approach")
        palms=[.151,.222,-.018,-.315,1.72]
        entry='compact' if math.hypot(*request[0])<=.23 else 'raised'
        change = robo.call("change_stance", xy_m=request[0], yaw_rad=request[1],approach_palms=palms,entry=entry)
        failure = issue(change, "reposition", "free", True)
        if failure:
            return failure
        preparation=change.get('entry') or {}
        if entry=='compact' and (preparation.get('frame_id')!=view['frame_id'] or
                (preparation.get('preview') or {}).get('feasible') is not True or
                not preparation.get('reference_sha256') or not 0<=preparation.get('body_translation_m',1.)<=.03):
            return outcome('locked','reposition','entry_reference_unconfirmed')
        proof=change.get('transit_input') or {}
        if (proof.get('frame_id')!=view['frame_id'] or proof.get('waypoint')!=palms or
                proof.get('before')!=proof.get('after') or not proof.get('before') or
                proof.get('initial_same') is not True or proof.get('changed_slots')!=[3,4] or
                proof.get('motion_authorized') is not False):
            return outcome('locked','reposition','approach_reference_unconfirmed')
        moved, turn = change.get("actual_xy_m"), change.get("actual_yaw_rad")
        if not pair(moved) or not scalar(turn) or moved[0] < .02:
            return outcome("blocked", "reposition", "no_measured_forward_progress")
        after = robo.observe()
        if after["vision"].get("stale") is not True:
            return outcome("locked", "reposition", "old_frame_not_invalidated")
        if not standing(after["robot"]):
            return outcome("blocked", "reposition", "stance_unsettled")
        failure = issue(robo.call("observe", mode="capture"), "capture", "free")
        if failure:
            return failure
    return outcome("blocked", "stance", "no_viable_stance")


ctx["success"] = False
ctx["outcome"] = approach_grip()
ctx["success"] = ctx["outcome"]["status"] == "verified"
