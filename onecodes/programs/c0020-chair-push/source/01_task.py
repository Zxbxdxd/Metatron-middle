"""OneCode v2, measured pre-push alignment. The archived c0006/c0008 source stays sealed."""
approach_palms = [.151,.222,-.018,-.315,1.72]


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
    previous = {"grip": "free", "push": "grip", "release": "push"}.get(phase, expected)
    robot = observed.get("robot", {})
    if not isinstance(robot, dict) or robot.get("control_phase", state) != state:
        return outcome("locked", phase, "phase_mismatch")
    # r08 advances physics while exposing, previewing and holding. A cached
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


def settle_stance():
    # No contact-load input or force estimate. Holds never license new exposures.
    for attempt in range(3):
        robot = robo.observe()["robot"]
        rates = robot.get("dq_rad_s")
        if (not isinstance(rates, list) or len(rates) != 29 or
                not all(scalar(x) for x in rates) or
                not robot["base_T"][2][2] > math.cos(math.radians(20.))):
            return outcome("blocked", "reposition", "unverified_stance")
        if max(abs(x) for x in rates) <= .20:
            return None
        if attempt < 2:
            failure = issue(robo.call("hold", seconds=.30), "settle", "free")
            if failure:
                return failure
    return outcome("blocked", "reposition", "stance_unsettled")


def aligned(view):
    guide = view.get("guidance") or {}
    axis = guide.get("normal_robot_xy")
    edge = view.get("edge_projection_m")
    if (view.get("registered") is not True or guide.get("source") != "registered_region"
            or not pair(axis) or not pair(edge) or abs(math.hypot(*axis) - 1.) > .01):
        return False
    # Use arm length and the live loaded standoff from this exposure.
    if not all(scalar(guide.get(k)) for k in ("target_distance_m", "range_m", "side_m", "max_extension_m")):
        return False
    target = guide["target_distance_m"]
    # A grasp near one edge of the reach envelope can close on only one
    # side. Screen lateral offset in both the chair and current base frames.
    center_y = guide["range_m"] * axis[1] + guide["side_m"] * axis[0]
    axis_yaw = math.atan2(axis[1], axis[0])
    departure = axis_yaw + math.atan2(edge[1], max(2.045, edge[0] + .155))
    side = "left" if departure > 0. else "right"
    space = (guide.get("observed_side_distance_m") or {}).get(side)
    # Prefer an in-place grasp to another lateral step in a blind aisle.
    # Unknown side clearance is never positive evidence for extra sway.
    if space is not None and (not scalar(space) or space < .35):
        return False
    # An oblique chair can be centered on both wrists. Preview it before
    # moving again if travel is also centered and there is extension room.
    centered_oblique=(abs(center_y)<=.04 and abs(axis_yaw)<=math.radians(10.)
                     and abs(departure)<=.13 and guide["max_extension_m"]-guide["range_m"]>=.04)
    return (0 < target and abs(guide["range_m"] - target) <= .08
            and guide["range_m"] < guide["max_extension_m"]
            and abs(guide["side_m"]) <= .050 and abs(center_y) <= .082
            and (abs(axis_yaw)<=.10 or centered_oblique) and abs(departure) <= .16)


def adjustment(view, rejected, turn_error=None):
    guide = view.get("guidance") or {}
    yaw = guide.get("yaw_rad", view.get("bearing_rad"))
    if not scalar(yaw):
        return None
    xy = guide.get("xy_m", [0., 0.])
    if not pair(xy):
        return None
    dx, dy = xy
    bearing = view.get("bearing_rad")
    if (guide.get("source") == "partial_depth_navigation_only" and scalar(bearing)
            and all(scalar(guide.get(k)) for k in ("target_distance_m", "range_m", "side_m"))
            and guide["range_m"] > .1):
        # Keep a little room to raise the wrists. Remove the portion of
        # the pixel bearing already accounted for by the lateral step.
        advance = max(0., min(.045, guide["target_distance_m"] - .445))
        dx += advance * math.cos(yaw)
        dy += advance * math.sin(yaw)
        yaw = .55 * yaw + .45 * (bearing - math.atan2(guide["side_m"], guide["range_m"]))
        if view.get('reason')=='no_housing_alignment' and guide['range_m']<.75:
            # A down-hanging hand is normally out of the lens. Use a partial
            # lateral bearing for navigation only, with room to re-register.
            dy*=.72
            reach=guide.get('reach_scale_m')
            if scalar(reach) and .35<reach<.48 and guide['range_m']>reach+.10:
                dx=max(dx,min(.145,guide['range_m']-reach-.026))
            dx=max(-.105,min(.145,dx))
            # A bearing mixed with lateral error does not supply a
            # reliable backrest normal. Measure that after the translation.
            yaw=0. if abs(yaw)<.12 else max(-.14,min(.14,yaw))
        if abs(guide['side_m'])>.65 or guide['range_m']>1.7:
            return None
        if view.get("reason")=="top not visible" or guide['range_m']>.80:
            # A bearing can see the rear of a seat beyond a hidden chair
            # back. Keep a second approach in reserve.
            distance=math.hypot(dx,dy)
            if distance>.345:
                dx,dy=.345*dx/distance,.345*dy/distance
            elif (scalar(turn_error) and abs(turn_error)>.13 and dx>0.
                    and abs(guide["side_m"])<.04 and abs(yaw)<.11):
                return [0.,0.],max(-.34,min(.34,turn_error))
    elif guide.get("source") == "registered_region" and pair(guide.get("normal_robot_xy")):
        axis = guide["normal_robot_xy"]
        yaw = math.atan2(axis[1], axis[0])
        edge = view.get("edge_projection_m")
        if pair(edge) and abs(yaw + math.atan2(edge[1], max(2.045,edge[0]+.155))) > .16:
            yaw += .5 * math.atan2(edge[1],max(2.045,edge[0]+.155))
            dx, dy = -.095, 0.
    # A rejected reach may need a different elbow/torso posture. Prefer a
    # real standoff change over a marginal step to obtain another exposure.
    if math.hypot(dx, dy) < .05 and abs(yaw) < .09:
        if rejected and guide.get("source") == "registered_region":
            distance = guide["range_m"]
            shift = -.065 if distance < guide["target_distance_m"] else .055
            dx, dy = [shift * v for v in guide["normal_robot_xy"]]
        elif view.get("registered") is not True or not pair(view.get("edge_projection_m")):
            dx, dy = -.12, 0.  # widen field of view
        elif guide.get("source") == "registered_region" and not aligned(view):
            dx -= .075 * math.cos(yaw)
            dy -= .075 * math.sin(yaw)
        else:
            return None
    clearance = guide.get("observed_side_distance_m") or {}
    side = clearance.get("left" if dy > 0 else "right")
    if side is not None and side < .35 and abs(dy) > .01:
        return None
    if math.hypot(dx, dy) > .85:
        return None
    return [dx, dy], max(-1.35, min(1.35, yaw))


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


def transport(view, plan):
    gap, offset = view["edge_projection_m"]
    if gap <= 0 or abs(offset) > .40:
        return outcome("blocked", "route", "desk_outside_corridor")
    pose = view.get("registered_pose")
    if (not isinstance(pose, list) or len(pose) != 4
            or not all(isinstance(row, list) and len(row) == 4 and all(scalar(x) for x in row)
                       for row in pose)
            or math.hypot(pose[0][2], pose[1][2]) < .9):
        return outcome("blocked", "route", "invalid_chair_axis")
    # The chair can lag the palm line and relax after release. Carry the
    # parking allowance through the walk instead of reaching after a stop.
    # Leave space for rolling after the fingers open. The engineering
    # tolerance never reduces the commanded two-metre minimum.
    distance = max(2.045, gap + .155)
    if math.hypot(distance, offset) > 2.75:
        return outcome("blocked", "route", "route_outside_single_push")
    reply = robo.call("move_bimanual", plan_id=plan)
    failure = issue(reply, "grip", "grip", True)
    if failure:
        return failure
    robot = robo.observe()["robot"]
    if not grasp_supported(robot):
        return outcome("blocked", "grip", "grasp_unconfirmed")
    # The registered chair axis is world-aligned. Rotate the planned
    # displacement into the robot frame at the instant of the push.
    base = robot["base_T"]
    theta = math.atan2(pose[1][2], pose[0][2]) - math.atan2(base[1][0], base[0][0])
    c, s = math.cos(theta), math.sin(theta)
    # Small desk-line corrections tend to decay over the loaded walk.
    # Bound the extra lateral reference by the observed offset and keep
    # the original forward allowance and absolute heading envelope.
    lateral=offset
    if ctx.get('approach_palms') and abs(offset)<=.12:
        lateral+=max(-.024,min(.024,.27*offset))
    xy = [distance*c - lateral*s, distance*s + lateral*c]
    if c < .90 or not pair(xy) or abs(math.atan2(xy[1], xy[0])) > .19:
        return outcome("blocked", "push", "heading_changed")
    ctx["push_xy_m"] = xy
    # The displacement already contains the full lateral correction. Avoid
    # imposing the full travel bearing a second time on the loaded wrists.
    yaw = .45 * math.atan2(lateral, distance)
    ctx["push_yaw_rad"] = yaw
    if abs(offset)>.12 and len(ctx.get('approach_frames',[]))<=8:
        # Reserve one complete measured stop for a large lateral correction.
        # No body estimate or palm mileage is used to certify parking.
        fraction=.49
        first=robo.call("push_bimanual",xy_m=[fraction*x for x in xy],yaw_rad=fraction*yaw)
        failure=issue(first,'first_push','push',True)
        if failure:
            return failure
        moved=first.get('palm_mean_xy_m')
        if (not pair(moved) or first.get('estimated_weak')!=[False,False]
                or not grasp_supported(robo.observe()['robot'])):
            return outcome('blocked','first_push','grip_changed')
        progress=c*moved[0]+s*moved[1]
        if not .58<progress<1.38:
            return outcome('blocked','first_push','unverified_progress')
        captured=robo.call('observe',mode='capture')
        failure=issue(captured,'intermediate','push')
        if failure:
            return failure
        current=robo.observe()
        middle=current['vision']
        if (not middle.get('frame_id') or middle['frame_id']==view.get('frame_id')
                or middle.get('stale') is not False or middle.get('status')!='captured'
                or not grasp_supported(current['robot'])):
            return outcome('blocked','intermediate','unconfirmed_load')
        relative=middle.get('edge_projection_m')
        axis=(middle.get('guidance') or {}).get('normal_robot_xy')
        if (middle.get('registered') is not True or not pair(relative) or not pair(axis)
                or abs(math.hypot(*axis)-1.)>.01 or abs((gap-relative[0])-progress)>.15):
            return outcome('blocked','intermediate','unbound_second_push')
        reach=distance-(gap-relative[0])
        correction=max(-.13,min(.13,relative[1]))
        if not .55<reach<1.46 or abs(relative[1])>.29 or axis[0]<.95:
            return outcome('blocked','intermediate','route_changed')
        xy=[reach*axis[0]-correction*axis[1],reach*axis[1]+correction*axis[0]]
        if abs(math.atan2(xy[1],xy[0]))>.19:
            return outcome('blocked','intermediate','direction_changed')
        yaw=.45*math.atan2(correction,reach)
        ctx['second_push']=dict(frame_id=middle['frame_id'],progress_m=gap-relative[0],
                                measured_wrist_m=progress,xy_m=xy,yaw_rad=yaw)
        c,s=axis
    push = robo.call("push_bimanual", xy_m=xy, yaw_rad=yaw)
    failure = issue(push, "push", "push", True)
    if failure:
        return failure
    palms = push.get("palm_mean_xy_m")
    if not pair(palms) or c*palms[0] + s*palms[1] <= 0:
        return outcome("blocked", "push", "progress_unconfirmed")
    # Do not enter the camera wait, micromotion or release with a lost grasp.
    # Keep the original control endpoint. Do not issue a recovery command.
    if push.get("estimated_weak")==[True,True] and not grasp_supported(robo.observe()["robot"]):
        return outcome("blocked","push","lost_bilateral_resistance")
    # One changed-state view. Use desk-relative geometry, never palm travel
    # as proof the chair moved. No pulling back on a loaded contact.
    check = robo.call("observe", mode="capture")
    failure = issue(check, "arrival", "push")
    if failure:
        return failure
    end = robo.observe()["vision"]
    if (end.get("status") != "captured" or end.get("stale") is not False
            or not end.get("frame_id") or end["frame_id"] == view["frame_id"]):
        return outcome("blocked", "arrival", "no_fresh_arrival_frame")
    edge = end.get("edge_projection_m")
    normal = (end.get("guidance") or {}).get("normal_robot_xy")
    if (end.get("registered") is True and pair(edge) and pair(normal)
            and abs(math.hypot(*normal) - 1.) < .01 and normal[0] > .90
            and push.get("estimated_weak") == [False, False]
            and grasp_supported(robo.observe()["robot"])):
        progress = gap - edge[0]
        ctx["estimated_chair_advance_m"] = progress
        extra = min(2.025 - progress, .13 + edge[0])
        if .005 <= extra <= .08:
            fine = robo.call("fine_translation", xy_m=[x * extra for x in normal])
            failure = issue(fine, "align", "push", True)
            if failure:
                return failure
    release = robo.call("release_bimanual", withdraw_m=.155, raise_m=.115)
    failure = issue(release, "release", "released", True)
    if failure:
        return failure
    if release.get("released") is not True:
        return outcome("locked", "release", "release_unconfirmed")
    # Verify the independent parking result only after an actual dwell.
    rest = robo.call("hold", seconds=3.6)
    failure = issue(rest, "hold", "released")
    if failure:
        return failure
    if robo.observe()["task"].get("success") is True:
        return outcome("verified", "park", "independent_task_success")
    return outcome("blocked", "park", "parking_not_accepted")


def park():
    initial = robo.observe()
    signal = stop_signal(initial)
    if signal or stop_signal(initial.get("outcome", {})):
        return outcome("locked", "entry", signal or "initial_stop")
    if initial["task"].get("id") != "chair_push" or initial["robot"]["control_phase"] != "free":
        return outcome("blocked", "entry", "fresh_chair_push_required")
    first = ctx.get("initial_rgb", initial["vision"])
    if (first.get("status") != "captured" or first.get("stale") is not False
            or first.get("frame_id") != initial["vision"].get("frame_id")):
        return outcome("blocked", "entry", "initial_frame_mismatch")
    frames = []
    turn_error=None
    ctx["approach_frames"] = frames
    # Up to 8 stance changes, leaving the tenth exposure for arrival.
    for step in range(9):
        view = robo.observe()["vision"]
        frame = view.get("frame_id")
        if (view.get("status") != "captured" or view.get("stale") is not False
                or not frame or frame in frames):
            return outcome("blocked", "approach", "fresh_frame_required")
        frames.append(frame)
        rejected = False
        if aligned(view):
            preview = robo.call("preview_bimanual", observation_id=frame)
            failure = issue(preview, "preview", "free")
            if failure and failure["status"] == "locked":
                return failure
            if not failure:
                current = robo.observe()["vision"]
                if (current.get("frame_id") != frame or current.get("stale") is not False
                        or preview.get("observation_id") != frame or preview.get("preview") is not True):
                    return outcome("locked", "preview", "plan_not_bound_to_frame")
                assessment = preview.get("assessment") or {}
                tilt, support = assessment.get("max_tilt_deg"), assessment.get("capture_margin_mm")
                if (preview.get("plan_id") and assessment.get("feasible") is True
                        and assessment.get("issues") == [] and scalar(assessment.get("com_margin_mm"))
                        and assessment["com_margin_mm"] > 0.
                        and scalar(tilt) and 0 <= tilt < 20. and scalar(support) and support > 0):
                    return transport(view, preview["plan_id"])
            rejected = True
            ctx["last_preview"] = failure or preview.get("assessment")
        request = adjustment(view, rejected,turn_error)
        if step == 8 or not request:
            return outcome("blocked", "approach", "no_viable_stance")
        change = robo.call("change_stance", xy_m=request[0], yaw_rad=request[1])
        failure = issue(change, "reposition", "free", True)
        if failure:
            return failure
        if step==0 and view.get('calibration')=='unknown':
            stamp=change.get('transit_input') or {}
            if (stamp.get('frame_id')!=frame or stamp.get('waypoint')!=approach_palms or
                    stamp.get('before')!=stamp.get('after') or not stamp.get('before') or
                    stamp.get('initial_same') is not True or stamp.get('changed_slots')!=[3,4]):
                return outcome('locked','reposition','initial_reference_unconfirmed')
            ctx['approach_palms']=stamp
        moved, turn = change.get("actual_xy_m"), change.get("actual_yaw_rad")
        if (not pair(moved) or not scalar(turn)
                or (math.hypot(*moved) < .02 and abs(turn) < .04)):
            return outcome("blocked", "reposition", "no_measured_progress")
        turn_error=request[1]-turn
        failure = settle_stance()
        if failure:
            return failure
        capture = robo.call("observe", mode="capture")
        failure = issue(capture, "capture", "free")
        if failure:
            return failure


ctx["success"] = False
ctx["outcome"] = park()
ctx["success"] = ctx["outcome"]["status"] == "verified"
