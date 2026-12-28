# v2 Python cell. All perception and motion are explicit Toolkit operations.
group, source, path_method = ('B', 'D01', 'harness')
ctx["outcome"] = dict(status="blocked", phase="ready", reason="not_started")
ctx["frames"] = [ctx["initial_rgb"]["frame_id"]]
ctx["attempts"] = []
ctx["group"] = group
ctx["success"] = False
control = dict(pending=False, stopped=False)


def stop(reason):
    control["stopped"] = True
    ctx["outcome"]["reason"] = reason
    raise ValueError(reason)


def stage_name(name):
    ctx["outcome"].update(phase=name, reason="pending")


def call(name, **args):
    if control["pending"] or control["stopped"]:
        stop("unconfirmed_command")
    control["pending"] = True
    r = robo.call(name, **args)
    if r.get("status") not in ("completed","declined") or not r.get("completed"):
        stop(r.get("error") or "unconfirmed_reply")
    control["pending"] = False
    if r["status"] == "declined" and (name != "preview_bimanual" or r.get("physical_state_changed")):
        stop(r.get("reason") or "tool_declined")
    return r


def robot():
    return robo.observe()["robot"]


def palm():
    return np.asarray(robot()["hands"]["right"]["fk"])


def opposition():
    h = robot()["hands"]["right"]
    v = np.asarray(h["command_rad"]) - np.asarray(h["encoder_rad"])
    if v.shape != (6,) or not np.isfinite(v).all():
        stop("missing_readback")
    return bool(np.max(v[:2]) > .012 and np.max(v[2:]) > .012)


def settle():
    last = 100.
    for j in range(5):
        q = robot()
        speed = np.asarray(q["dq_rad_s"])
        if speed.shape != (29,) or not np.isfinite(speed).all() or q["base_T"][2][2] <= .939692621:
            stop("unverified_stance")
        peak = float(np.max(np.abs(speed)))
        if peak <= .20:
            return
        if j == 4 or peak > 2. * last or (j >= 2 and (peak > .32 or peak >= last)):
            stop("stance_not_settled")
        last = peak
        call("hold", seconds=.30)


def preview(rows):
    r = call("preview_bimanual", segments=rows, clearance_mode="direct")
    a = r.get("assessment") or {}
    e = a.get("environment") or {}
    v = e.get("visibility") or {}
    ticket = r.get("approval") or {}
    ok = (r["status"] == "completed" and a.get("feasible") is True and not a.get("issues")
          and e.get("checked") is True and not e.get("hits") and e.get("stale") is False
          and e.get("frame_id") == ctx["frames"][-1] and ticket.get("frame_id") == e.get("frame_id")
          and ticket.get("plan_digest") and v and (not v["required"] or
          (v.get("status") == "covered" and not v["gaps"])))
    ctx["attempts"].append(dict(phase=ctx["outcome"]["phase"], approved=bool(ok),
           issues=a.get("issues",[]), reason=r.get("reason"), frame_id=ctx["frames"][-1],
           plan_digest=ticket.get("plan_digest")))
    return ticket if ok else None


def execute(rows, approval):
    r = call("move_bimanual", segments=rows)
    ticket = r.get("approval") or {}
    view = (r.get("assessment") or {}).get("view_ready")
    if view:
        ctx["view_ready"] = view
        # Chair view alignment remains a separate result. After a fully
        # submitted, settled empty gesture, only a new image can establish
        # a paper-cup start. Never consume a pose as a contact permit.
        if not view["passed"]:
            ctx["view_requires_registration"] = True
            if (view["values"]["palm_end_mm"] > 50. or view["values"]["palm_end_deg"] > 15.):
                stop("unconfirmed_empty_view")
    if (not r.get("physical_state_changed") or ticket.get("matched") is not True
            or ticket.get("plan_digest") != approval["plan_digest"]
            or r.get("execution_status") != "completed" or r.get("obstruction")
            or r.get("tracking",{}).get("stalled")):
        stop("execution_not_completed")


def capture():
    r = call("observe", mode="capture")
    v = r["observation"]["vision"]
    f = r["observation_id"]
    if f in ctx["frames"] or v.get("stale") or v.get("frame_id") != f:
        stop("invalid_exposure")
    ctx["frames"].append(f)
    c = v["registered"].get("cup")
    if not c or c["cad"] != "cup" or c["pose_source"] != "current" or c["observation_id"] != f:
        stop("cup_not_registered")
    if c["calibration"] != "current" or r.get("hand_frames",{}).get("right") != f:
        stop("right_hand_not_registered")
    return c, np.asarray(c["world_T_object"])


def ready():
    base = np.asarray(robot()["base_T"])
    start = palm()
    for x, width, z, rise, duration in [[0.135, 0.282, 0.05, -0.45, 2.18], [0.12, 0.272, 0.081, -0.45, 2.0], [0.125, 0.295, 0.071, -0.62, 2.0], [0.14, 0.252, 0.069, -0.55, 2.0]]:
        rows = []
        for front, spread, height, slope, seconds in [(x,width,z,rise,duration),(.216,.218,.137,.05,2.)]:
            row = dict(label="prepare", seconds=seconds,settle_s=.12)
            for name,sign in [("right",-1.)]:
                n = -sign * base[:3,1]
                f = base[:3,0] + slope * np.array([0.,0.,1.])
                f = f - (f @ n)*n
                f = f / np.linalg.norm(f)
                y = np.array([f[1]*n[2]-f[2]*n[1],f[2]*n[0]-f[0]*n[2],f[0]*n[1]-f[1]*n[0]])
                R = np.array([n,y,f]).T
                w = .5*math.sqrt(1.+float(R[0,0]+R[1,1]+R[2,2]))
                q = [float(R[2,1]-R[1,2])/(4*w),float(R[0,2]-R[2,0])/(4*w),
                     float(R[1,0]-R[0,1])/(4*w),w]
                goal = base[:3,3]+base[:3,:3]@[front,sign*spread,height]
                row[name] = dict(xyz=goal.tolist(),xyzw=q)
                if not rows:
                    row[name]["use_measured"] = True
            rows.append(row)
        ticket = preview(rows)
        if ticket:
            execute(rows,ticket)
            settle()
            if (palm()[2,3]-start[2,3] < .12 or
                     np.max(np.abs(np.asarray(robot()["hands"]["right"]["encoder_rad"])))>.085):
                stop("insufficient_arm_lift")
            return
    stop("no_clear_visible_posture")


def run():
    ready()
    stage_name("register")
    before,T0 = capture()
    ctx["before"] = before
    stage_name("support")
    b = dict(object_id="cup", observation_id=before["observation_id"])
    support = call("register_support_surface", **b)
    if not support.get("found"):
        stop("missing_current_support")
    stage_name("generate")
    offer = call("generate_grasps", side="right", source=source, path=path_method,
                 yaw_delta_deg=0.0, **b)
    ctx["selected"] = offer.get("selected")
    ctx["geometry"] = offer.get("grasp_geometry_digest")
    if not ctx["selected"] or not offer.get("routes"):
        stop(offer.get("issue") or "no_candidate_route")
    stage_name("grasp_preview")
    approved = None
    for route in offer["routes"][:1]:
        approved = preview(route)
        if approved:
            break
    if not approved:
        stop("complete_path_rejected")
    stage_name("close")
    execute(route, approved)
    settle()
    stage_name("prelift")
    after,T1 = capture()
    ctx["closed"] = after
    p1 = palm()
    if (after["instance_id"] != before["instance_id"] or
            np.linalg.norm(T1[:3,3]-T0[:3,3]) > .025 or
            np.linalg.norm(T1[:3,3]-p1[:3,3]) >= .20 or not opposition()):
        stop("prelift_contact_unconfirmed")
    stage_name("lift")
    target = (T1[:3,3] + np.array([0.,0.,.093])).tolist()
    move = call("rigid_hand_path", object_id="cup", observation_id=after["observation_id"],
              hands=["right"], use_measured=True,
              via=[dict(seconds=1.38,level=True,origin_world_m=target)])
    rows = move["segments"]
    check = preview(rows)
    if not check:
        stop("lift_rejected")
    execute(rows, check)
    stage_name("hold")
    ref = palm()
    passes = [opposition()]
    for j in range(4):
        call("hold", seconds=.52)
        actual = palm()
        rot = actual[:3,:3] @ ref[:3,:3].T
        passes.append(bool(opposition() and np.linalg.norm(actual[:3,3]-ref[:3,3]) <= .020
                         and .5*(rot[0,0]+rot[1,1]+rot[2,2]-1.) >= math.cos(math.radians(10.))))
    final,T2 = capture()
    ctx["held"] = final
    displacement = T2[:3,3] - T1[:3,3]
    residual = float(np.linalg.norm(displacement-(palm()[:3,3]-p1[:3,3])))
    bounds = np.asarray(before["profile"]["bounds"])
    radius = .5*min(bounds[1,0]-bounds[0,0],bounds[1,1]-bounds[0,1])
    ctx["hold_samples"] = passes
    ctx["rise_m"] = float(displacement[2])
    ctx["co_motion_m"] = residual
    if (not all(passes) or not opposition() or final["instance_id"] != before["instance_id"]
            or displacement[2] <= .052 or T2[2,2] <= math.cos(math.radians(50.))
            or np.linalg.norm(T2[:3,3]-palm()[:3,3]) >= .20 or residual > radius):
        stop("hold_not_confirmed")
    ctx["outcome"].update(status="observed",reason="independent_assessment_pending")


try:
    run()
except (ValueError, KeyError, IndexError, TypeError, ArithmeticError, RuntimeError) as error:
    if control["pending"]:
        ctx["outcome"].update(status="locked",reason="unconfirmed_tool")
    if not control["stopped"]:
        ctx["outcome"]["detail"] = str(error)[:180]
