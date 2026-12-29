"""Negative and boundary tests with explicit before/after service counters."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from threading import Barrier

from rsi_code.contracts import clone, digest
from .runner import fixture_session
from bridge3.contracts import CHAIR, OVEN, CONFIRMED, require
from bridge3.ports import Receipt

GRASP = dict(object_id="cup", observation_id="frame-0", grasp_type="power_wrap",
             side="right", object_region="body")
APPROACH = [dict(seconds=.9, right=dict(candidate="b74-cup", stage="pregrasp"))]
DIRECT = [dict(seconds=.8, left=dict(use_measured=True), right=dict(use_measured=True))]
PUSH = dict(xy_m=[.2, .0], yaw_rad=0.)
RELEASE = dict(withdraw_m=.12, raise_m=.09)


def counts(session):
    calls = session.port.requests
    return dict(services=len(calls), actuator_services=sum(c["skill"] in CONFIRMED for c in calls),
                mock_motion_entries=len(session.port.motion_entries),
                capture_requests=sum(c["skill"] == "observe" for c in calls))


def capture(session):
    session.call("observe", mode="capture")
    require(session.journal[-1]["kind"] == "captured", "capture fixture failed")


def prepared(c, mode="approach", *, case="nominal", rows=None):
    s = fixture_session(c, case)
    capture(s)
    if c.spec.name == CHAIR:
        p = s.call("preview_bimanual", observation_id=s.frame)
        args = dict(plan_id=p["plan_id"])
    else:
        if rows is None:
            rows = clone(APPROACH if mode == "approach" else DIRECT)
        if mode == "approach":
            s.call("generate_grasps", **GRASP)
        p = s.call("preview_bimanual", segments=rows, clearance_mode=mode)
        args = dict(segments=rows if mode == "direct" else p["clear_segments"])
    require(s.plan is not None, "bad fixture setup")
    return s, args


def inject(session, edit):
    original = session.port._respond

    def respond(request):
        raw = original(request)
        edit(raw)
        return raw
    session.port._respond = respond


def denial(label, s, tool, args, expected, *, extra=None):
    before = counts(s)
    s.call(tool, **args)
    event = s.journal[-1]
    after = counts(s)
    require(after == before and not event["called"] and event["dispatch"] == "none"
            and event["capture"] == "none" and event["kind"] in ("locked", "declined")
            and event["reason"] == expected, (label, event["kind"], event["reason"], expected))
    return dict(case=label, before=before, after=after, additional_actuator_services=0,
                last=event, prior=extra)


def binding_matrix(contracts):
    chair, oven = contracts[CHAIR], contracts[OVEN]
    rows = []
    for c in (chair, oven):
        name = c.spec.name
        for key in ("cross_session", "old_program", "old_epoch", "old_frame", "no_confirm",
                    "wrong_scope", "expired_confirmation", "approval_error", "lease", "pending",
                    "unsynced", "stale", "owner", "already_used", "concurrent"):
            s, args = prepared(c)
            expected = "request_current_preview"
            extra = None
            if key == "cross_session":
                other, _ = prepared(c)
                extra = dict(other_session=other.session)
                s.plan = other.plan
            elif key == "old_program":
                s.version = "changed"
            elif key == "old_epoch":
                s.epoch += 1
                expected = "fresh_frame_required"
            elif key == "old_frame":
                s.frame = "replaced"
                expected = "fresh_frame_required"
            elif key == "no_confirm":
                s.confirm = None
                expected = "confirmation_missing_or_expired"
            elif key == "wrong_scope":
                s.confirm = lambda scope: digest(dict(scope, tool="hold"))
                expected = "confirmation_missing_or_expired"
            elif key == "expired_confirmation":
                first = []
                s.confirm = lambda scope: first.append(digest(scope))
                rejected = denial(name + ".explicit_denial", s, "move_bimanual", args,
                                  "confirmation_missing_or_expired")
                rows.append(rejected)
                if name == CHAIR:
                    s.call("preview_bimanual", observation_id=s.frame)
                else:
                    s.call("preview_bimanual", segments=APPROACH, clearance_mode="approach")
                require(s.plan is not None, "replacement plan missing")
                s.confirm = lambda scope: first[0]
                expected = "confirmation_missing_or_expired"
            elif key == "approval_error":
                def unavailable(scope):
                    raise TimeoutError("no confirmation")
                s.confirm = unavailable
                expected = "confirmation_unavailable"
            elif key in ("lease", "pending", "unsynced", "stale", "owner"):
                attr, value, expected = {
                    "lease": ("lease", "expired", "ownership_conflict"),
                    "pending": ("pending", True, "pending_dispatch"),
                    "unsynced": ("synchronized", False, "clock_unsynchronized"),
                    "stale": ("fresh", False, "stale_feedback"),
                    "owner": ("exclusive", False, "ownership_conflict"),
                }[key]
                setattr(s.ready, attr, value)
            elif key == "already_used":
                s.call("move_bimanual", **args)
                require(s.journal[-1]["kind"] == "executed", "first submission missing")
                expected = "fresh_frame_required"
            elif key == "concurrent":
                rendezvous = Barrier(2, timeout=5)
                before = counts(s)

                def submit():
                    rendezvous.wait()
                    return s.call("move_bimanual", **args)

                with ThreadPoolExecutor(max_workers=2) as pool:
                    futures = [pool.submit(submit) for _ in range(2)]
                    answers = [future.result(timeout=10) for future in futures]
                after = counts(s)
                require(after["services"] == before["services"] + 1 and
                        after["actuator_services"] == before["actuator_services"] + 1 and
                        sorted(a["status"] for a in answers) == ["completed", "declined"] and
                        [r["called"] for r in s.journal[-2:]] == [True, False], "replay race")
                rows.append(dict(case=name + "." + key, before=before, after=after,
                                 additional_actuator_services=0, allowed_first=1,
                                 prior=s.journal[-2], last=s.journal[-1]))
                continue
            rows.append(denial(name + "." + key, s, "move_bimanual", args, expected, extra=extra))
            require(s.plan is None, "an attempted execution retained a plan")
        # Invalidate a previous approval even when the next preview was refused.
        s, args = prepared(c)
        s.call("preview_bimanual", extra=1)
        rows.append(denial(name + ".invalid_replacement", s, "move_bimanual", args,
                           "request_current_preview"))

    for label in ("wrong_side", "candidate", "duration", "order", "pose", "finger", "original",
                  "extra_plan_id", "replaced", "contact", "stale_approval"):
        s, args = prepared(oven)
        path = args["segments"]
        expected = "plan_mismatch"
        if label == "wrong_side":
            path[-1]["left"] = path[-1].pop("right")
        elif label == "candidate":
            path[-1]["right"]["candidate"] = "other"
        elif label == "duration":
            path[-1]["seconds"] += .001
        elif label == "order":
            path.reverse()
        elif label == "pose":
            path[0]["right"] = dict(xyzw=[0., 0., 1., 0.])
        elif label == "finger":
            path[0]["left"] = dict(joints_rad=[.01]*6)
        elif label == "original":
            args["segments"] = clone(APPROACH)
        elif label == "extra_plan_id":
            args["plan_id"] = "chair-id"
            expected = "invalid_arguments"
        elif label == "contact":
            path[0]["left"] = dict(contact_object_id="door", contact_observation_id="frame-0")
        elif label == "replaced":
            s.call("preview_bimanual", clearance_mode="direct", segments=DIRECT)
            require(s.plan is not None, "second preview missing")
        elif label == "stale_approval":
            s.call("hold", seconds=.1)
            expected = "request_current_preview"
        rows.append(denial(OVEN + "." + label, s, "move_bimanual", args, expected))
        require(s.plan is None, "failed execution was reusable")
    s, args = prepared(chair)
    rows.append(denial("chair.changed_plan_id", s, "move_bimanual", dict(plan_id="foreign"), "plan_mismatch"))
    rows.append(denial("chair.consumed_after_mismatch", s, "move_bimanual", args, "request_current_preview"))
    s, args = prepared(chair)
    s.call("move_bimanual", **args)
    rows.append(denial("chair.grip_stance", s, "change_stance", PUSH, "free_phase_required"))
    s.confirm = lambda scope: digest(s.journal[-2]["approval_scope"])
    rows.append(denial("chair.grip_cannot_approve_push", s, "push_bimanual", PUSH,
                       "confirmation_missing_or_expired"))
    return rows


def provenance_matrix(contracts):
    chair, oven = contracts[CHAIR], contracts[OVEN]
    cases = []
    s = fixture_session(oven)
    cases.append(denial("no_initial_frame", s, "hold", dict(seconds=.1), "initial_capture_required"))
    capture(s)
    offside = [dict(seconds=.7, left=APPROACH[0]["right"])]
    s.call("generate_grasps", **GRASP)
    cases.append(denial("candidate_wrong_hand", s, "preview_bimanual",
                        dict(segments=offside), "candidate_or_side_mismatch"))
    cases.append(denial("prior_observation_id", s, "generate_grasps", dict(GRASP, observation_id="past"),
                        "registration_mismatch"))
    cases.append(denial("invalid_object", s, "register_support_surface",
                        dict(object_id="unknown", observation_id="frame-0"), "registration_mismatch"))
    for label, edit in {
        "historical": lambda item: item.update(pose_source="historical"),
        "missing_instance": lambda item: item.update(instance_id=""),
        "wrong_frame": lambda item: item.update(frame_id="past"),
        "asynchronous_depth": lambda item: item.update(depth_time_s=1.99),
        "monocular": lambda item: item.update(source="sam3"),
        "old_calibration": lambda item: item.update(calibration="old")
    }.items():
        s = fixture_session(oven)
        inject(s, lambda reply: edit(reply["observation"]["vision"]["registered"]["cup"]))
        capture(s)
        cases.append(denial(label, s, "generate_grasps", GRASP, "registration_mismatch"))
    for flag in ("ambiguous", "invalidated"):
        s = fixture_session(oven, "ambiguous" if flag == "ambiguous" else "nominal")
        if flag == "invalidated":
            inject(s, lambda r: r["observation"]["vision"].update(invalidated={"door": "ambiguous"}))
        capture(s)
        contact = [dict(seconds=.3, left=dict(contact_object_id="door", contact_observation_id="frame-0"))]
        cases.append(denial(flag, s, "preview_bimanual", dict(segments=contact),
                            "ambiguous_handle" if flag == "ambiguous" else "registration_mismatch"))
    s = fixture_session(chair, "navigation")
    capture(s)
    cases.append(denial("navigation_only", s, "preview_bimanual", dict(observation_id=s.frame),
                        "current_chair_registration_required"))
    s = fixture_session(oven)
    capture(s)
    for n in (0, 15):
        cases.append(denial("segment_count_" + str(n), s, "preview_bimanual",
                            dict(segments=DIRECT*n), "invalid_arguments"))
    for label, args in (("held_missing", PUSH), ("held_duplicate", dict(PUSH, held=["left"]*2)),
                        ("missing_tool", dict(xy_m=[.01, 0]))):
        tool = "fine_translation" if label == "missing_tool" else "change_stance"
        cases.append(denial(label, s, tool, args, "unknown_tool" if label == "missing_tool"
                            else "invalid_arguments"))
    for mode in ("approach", "retract"):
        s = fixture_session(oven)
        capture(s)
        s.call("generate_grasps", **GRASP)
        inject(s, lambda reply: reply.pop("clear_segments"))
        rows = APPROACH if mode == "approach" else DIRECT
        s.call("preview_bimanual", segments=rows, clearance_mode=mode)
        require(s.plan is None and s.stopped and "missing_expanded_path" in s.stopped, "fallback to input")
        cases.append(denial(mode + "_missing_expansion", s, "move_bimanual", dict(segments=rows),
                            s.stopped, extra=s.journal[-1]))
    for label, edit in {
        "expanded_side": lambda r: r["clear_segments"][-1].update(left=r["clear_segments"][-1].pop("right")),
        "candidate_link": lambda r: r["registration_bindings"][-1]["right"].update(candidate="other"),
        "missing_contact": lambda r: (r["clear_segments"][-1].pop("right"), r["registration_bindings"][-1].clear()),
        "stale_environment": lambda r: r["assessment"]["environment"].update(stale=True)
    }.items():
        s = fixture_session(oven)
        capture(s)
        s.call("generate_grasps", **GRASP)
        inject(s, edit)
        s.call("preview_bimanual", segments=APPROACH, clearance_mode="approach")
        require(s.plan is None and s.stopped, "unbound expansion")
        cases.append(denial(label, s, "move_bimanual", dict(segments=APPROACH), s.stopped, extra=s.journal[-1]))
    for key in ("side", "replace", "found"):
        s = fixture_session(oven)
        capture(s)
        if key == "replace":
            s.call("generate_grasps", **GRASP)
        if key == "found":
            inject(s, lambda r: r.update(found=False))
        else:
            inject(s, lambda r: r["candidates"][0].update(
                {"side": "left"} if key == "side" else {"issues": ["changed"]}))
        s.call("generate_grasps", **GRASP)
        require(s.stopped and not s.route.candidates, "candidate injection")
        cases.append(denial("candidate_" + key, s, "preview_bimanual", dict(segments=APPROACH),
                            s.stopped, extra=s.journal[-1]))
    return cases


def decline(cache, reason="operator_declined", **extra):
    return dict(status="declined", completed=True, declined=True, physical_state_changed=False,
                physics_advanced=False, observation=cache, reason=reason, **extra)


def fault_matrix(contracts):
    rows = []
    for name, c in contracts.items():
        for fault in ("timeout", "disconnect", "missing", "ambiguous", "unknown", "protection",
                      "emergency", "contradictory", "stale_clock", "missing_feedback", "ownership_lost",
                      "clock_lost", "nested_stop", "nested_changed", "negative_tracking", "unrecoverable",
                      "no_state", "operator_decline", "confirm_lost"):
            s, args = prepared(c)
            before = counts(s)
            base = s.port._respond
            cache = s.observe()

            def submit(request):
                if fault == "timeout":
                    raise TimeoutError("simulation_ack_timeout")
                if fault == "disconnect":
                    raise ConnectionError("transport_lost")
                if fault == "missing":
                    return None
                if fault == "unknown":
                    return dict(status="timeout", completed=False, outcome=dict(dispatch="unknown"))
                if fault == "ambiguous":
                    return decline(cache, outcome=dict(dispatch="partial"))
                if fault == "protection":
                    return dict(status="attitude_protection", completed=False, error="predicted_angle_protection")
                if fault == "emergency":
                    return dict(status="control_stop", completed=False, outcome=dict(code="emergency_stop"))
                if fault == "operator_decline":
                    return decline(cache, outcome=dict(dispatch="none"))
                if fault == "unrecoverable":
                    return decline(cache, outcome=dict(recoverable=False))
                r = base(request)
                if fault == "contradictory":
                    r["physical_state_changed"] = False
                elif fault == "stale_clock":
                    r["observation"]["time_s"] = cache["time_s"] - 1
                elif fault == "missing_feedback":
                    r["observation"]["robot"]["hands"]["left"].pop("encoder_rad")
                elif fault == "ownership_lost":
                    s.ready.exclusive = False
                elif fault == "clock_lost":
                    s.ready.synchronized = False
                elif fault == "nested_stop":
                    r["observation"]["outcome"] = dict(stop_run=True)
                elif fault == "nested_changed":
                    r["outcome"] = dict(physical_state_changed=False)
                elif fault == "negative_tracking":
                    r["tracking"] = dict(stalled=True)
                elif fault == "no_state":
                    r.pop("physical_state_changed")
                return r

            if fault == "confirm_lost":
                def confirm(scope):
                    s.ready.exclusive = False
                    return digest(scope)
                s.confirm = confirm
            s.port._respond = submit
            result = s.call("move_bimanual", **args)
            after = counts(s)
            event = s.journal[-1]
            require(after["actuator_services"] - before["actuator_services"] ==
                    int(fault != "confirm_lost") and s.plan is None, "dispatch count")
            if fault == "operator_decline":
                require(s.stopped == "dispatch_unverified" and event["dispatch"] == "unverified"
                        and event["kind"] == "declined", "unproven refusal admitted")
                denial("retry", s, "move_bimanual", args, "dispatch_unverified")
            else:
                require(s.stopped and event["kind"] in ("unknown", "protection", "locked"),
                        ("no latch", fault))
                if fault != "confirm_lost":
                    require(result.get("physical_state_unknown") is True, "unmarked lost response")
                if fault in ("timeout", "disconnect", "missing", "unknown", "protection", "emergency"):
                    require("physical_state_changed" not in result, "invented physical state")
                s.ready.exclusive = s.ready.synchronized = True
                for tool, params in (("move_bimanual", args), ("observe", dict(mode="capture")),
                                     ("hold", dict(seconds=.1)), ("change_stance", PUSH)):
                    denial("after_stop", s, tool, params, s.stopped)
            require(counts(s) == after, "post-stop service")
            rows.append(dict(case=name + "." + fault, before=before, after=after, final=counts(s),
                             fault=event, attempts_after=s.journal[event["sequence"]:]))
    return rows


def boundaries(contracts):
    """Control flow checks. No automatic motion, no automatic shutter."""
    from bridge3.session import RouteExposureGuard

    rows = []
    chair, oven = contracts[CHAIR], contracts[OVEN]
    for c in (chair, oven):
        name = c.spec.name
        s = fixture_session(c)
        capture(s)
        counts_at_capture = counts(s)
        obs = s.observe()
        obs["vision"]["frame_id"] = "mutable_copy"
        require(s.observe()["vision"]["frame_id"] == s.frame and counts(s) == counts_at_capture, "cache leak")
        s.call("hold", seconds=.1)
        rows.append(denial(name + ".hold_not_exposure", s, "observe", dict(mode="capture"),
                           "repeated_static_capture", extra=counts_at_capture))
        # Exercise the last available slot of every policy budget.
        for tool, limit in c.spec.budgets.items():
            s = fixture_session(c)
            if tool != "observe":
                capture(s)
            if tool == "push_bimanual":
                s, args = prepared(c)
                s.call("move_bimanual", **args)
            params = {"observe": dict(mode="capture"), "push_bimanual": PUSH,
                      "change_stance": (PUSH if c is chair else
                                       dict(xy_m=[0., 0.], yaw_rad=.3141592653589793, held=[])),
                      "preview_bimanual": dict(segments=DIRECT*14, clearance_mode="direct"),
                      "generate_grasps": GRASP}[tool]
            require(s.remaining[tool] == limit, "wrong cap at entry")
            s.remaining[tool] = 1
            s.call(tool, **params)
            require(s.remaining[tool] == 0 and s.journal[-1]["called"] and not s.stopped,
                    (tool, s.stopped))
            rows.append(denial(name + ".cap_" + tool, s, tool, params, "budget_" + tool,
                               extra=dict(configured_limit=limit, simulated_remaining=1,
                                          last_allowed=s.journal[-1])))
        for evidence in ("none", "unknown"):
            s = fixture_session(c)
            original = s.port._respond
            guard = RouteExposureGuard(s)
            first = s.observe()
            s.port._respond = lambda _request: Receipt.split(decline(first, "vision_refused"), capture=evidence)
            params = dict(mode="capture")
            target = guard.before("observe", params)
            out = s.call("observe", **params)
            guard.after("observe", out, target)
            require(counts(s)["capture_requests"] == 1 and not s.seen, "implicit recapture")
            prior = s.journal[-1]
            s.port._respond = original
            if evidence == "none":
                require(guard.captures == 0 and not guard.used, "unused reservation counted")
                target = guard.before("observe", params)
                out = s.call("observe", **params)
                guard.after("observe", out, target)
                require(guard.captures == len(s.seen) == 1 and counts(s)["capture_requests"] == 2,
                        "new explicit request failed")
                rows.append(dict(case=name + ".proven_no_shutter", prior=prior, last=s.journal[-1],
                                 attempts=2, exposures=1, remaining=s.remaining))
            else:
                require(guard.captures == 1 and guard.used, "unknown exposure reservation lost")
                rows.append(denial(name + ".unknown_shutter", s, "observe", params,
                                   "repeated_static_capture", extra=prior))
        s, args = prepared(c)
        # A changed robot state invalidates the old frame even if a bad port
        # incorrectly repeats stale=False for it.
        inject(s, lambda r: r["observation"]["vision"].update(stale=False))
        s.call("move_bimanual", **args)
        require(s.epoch == 1, "motion not recorded")
        params = dict(observation_id=s.frame) if name == CHAIR else dict(segments=DIRECT)
        rows.append(denial(name + ".missing_stale_marker", s, "preview_bimanual", params,
                           "fresh_frame_required"))
        s, args = prepared(c)
        s.call("move_bimanual", **args)
        last = s.frame

        def repeat(reply):
            reply["observation"]["vision"]["frame_id"] = last
            reply["observation_id"] = last
        inject(s, repeat)
        s.call("observe", mode="capture")
        require(s.stopped and "reused_frame" in s.stopped, "frame replay accepted")
        rows.append(denial(name + ".reused_capture", s, "observe", dict(mode="capture"), s.stopped,
                           extra=s.journal[-1]))

    # Every endpoint below is supplied by the original public fixture or an
    # explicit fault edit. A partial readback is not evidence of task success.
    for key in ("obstructed", "partial", "bad_prefix", "no_readback", "conflicting_tracking"):
        path = DIRECT*3
        s, args = prepared(oven, "direct", case="stalled", rows=path)

        def partial(r):
            if key == "obstructed":
                return
            r["obstruction"] = dict(segment=2, tick=7, reason="reference_limit", side="right")
            r["completed_segments"] = 2 if key == "bad_prefix" else 1
            r["hand_readbacks"] = [] if key == "no_readback" else r["hand_readbacks"][:2]
            if key == "conflicting_tracking":
                r["tracking"]["stalled"] = False

        inject(s, partial)
        s.call("move_bimanual", **args)
        event = s.journal[-1]
        if key in ("obstructed", "partial"):
            require(event["kind"] == "obstructed" and not s.stopped and event["dispatch"] == "partial"
                    and event["prefix"]["confirmed_segments"] == (1 if key == "partial" else None),
                    "obstruction prefix error")
            reason = "new_observation_after_obstruction"
        else:
            require(s.stopped and event["kind"] == "unknown", "unconfirmed prefix accepted")
            reason = s.stopped
        require(s.plan is None, "partial plan retained")
        rows.append(denial("oven." + key, s, "move_bimanual", args, reason, extra=event))

    s, args = prepared(chair)
    s.call("move_bimanual", **args)
    s.call("push_bimanual", **PUSH)
    s.call("release_bimanual", **RELEASE)
    s.call("hold", seconds=3.6)
    require(s.terminal and s.task_success(), "terminal fixture missing")
    s.finish()
    for tool, params in (("observe", dict(mode="capture")), ("move_bimanual", args),
                         ("release_bimanual", RELEASE), ("push_bimanual", PUSH)):
        rows.append(denial("terminal." + tool, s, tool, params, "episode_end"))
    s.call("hold", seconds=.2)
    require(s.journal[-1]["kind"] == "held" and s.journal[-1]["confirmed"] is True, "terminal hold missing")
    rows.append(dict(case="terminal.hold", last=s.journal[-1]))
    for case in ("empty", "infeasible"):
        s = fixture_session(oven, "first_empty" if case == "empty" else "nominal")
        capture(s)
        if case == "empty":
            s.call("generate_grasps", **GRASP)
        else:
            inject(s, lambda reply: reply["assessment"].update(feasible=False))
            s.call("preview_bimanual", segments=DIRECT, clearance_mode="direct")
        require(s.journal[-1]["kind"] == case and not s.stopped, "incorrect planning outcome")
        rows.append(denial("oven." + case, s, "move_bimanual", dict(segments=DIRECT),
                           "request_current_preview", extra=s.journal[-1]))
    return rows


def refusal_matrix(contracts):
    """Same public refusal, two different sets of independent dispatch evidence."""
    from .runner import execute
    from bridge3.contracts import PROJECT, read
    raw = read(PROJECT / "runs/r3-m0003-17203/job/receipt/tools.json")[14]
    require(raw["skill"] == "change_stance" and raw["output"]["status"] == "declined", "M3 refusal missing")
    fields = {k:v for k,v in raw["output"].items() if k != "observation"}
    rows = []
    for runner in (False, True):
        for witnessed in (True,False):
            s = fixture_session(contracts[OVEN], "search")
            base = s.port._respond

            def refuse(request):
                if request.tool != "change_stance":
                    return None
                # Only the public refusal fields are replayed here. The
                # observation comes from this test's own last measurement.
                obs = clone(s._cache)
                obs["time_s"] += fields["elapsed_s"]
                return dict(fields, observation=obs)
            if witnessed:
                s.port.preflight = refuse
            else:
                s.port._respond = lambda request: refuse(request) or base(request)
            host = None
            if runner:
                host = execute(contracts[OVEN],s)
                require(host["host_failure"] == "cell_exception" and
                        any(e["exception"] == "UnitFailure: motion_declined" for e in host["atomic_exceptions"]),
                        "real forward-only host did not interrupt")
            else:
                capture(s)
                s.call("change_stance",**raw["args"])
            event = s.journal[-1]
            require(event["tool"] == "change_stance" and event["kind"] == "declined"
                    and event["zero_dispatch_proven"] is witnessed
                    and event["dispatch"] == ("none" if witnessed else "unverified")
                    and event["reply"] == event["raw"] and all(event["reply"][k] == v for k,v in fields.items()),
                    "refusal changed")
            before = counts(s)
            if witnessed:
                require(event["service_evidence"]["owner_gate"]["before"] ==
                        event["service_evidence"]["owner_gate"]["after"] == int(runner),
                        "preflight issued a motion")
            if runner or not witnessed:
                require(s.stopped, "host or evidence latch missing")
                for t,a in (("hold",dict(seconds=.1)),("observe",dict(mode="capture")),
                            ("change_stance",raw["args"])):
                    denial("blocked",s,t,a,s.stopped)
            else:
                require(not s.stopped and not event["locked"] and not s.plan,
                        "proof discarded")
            require(counts(s) == before, "refusal retried")
            rows.append(dict(case=("runner_" if runner else "service_") +
                             ("owner_proof" if witnessed else "fields_only"), last=event,
                             after=before, final=counts(s), post_lock=s.stopped,
                             host_failure=host["host_failure"] if host else None,
                             exceptions=host["atomic_exceptions"] if host else [],
                             attempted_after=s.journal[event["sequence"]:]))
    return rows
