"""Per-frame plan binding and post-run evidence. No writer, pose source or success override."""
from common import PHASES,GRIP,RAISE,SPREAD,SPREAD_TICKS,WALK,COMPACT,ensure,inside,np,digest
from chair_approach_grip.guards import registered
from geometry_preview import placement

def evidence(host,plan):
    """One confirmed frame, one accepted stance, one immutable five-part plan."""
    v=host.view
    s=host.exposure
    fixed=bool(getattr(host,"fixed_stance",False))
    basis=getattr(host,"hold_basis",None) or s
    single=bool(getattr(host,"fixed_single_frame",False) and getattr(host,"locked_target",None))
    chair=host.record.get("fixed_chair") or {}
    lock=host.record.get("fixed_chair_lock") or {}
    if single:
        ensure(host.full_grip and not host.to_view and
               (host.spread_verified if host.spread_requested else not (host.spread_offered or host.spread_verified)) and
               host.frame==1 and host.epoch==1 and
               chair.get("frame_id")==v["frame_id"]==host.robot.frame==plan.raw["observation_id"] and
               host.record.get("locked_target")==v["frame_id"] and
               lock.get("frame_id")==v["frame_id"] and lock.get("seq")==basis["seq"] and
               plan.raw["preview_seq"]==host.robot.seq==basis["seq"] and
               len(host.seen)==1 and v["frame_id"] in host.seen and
               host.record.get("raise_result") is not None and
               host.record.get("motion_readbacks",{}).get(str(RAISE),{}).get("complete") is True,
               "grip_frame_identity")
    else:
        ensure(host.full_grip and not host.to_view and
               (host.spread_verified if host.spread_requested else not (host.spread_offered or host.spread_verified)) and
               host.frame==host.epoch+1 and host.epoch in (1,2) and
               registered(v) and (fixed or placement(v)["aligned"]) and
               v["frame_id"]==host.robot.frame==plan.raw["observation_id"] and
               plan.raw["preview_seq"]==host.robot.seq==basis["seq"] and
               len(host.seen)==host.frame and v["frame_id"] in host.seen,"grip_frame_identity")
    w=host.record.get("walk_result")
    if single:
        ensure(not w and not host.record.get("landing"),"unexpected_walk_branch")
    elif host.frame==3:
        ensure(w and w["kinematic_ready"] and w["frame_invalidated"] in host.seen and
               w["frame_invalidated"]!=v["frame_id"] and host.record["landing"]["quiet_s"]>=.5 and
               w["seq"]<s["seq"] and host.record["landing"]["end_ns"]<s["mapped"],
               "grip_requires_fresh_landing_frame")
    else:
        ensure(not w and not host.record.get("landing"),"unexpected_walk_branch")
    names=[s["label"] for s in plan.raw["segments"]]
    lengths=[r.n for r,_ in plan.parts]
    ensure(tuple(names)==PHASES and lengths==[p["sample_count"] for p in plan.raw["segments"]],
           "grip_segments_changed")
    start=plan.parts[0][0]
    # Only planner Cartesian paths enter S0. Never turn an IK sample into a command.
    anchor=s["anchor"]
    ensure(np.allclose(start.markers[0,1:3],anchor[1:3,:3,3],rtol=0,atol=1e-7) and
           np.allclose(start.rotations[0,1:3],anchor[1:3,:3,:3],rtol=0,atol=1e-7),
           "grip_foot_anchor_changed")
    first=np.asarray(plan.parts[0][1][0])
    ensure(first.shape==(12,) and np.isfinite(first).all() and
           np.max(abs(first-basis["fingers"]))<=.08,"grip_initial_digit_discontinuity")
    placement_proof=(dict(source="single_frame_locked_chair",aligned=None,
                          chair_frame_id=chair.get("frame_id"),
                          chair_pose_source=chair.get("source"),
                          calibration=chair.get("calibration"),bias_available=False,
                          arm_source="current_fk",same_exposure_claim=False)
                     if single else placement(v))
    proof=dict(frame=v["frame_id"],frame_number=host.frame,exposure_seq=s["seq"],
            spread_requested=host.spread_requested,
            route="fixed_stance" if fixed else ("after_walk" if w else "aligned"),
            single_frame=single,
            perception="single_before_raise" if single else "after_raise",
            names=names,lengths=lengths,
            placement=placement_proof,anchor_sha256=digest(anchor.tolist()),
            request_sha256=plan.raw["request_sha256"],path_sha256=digest(plan.raw),
            digit_first_delta=float(np.max(abs(first-basis["fingers"]))),
            wrist_start_difference_mm=(1000*np.linalg.norm(start.markers[0,3:]-anchor[3:,:3,3],axis=1)).tolist(),
            independent_confirmation=False,physical_acceptance=None)
    if fixed:proof["raise_outward_m"]=float(getattr(plan,"outward_m",0.0))
    if single:
        proof["chair_lock"]=dict(source=chair.get("source"),calibration=chair.get("calibration"),
            bias=None,source_frame_stale=True,arm_source="current_fk",
            mode="static_chair_with_live_bilateral_fk",
            calibration_note=chair.get("note"))
    return inside(proof)

def summarize(record,task,native,approval,digits):
    """Keep submitted, observed, held and independently verified separate."""
    audit=record.get("motion_readbacks",{}).get(str(GRIP),{})
    info=record.get("grip_preview")
    counts=task["counts"]
    marks=task["motion_keys_ns"]
    result=dict(schema="rsi3-grip-test/1",motion_complete=False,physical_acceptance=None,
                independent_confirmation=False,entered=bool(marks[GRIP]),stages=[],
                route=(info or {}).get("route"),frames=record["captures"],
                hold_warning=bool(task["hold_warning"]),hold_samples=task["hold_samples"],
                hold_feedback_s=0.,submitted=counts[GRIP],readbacks=audit.get("count",0),
                finger_pairs=digits["verified_pairs"],unknown=bool(native["unknown"] or
                native["finger_unknown"] or digits.get("incomplete_pair")),
                operator_exit=bool(native["key_X_ns"] and native["reason"]=="operator_exit"))
    if not result["entered"]:
        ensure(not (result["submitted"] or result["readbacks"] or result["finger_pairs"] or
                    result["hold_samples"]),"grip_without_confirmation")
        return result
    spread=record["spread_requested"]
    ensure(info and approval and info["spread_requested"] is spread and counts[RAISE] and
           info==approval["grip_preview"] and info["frame"]==approval["frame"] and
           info["lengths"]==approval["lengths"] and tuple(info["names"])==PHASES and
           audit.get("token")==approval["token"],"grip_audit_identity")
    views=record["views"]
    fixed=info["route"]=="fixed_stance"
    single=info.get("single_frame") is True
    required=1 if single else (3 if info["route"]=="after_walk" else 2)
    lock=record.get("fixed_chair_lock") or {}
    if single:
        ensure(len(views)==result["frames"]==required==1 and
               views[0]["frame_id"]==info["frame"] and
               views[0]["exposure_seq"]==info["exposure_seq"] and
               views[0].get("quiet") and views[0].get("fixed_chair_locked") and
               lock.get("frame_id")==info["frame"] and
               info.get("chair_lock",{}).get("mode")=="static_chair_with_live_bilateral_fk" and
               record.get("raise_result") is not None and
               record.get("motion_readbacks",{}).get(str(RAISE),{}).get("complete") is True,
               "grip_audit_observations")
    else:
        ensure(len(views)==result["frames"]==required and len({v["frame_id"] for v in views})==required and
               views[-1]["frame_id"]==info["frame"] and views[-1]["exposure_seq"]==info["exposure_seq"] and
               all(v["registered"] and v["quiet"] and not v["missing"] for v in views[1:]) and
               (fixed or views[-1]["placement"]["aligned"]) and
               record["raise_result"]["passed"],"grip_audit_observations")
    shots=task["capture_keys_ns"]
    if single:
        ensure(0<native["key_S_ns"]<shots[0]<marks[RAISE]<marks[GRIP],
               "grip_key_order")
    else:
        ensure(0<native["key_S_ns"]<shots[0]<marks[RAISE]<shots[1]<marks[GRIP],
               "grip_key_order")
    if spread:
        ensure(counts[SPREAD]==SPREAD_TICKS and native["key_S_ns"]<marks[SPREAD]<shots[0] and
               record.get("spread_result",{}).get("passed") is True,"grip_missing_spread")
    else:
        ensure(not (marks[SPREAD] or counts[SPREAD] or record.get("spread_result") or
                    record.get("motion_readbacks",{}).get(str(SPREAD))),"grip_unrequested_spread")
    if required==3:
        ensure(not views[1]["placement"]["aligned"] and
               shots[1]<marks[WALK]<shots[2]<marks[GRIP] and
               (not marks[COMPACT] or shots[1]<marks[COMPACT]<marks[WALK]) and
               record["walk_result"]["frame_invalidated"]==views[1]["frame_id"] and
               record["landing"]["end_ns"]<shots[2],"walk_frame_order")
    elif required==1:
        ensure(not (marks[COMPACT] or marks[WALK] or shots[1] or shots[2]),
               "direct_grip_extra_motion")
    else:
        ensure(not (marks[COMPACT] or marks[WALK] or shots[2]),"direct_grip_extra_motion")
    offset=0
    for name,n,sent in zip(PHASES,info["lengths"],task["grip_phases"],strict=True):
        read=max(0,min(n,result["readbacks"]-offset))
        ensure(0<=read<=sent<=n,"grip_phase_counts")
        result["stages"].append(dict(name=name,planned=n,submitted=sent,readbacks=read))
        offset+=n
    if result["hold_samples"]:
        ensure(marks[GRIP]<task["first_hold_ns"]<=task["last_hold_ns"]<=native["end_ns"],"hold_times")
        result["hold_feedback_s"]=(task["last_hold_ns"]-task["first_hold_ns"])/1e9
    result["motion_complete"]=bool(task["grip_committed"] and digits["verified"] and not result["unknown"]
                  and audit.get("complete") and result["hold_samples"] and
                  result["submitted"]==result["readbacks"]==result["finger_pairs"]==offset and
                  record.get("onecode",{}).get("dispatch")=="complete" and record.get("grip_tracking"))
    result["encoder_resistance"]=record.get("grip_resistance")
    return result
