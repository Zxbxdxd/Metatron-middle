"""Per-frame plan binding and post-run evidence. No writer, pose source or success override."""
from common import PHASES,GRIP,RAISE,SPREAD,SPREAD_TICKS,WALK,COMPACT,ensure,inside,np,digest
from chair_approach_grip.guards import registered
from geometry_preview import placement

def evidence(host,plan):
    """One confirmed frame, one accepted stance, one immutable five-part plan."""
    v=host.view
    s=host.exposure
    basis=getattr(host,"hold_basis",None) or s
    ensure(host.full_grip and not host.to_view and
           (host.spread_verified if host.spread_requested else not (host.spread_offered or host.spread_verified)) and
           host.frame==host.epoch+1 and host.epoch in (1,2) and
           registered(v) and placement(v)["aligned"] and
           v["frame_id"]==host.robot.frame==plan.raw["observation_id"] and
           plan.raw["preview_seq"]==host.robot.seq==basis["seq"] and
           len(host.seen)==host.frame and v["frame_id"] in host.seen,"grip_frame_identity")
    w=host.record.get("walk_result")
    if host.frame==3:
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
    return inside(dict(frame=v["frame_id"],frame_number=host.frame,exposure_seq=s["seq"],
            spread_requested=host.spread_requested,
            route="after_walk" if w else "aligned",names=names,lengths=lengths,
            placement=placement(v),anchor_sha256=digest(anchor.tolist()),
            request_sha256=plan.raw["request_sha256"],path_sha256=digest(plan.raw),
            digit_first_delta=float(np.max(abs(first-basis["fingers"]))),
            wrist_start_difference_mm=(1000*np.linalg.norm(start.markers[0,3:]-anchor[3:,:3,3],axis=1)).tolist(),
            independent_confirmation=False,physical_acceptance=None))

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
    required=3 if info["route"]=="after_walk" else 2
    ensure(len(views)==result["frames"]==required and len({v["frame_id"] for v in views})==required and
           views[-1]["frame_id"]==info["frame"] and views[-1]["exposure_seq"]==info["exposure_seq"] and
           all(v["registered"] and v["quiet"] and not v["missing"] for v in views[1:]) and
           views[-1]["placement"]["aligned"] and
           record["raise_result"]["passed"],"grip_audit_observations")
    shots=task["capture_keys_ns"]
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
