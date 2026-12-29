"""Deterministic mutations of copied arrays. No owner is run or attached."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation
from rsi_code.contracts import clone, digest

from bridge3.contracts import ROOT, SPECS, GRAPH, require, sha
from bridge3.control import OWNER_CODES, PERIOD_NS, STEP_NS, TraceAudit, validate_ownership
from bridge3.native import AHEAD, BODY_IDS, POINT_IDS, arrays, profile


def reference_trace():
    """A separate 2.0 prefix contains write counters missing from A4 receipts."""
    path = (ROOT / "development/RSI-2.0-Metatron-20261226/ops/results/diag-e1019-b-13319"
            / "job/receipt/native-packets.npz")
    require(sha(path) == "8611f26d1f7ff05bd63c28e04de795dabfeb8f2583f6e3b9d9af4a7a728aefeb",
            "reference trace changed")
    _, model = profile()
    with np.load(path, allow_pickle=False) as z:
        valid = len(z["sub_tick"])
        i = np.arange(valid)
        require(z["graph"].item() == GRAPH and z["step"].item() == .0025
                and np.array_equal(z["name_by_aid"], model["actuator_names"])
                and np.array_equal(z["hand_a"], [[35,36,37,38,39,40],[29,30,31,32,33,34]])
                and np.array_equal(z["sub_tick"], i//8 + 1)
                and np.array_equal(z["sub_substep"], i%8 + 1)
                and np.array_equal(z["sub_time_ns"], i*STEP_NS)
                and np.array_equal(z["packet_time_ns"], np.arange(2442)*PERIOD_NS)
                and np.all(z["packet_times"] == np.array(AHEAD)*.02), "reference mapping")
        validate_ownership(z["sub_writes"], z["sub_owner"], z["sub_external"], z["sub_advanced"])
        require(valid == 19530 and str(z["failure"]) == "stepped@48.825000000 TiltStop",
                "terminal prefix changed")
        return dict(scope="2.0_inspector_only", file=str(path.relative_to(ROOT)), digest=sha(path),
                    full_ticks=valid//8, terminal_substeps=valid%8, verified_axis_writes=valid*41,
                    owner_codes=OWNER_CODES, stop=str(z["failure"]), accepted=None,
                    counts_as_a4_evidence=False, terminal_tick_1_based=int(z["sub_tick"][-1]),
                    terminal_ctrl=z["sub_ctrl"][-1].tolist(), terminal_writes=z["sub_writes"][-1].tolist())


def synthetic(data, i, config):
    """Recorded numeric columns with conspicuously synthetic per-substep events.

    No assumption about the missing writer, mask, clock or actuator evidence
    of the original run may be drawn from this synthetic trace.
    """
    p = data["packets"][i]
    time = i*PERIOD_NS
    phase = str(data["phases"][i])
    hold = phase == "hold"
    xyz = p[146:].reshape(5,3)
    orientations = Rotation.from_rotvec(np.arange(15).reshape(5,3)*.01)
    xyzw = orientations.as_quat()
    fk = xyz - np.arange(15).reshape(5,3)*.0003
    wrist = fk[3:] - orientations[3:].apply([.12,0,0])
    palm = wrist + orientations[3:].apply([.08,0,.01])
    due = dict(tick=i, ids=POINT_IDS, frame="world", xyz=xyz.tolist(), xyzw=xyzw.tolist())
    measured = dict(due, xyz=fk.tolist(), wrist_xyz=wrist.tolist(), time_ns=time,
                    wrist_xyzw=xyzw[3:].tolist(), palm_xyz=palm.tolist())
    goals = [xyz for _ in AHEAD] if hold else [data["packets"][i+j,146:].reshape(5,3) for j in AHEAD]
    window = dict(ids=POINT_IDS, mask_ids=BODY_IDS, xyzw=[xyzw.tolist() for _ in AHEAD],
                  xyz=np.asarray(goals).tolist(), base_tick=i, offset_ticks=AHEAD,
                  offset_s=(np.array(AHEAD)*.02).tolist(), true_means_enabled=True)
    opened = np.zeros((5,2), bool)
    opened[3:,0] = True
    authorization = dict(name=phase, tick=i, hold=hold, open_components=opened.tolist())
    for channel in ("world", "local"):
        mask = np.ones((5,5,2), bool)
        if not hold:
            mask[:,1,1] = False  # asymmetric right-ankle fixture
            if channel == "local":
                mask[:,4,:] = False
        part = dict(body_mask=mask.tolist(), pose_mask=[True]*5)
        authorization[channel] = part
        window[channel] = clone(part)
    packet = dict(tick=i, origin="Metatron", q=p[1:30].tolist(), kp=p[30:59].tolist(),
                  kd=p[59:88].tolist(), raw=data["raw"][i].tolist())
    ack = []
    for j, values in enumerate(data["controls"][8*i:8*i+8]):
        ack.append(dict(tick=i, substep=j, substep_ns=time+j*STEP_NS,
                        time_ns=time+1_100_000+j*STEP_NS, owner_epoch=7, writes=[1]*41,
                        owners=OWNER_CODES, external=False, advanced=True, issued=values.tolist(),
                        applied=values.tolist()))
    f = dict(source="synthetic_owner_and_clock", tick=i, phase=phase, owner_epoch=7, exclusive=True,
             fresh=True, synchronized=True, sample_tick=i, imu_tick=i, sample_ns=time, imu_ns=time,
             sync_ns=time+100_000, inference_ns=time+650_000, submit_ns=time+900_000,
             units=["m","rad","s"], quaternion="xyzw", imu_xyzw=[0.,0.,0.,1.], imu_gyro_rad_s=[.01,0.,0.],
             q=p[88:117].tolist(), dq=p[117:146].tolist(), joints=config["joint_names"],
             history=data["previous_actions"][i-7:i+1][::-1].tolist(),
             fk=measured, due=due, window=window, changed_components=opened.tolist(), native=packet,
             guard=dict(tick=i, allow=True, independent=True), submitted=clone(packet), acks=ack,
             last_submitted=packet["q"], final_feedback_tick=i, feedback_ns=time+19_000_000)
    return clone(f), clone(authorization)


def fresh_audit(frame, cfg):
    return TraceAudit(cfg, frame["tick"], frame["sample_ns"], clone(frame["history"]), 7)


def veto(f, why, exit_kind):
    f["guard"].update(allow=False, reason=why, exit=exit_kind)
    f.update(acks=[], submitted=None, submit_ns=None)


def post_stop(f, after):
    f["acks"] = f["acks"][:after]
    f["acks"][-1].update(stop="attitude_protection", exit="owner_lock")
    f.update(last_submitted=None, final_feedback_tick=None, feedback_ns=None)


def set_value(seq, index, value):
    seq[index] = value


def mutations():
    # label, expected diagnosis, verified ACK prefix, edit of copied observation
    return [
        ("delay", "late_or_early_submission", 0, lambda f: f.update(submit_ns=f["sample_ns"]+PERIOD_NS)),
        ("clock_regress", "clock_mismatch", 0, lambda f: f.update(inference_ns=f["sample_ns"])),
        ("out_of_order", "out_of_sequence", 0, lambda f: f.update(tick=f["tick"]-1)),
        ("lost_packet", "out_of_sequence", 0, lambda f: f.update(tick=f["tick"]+1)),
        ("stale_fk", "stale_feedback", 0, lambda f: f["fk"].update(tick=f["tick"]-1)),
        ("stale_feedback", "stale_or_unsynced", 0, lambda f: f.update(fresh=False)),
        ("clock_unsynced", "stale_or_unsynced", 0, lambda f: f.update(synchronized=False)),
        ("imu_skew", "sensor_desynchronization", 0, lambda f: f.update(imu_ns=f["sample_ns"]-1)),
        ("ownership", "owner_conflict", 0, lambda f: f.update(exclusive=False)),
        ("wrong_side", "marker_or_mask_order", 0, lambda f: f["fk"].update(ids=[16,7,13,32,24])),
        ("wrong_mask_ids", "marker_or_mask_order", 0, lambda f: f["window"].update(mask_ids=POINT_IDS)),
        ("mask_polarity", "mask_polarity", 0, lambda f: f["window"].update(true_means_enabled=False)),
        ("mask_shift", "mask_mismatch", 0,
         lambda f: f["window"]["world"]["body_mask"][0].reverse()),
        ("mask_channel", "mask_mismatch", 0, lambda f: f["window"].update(local=f["window"]["world"])),
        ("mask_slot", "mask_mismatch", 0, lambda f: set_value(f["window"]["local"]["pose_mask"], 0, False)),
        ("closed_component", "closed_component", 0, lambda f: set_value(f["changed_components"][1], 1, True)),
        ("window_offset", "reference_window", 0, lambda f: set_value(f["window"]["offset_ticks"], 1, 9)),
        ("future_as_due", "future_reference_as_present", 0, lambda f: f["due"].update(tick=f["tick"]+3)),
        ("wrong_unit", "frame_or_unit_mismatch", 0, lambda f: set_value(f["units"], 0, "mm")),
        ("wrong_frame", "frame_or_unit_mismatch", 0, lambda f: f["due"].update(frame="palm")),
        ("palm_as_marker", "wrist_marker_mismatch", 0, lambda f: set_value(f["fk"]["xyz"], 3, f["fk"]["palm_xyz"][0])),
        ("joint_order", "joint_order", 0, lambda f: f["joints"].reverse()),
        ("history_reset", "unsubmitted_history", 0, lambda f: set_value(f["history"][7], 0, 123.)),
        ("ik_overlay", "wrong_native_owner", 0, lambda f: f["native"].update(origin="IK")),
        ("gain", "non_native_gains", 0, lambda f: set_value(f["native"]["kp"], 0, 0.)),
        ("target_changed", "packet_rewritten", 0, lambda f: set_value(f["submitted"]["q"], 0, 1.)),
        ("guard_wrong_tick", "unpaired_guard", 0, lambda f: f["guard"].update(tick=f["tick"]-1)),
        ("veto_then_write", "write_after_veto", 0,
         lambda f: f["guard"].update(allow=False, reason="attitude_protection", exit="owner_lock")),
        ("owner_hold", "attitude_protection", 0, lambda f: veto(f, "attitude_protection", "owner_hold")),
        ("owner_damping", "control_stop", 0, lambda f: veto(f, "control_stop", "owner_damping")),
        ("partial_stop", "attitude_protection", 2, lambda f: post_stop(f, 2)),
        ("late_ack", "late_or_reordered_ack", 7, lambda f: f["acks"][7].update(time_ns=f["sample_ns"]+PERIOD_NS+1)),
        ("premature_ack", "ack_before_substep", 2,
         lambda f: f["acks"][2].update(time_ns=f["acks"][2]["substep_ns"]-1)),
        ("lost_ack", "missing_ack", 7, lambda f: f["acks"].pop()),
        ("reordered_ack", "ack_sequence", 3, lambda f: f["acks"][3].update(substep=4)),
        ("extra_ack", "duplicate_ack", 0, lambda f: f["acks"].append(f["acks"][-1])),
        ("substep_skew", "substep_clock", 4, lambda f: f["acks"][4].update(substep_ns=0)),
        ("double_write_same_value", "write_count", 2, lambda f: set_value(f["acks"][2]["writes"], 27, 2)),
        ("missing_write", "write_count", 7, lambda f: set_value(f["acks"][7]["writes"], 35, 0)),
        ("hand_writes_wrist", "wrong_axis_owner", 1, lambda f: set_value(f["acks"][1]["owners"], 21, 2)),
        ("hand_swap", "wrong_axis_owner", 2, lambda f: set_value(f["acks"][2]["owners"], 29, 2)),
        ("external_writer", "external_writer", 3, lambda f: f["acks"][3].update(external=True)),
        ("lease_changed", "owner_changed", 4, lambda f: f["acks"][4].update(owner_epoch=8)),
        ("control_changed", "write_value_mismatch", 1, lambda f: set_value(f["acks"][1]["applied"], 16, 456.)),
        ("after_stop", "write_after_stop", 3, lambda f: f["acks"][2].update(stop="control_stop")),
        ("exit_feedback", "feedback_sequence", 8, lambda f: f.update(final_feedback_tick=f["tick"]-1)),
        ("endpoint", "endpoint_mismatch", 8, lambda f: set_value(f["last_submitted"], 0, 789.)),
    ]


def control_cases(name):
    data = arrays(SPECS[name].receipt)
    cfg, _ = profile()
    phases = data["phases"]
    transition = next(i for i in range(20,len(phases)-41) if phases[i] == "hold" and phases[i-1] != "hold")
    base, authority = synthetic(data, transition-1, cfg)
    hold, stay = synthetic(data, transition, cfg)
    audit = fresh_audit(base, cfg)
    timeline = []
    for i in range(transition-1, transition+9):
        frame, phase = synthetic(data, i, cfg)
        result = audit.review(frame, phase)
        require(result["disposition"] == "verified" and result["ack_prefix"] == 8
                and result["native_before_guard"] == result["after_guard"], (name,i,result))
        timeline.append(dict(frame=frame, phase=phase, result=result))
    limited = int(np.flatnonzero(np.any(data["packets"][:,1:30] != data["raw"], axis=1))[0])
    clipped, authority_clip = synthetic(data, limited, cfg)
    checked = fresh_audit(clipped, cfg).review(clipped, authority_clip)
    require(checked["disposition"] == "verified" and checked["limited_indices"], "lost native limits")
    errors = []
    tests = mutations() + [("hold_tail", "hold_replayed_tail", 0,
                            lambda f: set_value(f["window"]["xyz"][3][0], 0, 42.))]
    for key, expected, count, edit in tests:
        original, rule = (hold, stay) if key == "hold_tail" else (base, authority)
        test = fresh_audit(original, cfg)
        changed = clone(original)
        edit(changed)
        result = test.review(changed, rule)
        require(result["stop"] == expected and result["ack_prefix"] == count and
                result["before_history"] == result["after_history"] and not test.verified,
                (name,key,expected,result))
        retry = test.review(original, rule)
        require(retry["disposition"] == "locked" and retry["stop"] == expected and
                retry["ack_prefix"] == 0, "silent reset after failure")
        errors.append(dict(case=key, expected=expected, result=result, retry=retry, mutation=changed,
                           before_digest=digest(original), after_digest=digest(changed)))
    return dict(route=name, source="recorded numeric arrays with synthetic owners, masks, FK, IMU and clocks",
                nominal=timeline, transition=transition, faults=errors,
                limited=dict(frame=clipped, phase=authority_clip, result=checked))
