"""Independent post-run joins. No environmental loads or contact data enter Session."""
from itertools import groupby

import numpy as np
from bridge3.contracts import read, require
from bridge3.native import inspect
from .binding import MODEL, STEPS
from .ports import MOTION


def packet(t):
    index = round(t*50)
    require(index >= 0 and abs(t-index/50) < 1e-8, "unpaired policy clock")
    return index


def inspect_trial(trial):
    folder = trial.receipt
    native, ticks = inspect(folder, read(trial.folder/"release.json"), MODEL)
    count = native["ticks"]
    require(native["actual_model_limits_verified"] and count == native["committed"]
            == native["history_matched"] == native["first_substep_count"]
            and count*8 == native["substeps"] and not native["terminal"]
            and native["first_effort_max_error"] == 0, "incomplete native record")
    with np.load(folder/"trajectory.npz", allow_pickle=False) as source:
        loads = source["loads"]
        opposed = source["opposed"]
        phases = source["phases"]
    with np.load(folder/"native-control.npz", allow_pickle=False) as source:
        feedback = source["feedback"]
    require(loads.shape == opposed.shape == (count*8,2) and np.isfinite(loads).all()
            and np.array_equal(phases,ticks["phase"]), "substep/phase drift")
    admits = read(folder/"support-admission.json")
    expected = [("initial",trial.rows[0]["start_s"])]
    intervals = []
    last = packet(trial.rows[0]["start_s"])
    require(last == 150 and set(phases[:last]) == {"initialize"}, "initial state")
    for i,row in enumerate(trial.rows,1):
        name, result = row["skill"], row["output"]
        start, end = packet(row["start_s"]), packet(row["end_s"])
        require(start == last and start < end <= count
                and end == packet(result["observation"]["time_s"]), "service time mismatch")
        if name in MOTION or name == "preview_bimanual":
            expected.append((name,row["start_s"]))
        ready = bool((loads[end*8-8:end*8] > 0).all())
        require(result["observation"]["robot"]["stationary_ready"] is ready, "unpaired admission")
        groups = [(str(k),len(list(rows))) for k,rows in groupby(phases[start:end])]
        if name == "change_stance":
            require([g[0] for g in groups] == ["change_stance","stance_settle"]
                    and groups[-1][1] == packet(result["settled_s"]), "missing native settle")
        if name == "move_bimanual":
            require(groups[-5:] == [(s["label"],s["sample_count"]) for s in result["segments"]]
                    and [s[0] for s in groups[-5:]] == STEPS and end == count, "wrong grip end")
        intervals.append(dict(sequence=i, tool=name, first_tick=start, end_exclusive=end,
                         first_substep=start*8, end_substep_exclusive=end*8, phases=groups,
                         action=result["physical_state_changed"],
                         limited=int(ticks["changed_by_limits"][start:end].any(axis=1).sum()),
                         feedback_rows=int(ticks["hand_feedback_rows"][start:end].sum()),
                         max_end_abs_dq_rad_s=max(map(abs,result["observation"]["robot"]["dq_rad_s"]))))
        last = end
    require(last == count and len(admits) == len(expected), "admission or trailing samples")
    gates = []
    for (name, time), actual in zip(expected,admits):
        end = packet(time)*8
        period = loads[end-8:end]
        require(name == actual["phase"] and packet(actual["time_s"]) == packet(time)
                and period.shape == (8,2) and actual["ready"] is bool((period > 0).all())
                and actual["ready"] is True, "unverified eight-sample support gate")
        gates.append(dict(phase=name, time_s=end/400, sample_range=[end-8,end],
                          min_force_N=period.min(axis=0).tolist(), ready=actual["ready"]))
    grip = np.flatnonzero(np.isin(phases,STEPS))
    require(np.array_equal(ticks["hand_feedback_rows"], 2*np.isin(phases,STEPS)),
            "feedback missing or outside grip")
    secure = np.flatnonzero(phases=="secure")
    if trial.info["accepted"]:
        require(np.array_equal(feedback[:,1],np.tile([0,1],len(grip)))
                and np.array_equal(feedback[:,0],np.repeat(ticks["time_s"][grip],2)),
                "side or FK policy timestamp changed")
        require(len(secure) and secure[-1]+1 == count and np.all(np.diff(secure)==1),
                "nonterminal secure interval")
        sample = opposed[secure[0]*8:]
        metrics = trial.audit["independent_metrics"]
        require(np.isin(sample,[0,1]).all() and int(np.all(sample,axis=1).sum()) == metrics["both"]
                == len(sample) == metrics["samples"] == 8*len(secure)
                and (loads[secure[0]*8:]>0).all(), "secure opposition/support mismatch")
    else:
        require(len(grip) == len(secure) == len(feedback) == 0, "motion after occlusion")
    summary = {k:v for k,v in native.items() if k not in ("controller","examples","phase_changes")}
    return dict(run=trial.info["run"], support_windows=gates, intervals=intervals,
                grip_ticks=len(grip), secure_ticks=len(secure), secure_simulation_s=len(secure)/50,
                secure_opposed_substeps=len(secure)*8, secure_continuation_verified=False,
                peak_tilt_deg=trial.audit["tilt"]["peak_deg"], native=summary,
                independent_metrics=trial.audit.get("independent_metrics"),
                approach=trial.audit.get("approach"), frames=trial.audit.get("frames"),
                tracking=trial.audit.get("tracking"), local_surface_slip_mm=None)



def control_faults(trial):
    """Exercise the same fail-stop inspector on g0001 numbers at actual phase changes."""
    from bridge3.native import arrays,profile,AHEAD
    from checks.control_cases import synthetic, fresh_audit, mutations
    from rsi_code.contracts import clone, digest
    data = arrays(trial.receipt)
    config, _ = profile()
    phases = data["phases"]
    tests, transitions = [], []
    for name in ("change_stance","stance_settle","raise","over","lower","grip"):
        tick = int(np.flatnonzero(phases == name)[0])
        require(tick >= 8 and tick+max(AHEAD)+1 < len(phases), "missing future reference")
        nominal = []
        for i in (tick-1,tick,tick+1):
            frame, rule = synthetic(data,i,config)
            if i == tick-1:
                observer = fresh_audit(frame,config)
            checked = observer.review(frame,rule)
            require(checked["disposition"] == "verified" and checked["ack_prefix"] == 8
                    and checked["native_before_guard"] == checked["after_guard"], "transition failed")
            nominal.append(dict(tick=i,phase=rule["name"],sample_digest=digest(frame),
                                ack_prefix=checked["ack_prefix"],native_digest=checked["native_before_guard"],
                                after_guard=checked["after_guard"]))
        transitions.append(dict(at=name,first_tick=tick,checks=nominal))
        if name not in ("change_stance","grip"):
            continue
        original, phase = synthetic(data,tick,config)
        for label,expected,prefix,modify in mutations():
            observer = fresh_audit(original,config)
            bad = clone(original)
            modify(bad)
            result = observer.review(bad,phase)
            following = observer.review(original,phase)
            require(result["stop"] == expected and result["ack_prefix"] == prefix
                    and result["before_history"] == result["after_history"] and observer.verified == 0
                    and following["disposition"] == "locked" and following["stop"] == expected
                    and following["ack_prefix"] == 0,("control_fault",name,label,result))
            tests.append(dict(at=name,tick=tick,case=label,reason=result["stop"],ack_prefix=prefix,
                              exit=result.get("exit"),subsequent=following["disposition"]))
    return dict(scope="synthetic_clock_fk_imu_masks_guard_owner_writes_and_ack_on_archived_numbers",
                transitions=transitions,faults=tests,count=len(tests),robot_writes=0,
                terminal_future_window_generated=False,hardware_evidence=False)

