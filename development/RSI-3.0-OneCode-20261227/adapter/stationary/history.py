"""Closed r2 records only. Count stopped progression separately from exit codes.
Forward kinematics from encoders do not measure foot contact or external motion.
"""
from collections import Counter, defaultdict
import json
import os
from pathlib import Path
import sys
import numpy as np
from diagnose import ROOT, HERE, need, sha, encode

os.environ["MUJOCO_GL"] = "disable"
sys.path.insert(0, str(ROOT/"data/validation/rsi-compact-20261224/sim-deps"))
import mujoco as mj

ARCHIVE = ROOT/"data/parallel/onecode20-chair-adapt-20261223/live20-coldseed-20261225-r2"
ROBOT_PIN = "7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82"
MODEL_PIN = "f0c5b5ed571b4d532a60a613258347642b6ec75e389da7c3f846c1213059d385"


def closed():
    manifest = (HERE/"evidence/r2.sha256").read_bytes()
    need(sha(manifest) == "062094fad7b509142088c6f1014ee858d58135ae220d3559fd1a90b6b15d5a03", "r2 index")
    files = defaultdict(dict)
    for line in manifest.decode().splitlines():
        pin, item = line.split("  ")
        key, name = item.split("/")
        path = ARCHIVE / "runs" / item
        need(key.startswith("live-") and path.resolve() == path and sha(path.read_bytes()) == pin,
             "historical file changed "+item)
        files[key][name] = path
    return files


def geometry():
    rig = (ARCHIVE.parent/"auxiliary/idle/robot37.json").read_bytes()
    scene = ROOT/"data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb"
    need(sha(rig)==ROBOT_PIN and sha(scene.read_bytes())==MODEL_PIN and mj.__version__=="3.3.6","rig")
    m = mj.MjModel.from_binary_path(str(scene))
    x = mj.MjData(m)
    names = json.loads(rig)["joint_names"]
    joints = m.actuator_trnid[:29,0]
    need(["robot_1/"+k for k in names] == [m.joint(j).name for j in joints], "axis order")
    cols = m.jnt_qposadr[joints[:15]]
    left,right = (m.body("robot_1/"+s+"_ankle_roll_link").id for s in ("left","right"))

    def distances(q):
        result = []
        for position in q:
            x.qpos[cols] = position
            mj.mj_kinematics(m,x)
            result.append(1000*np.linalg.norm(x.xpos[left]-x.xpos[right]))
        return np.array(result)
    return distances, names[:15]


def spacing(files, events, n, distances, names, details):
    latch = events["fixed stance registered"]
    with np.load(files["arm-trace.npz"], allow_pickle=False) as z:
        a, b = z["rows"], z["lower_rows"]
        need(not z["truncated"] and len(a)==len(b) and n<=len(a)<=n+1 and b.shape[1]==90
             and list(z["columns"][:3]) == ["tick","seq","ns"] and
             list(z["lower_columns"][:2]) == ["q_lower[15]","dq_lower[15]"]
             and np.array_equal(a[:,0], np.arange(1,len(a)+1)) and np.isfinite(b).all(), "lower trace")
    a = a[:n]
    b = b[:n]
    t = a[:,0].astype(int)
    s = distances(b[:,:15])
    delta = s-s[latch-1]

    def section(start, end):
        ok = (t>=start)&(t<=end)
        need(ok.sum()==end-start+1 and ok.sum()>0,"missing trace section")
        at = np.flatnonzero(ok)
        largest = at[np.abs(delta[ok]).argmax()]
        highest = at[s[ok].argmax()]
        lowest = at[s[ok].argmin()]
        velocities = abs(b[ok,15:30])
        row, col = np.unravel_index(velocities.argmax(), velocities.shape)
        return dict(first_tick=start, last_tick=end, ankle_separation_min_mm=s[lowest],
                    min_tick=t[lowest], ankle_separation_max_mm=s[highest], max_tick=t[highest],
                    largest_change_mm=delta[largest], change_tick=t[largest],
                    peak_abs_dq_rad_s=velocities[row,col], peak_axis=names[col], dq_tick=t[at[row]])

    summary = dict(stance_tick=latch, initial_separation_mm=s[latch-1], post_latch=section(latch,n))
    if details:
        start, stop = events["raise"],events["hold"]
        goal = int(a[start-1,5])
        end = start+goal-1
        need(np.array_equal(a[start-1:end,4],np.arange(1,goal+1)) and
             np.all(a[end:stop-1,4]==goal), "raise indices")
        summary["sections"] = dict(before_raise=section(latch,start-1), raise_motion=section(start,end),
                                   last_index_held=section(end+1,stop-1), after_stop=section(stop,n))
        with np.load(files["control-trace.npz"], allow_pickle=False) as z:
            c=z["rows"][:n]
            need(np.array_equal(c[:,:7],a[:,:7]) and list(z["columns"][7:11]) == [
                "measured_left[6]","measured_right[6]","sent_candidate_left[6]","sent_candidate_right[6]"],
                "hand trace pairing")
        summary["max_abs_digit_difference_vs_last_candidate_during_last_index"] = float(
            np.max(abs(c[end:stop-1,7:19]-c[end-1,19:31])))
    return summary


def stop_type(reason):
    if not reason:
        return None
    if "同帧" in reason:
        return "single_frame"
    if any(k in reason for k in ("不可达","joint rate or discontinuity")):
        return "planning"
    if any(k in reason for k in ("腕","手指","wrist")):
        return "wrist_or_finger"
    raise ValueError("unclassified soft stop")


def initial_effort(files):
    """One rejected proposal, no motor output. Compare to archived limits only."""
    rig=json.loads((ARCHIVE.parent/"auxiliary/idle/robot37.json").read_bytes())
    with np.load(files["arm-trace.npz"], allow_pickle=False) as z:
        a,b = z["rows"],z["lower_rows"]
        need(a.shape==(1,92) and b.shape==(1,90) and int(a[0,0])==1
             and list(z["columns"][8:])==[k+"_arm[14]" for k in ("q","dq","tau","target","kp","kd")]
             and list(z["lower_columns"])==[k+"_lower[15]" for k in ("q","dq","tau","target","kp","kd")],
             "first probe layout")
        q,dq,_,target,kp,kd = np.c_[b.reshape(6,15),a[0,8:].reshape(6,14)]
    c=rig["control"]
    need(max(abs(kp-c["stiffness"]))<.001 and max(abs(kd-c["damping"]))<.001, "historical gains")
    estimated=kp*(target-q)-kd*dq
    ratio=abs(estimated)/c["effort_limits"]
    j=int(ratio.argmax())
    return dict(peak_axis=rig["joint_names"][j], estimated_nm=estimated[j], ratio=ratio[j],
                limit_nm=c["effort_limits"][j], delta_rad=target[j]-q[j],
                over_limit_axes=int((ratio>1).sum()))


def review():
    distances, names = geometry()
    rows, counts, stops, rejected, no_output, returns = [], Counter(), Counter(), Counter(), Counter(), Counter()
    for key, files in closed().items():
        def read(name):
            return json.loads(files[name+".json"].read_bytes())
        binding, owner, supervisor = (read(name) for name in ("binding","owner","supervisor"))
        policy = read("policy") if "policy.json" in files else {}
        hard = owner["rejected"]
        accepted = owner["accepted"]
        started = bool(owner["body_position_packets"])
        rc = supervisor["owner_returncode"]
        need(started == (accepted>0) and rc == (3 if hard else 0), "inconsistent ledger")
        returns[str(rc)] += 1
        events = {item["event"]:item["tick"] for item in owner["events"]}
        counts.update(events.keys())
        reason = owner["reason"]
        soft = stop_type(policy.get("soft_stop"))
        if not started:
            no_output[reason]+=1
        elif hard:
            rejected[reason]+=1
        if started and soft:
            stops[soft]+=1
        record = dict(directory=key, state=binding["state_id"], index=binding["index"],
                      binary=binding["binary"], owner_exit=rc, owner_reason=reason, rejected=hard,
                      soft_stop=policy.get("soft_stop"), group=soft, owner_accepted=accepted,
                      policy_accepted=policy.get("accepted"), pending=policy.get("not_yet_acknowledged"),
                      body_position_packets=owner["body_position_packets"], paired_hands=owner.get("paired_hand_packets"),
                      reached_position_output=started, event_ticks=events, max_gap_ms=owner.get("max_gap_ms"),
                      max_tilt_deg=owner.get("max_tilt_deg"), ankle_max_mm_recorded=owner.get("ankle_max_mm"),
                      confirmed_physical_grip=policy.get("confirmed_physical_grip"),
                      action_completed=policy.get("action_completed"))
        if not started and reason=="estimated motor effort over limit":
            record["rejected_first_estimate"]=initial_effort(files)
        if started and policy.get("lower_trace_rows") and "fixed stance registered" in events:
            record["geometry"] = spacing(files,events,accepted,distances,names,binding["state_id"]=="chair20-live-38")
        rows.append(record)
    rows.sort(key=lambda r:(int(r["state"].split("-")[-1]),r["directory"]))
    active = [r for r in rows if r["reached_position_output"]]
    return dict(schema="chair3-r2-historical-contrast/1",folder=str(ARCHIVE.relative_to(ROOT)),
                scope="r2 historical controller only. No extrapolation to 3.0. Encoder FK, no floor or load estimate.",
                starts=len(rows),distinguishable_state_ids=len(set(r["state"] for r in rows)),
                version_indices=len(set(r["index"] for r in rows)),binaries=len(set(r["binary"] for r in rows)),
                events=counts, exits=returns, no_position_output=no_output, with_position_output=len(active),
                policy_stops_after_output=stops, owner_rejections_after_output=rejected,
                both=sum(bool(r["soft_stop"]) and r["rejected"] for r in active),
                either=sum(bool(r["soft_stop"]) or r["rejected"] for r in active),
                observed_grip_confirmations=sum(r["confirmed_physical_grip"] is True for r in rows),
                lower_trace_runs=sum("geometry" in r for r in rows), closed=rows)


if __name__ == "__main__":
    sys.stdout.write(encode(review()))
