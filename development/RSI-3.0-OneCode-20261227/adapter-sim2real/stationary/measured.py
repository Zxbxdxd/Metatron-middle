"""Offline reconstruction of the separate field windows. No objects, frames, RPC or motor I/O."""
from __future__ import annotations

import json
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE/"ready3"))
import decision
import diagnose
from diagnose import ROOT, need, sha, encode

FULL = ROOT / "data/hardware/chair3-preflight-dllz9xnz"
COUNTER = ROOT / "data/hardware/chair3-preflight-a7sfb74h"


def read_pin(path, pin):
    data = path.read_bytes()
    need(sha(data) == pin, "evidence drift " + path.name)
    return json.loads(data)


def reconstruct():
    rec = read_pin(FULL/"receipt.json", "709f856592a955a0f37a13417139aec273e0c5878597d10852951e96acb82de0")
    snap = rec["snapshot"]
    for name, pin in snap["files"].items():
        need(sha((FULL/name).read_bytes()) == pin, "raw evidence changed")
    need(rec["exit"] == 3 and rec["mode"] == "probe" and not rec["control_acquired"]
         and not any(rec[k] for k in ("physical_commands","captures","mode_changes","service_restarts"))
         and not rec["hardware_ready"] and not rec["motion_authorized"], "field scope")
    c = snap["capture"]
    lanes = diagnose.parse((FULL/"states.txt").read_bytes(), c["start_ns"], c["end_ns"])
    raw = [(int(a),b) for a,b in (r.split(" ",1) for r in (FULL/"pose.txt").read_text().splitlines())]
    stats, pose = decision.poses(raw, None)
    need(stats == snap["vio"] and len(raw)==len(pose) and not stats["issues"], "VIO replay differs")
    pairing = decision.pairing(lanes, pose)
    need(pairing == snap["pairing"] and pairing["full"], "pairing changed")
    for side, rows in lanes.items():
        r = diagnose.analyze(side,rows)
        ref = snap["streams"][diagnose.SIDE[side]]
        for key in ("rows","channels","issues","publisher_conflict_rows","flagged_rows"):
            need(r[key]==ref[key], "stream review differs")
        need(r["dequeue"]["max_ms"]==ref["dequeue"]["max_ms"], "dequeue mismatch")
    b = lanes["B"]
    a, s, tick = np.array([[int(row[i]) for i in (1,2,5)] for row in b], np.int64).T
    need(np.all(np.diff(tick)>=0) and np.all(np.diff(s)>0) and all(row[8]==row[9] for row in b), "body validity")
    keep = np.r_[True, np.diff(tick)>0]
    lag = a-s-np.minimum.accumulate(a-s)
    jumps = [dict(before=tick[i], after=tick[i+1], gap_at_source_ms=(s[i+1]-s[i])/1e6,
                  gap_at_receive_ms=(a[i+1]-a[i])/1e6) for i in np.where(np.diff(tick)>1)[0]]
    t = a[keep]
    est = t-lag[keep]
    # Same dequeue instant at startup can produce equal estimates. Keep the
    # source ordering and let side="right" select the last available row.
    need(np.all(np.diff(est)>=0), "body source mapping regressed")
    body = np.array([r[10:] for r in b], dtype=np.float64)[keep]
    qv = body[:,7:].reshape(len(body),29,4)
    pose_t = np.array(pose, np.int64)
    pose_value = np.array([line.split()[4:] for _, line in raw], np.float64)
    hist = [np.array(decision.hand_times(lanes[k]), np.int64) for k in ("L","R")] + [pose_t]
    paired = [np.searchsorted(x[:,0], t, side="right") - 1 for x in hist]
    need(all(i.min()>=0 for i in paired), "no causal sample")
    cutoffs = [decision.HAND_LIMIT, decision.HAND_LIMIT, decision.POSE_LIMIT]
    latest = [x[i,1]+age for x,i,age in zip(hist, paired, cutoffs)]
    expiry = np.minimum.reduce([est+decision.BODY_PERIOD,*latest])
    n = (t[-1]-t[0])//decision.BODY_PERIOD-2
    bound = diagnose.phase_bound.sweep(t, expiry, int(t[0]+decision.BODY_PERIOD), 0, int(n))
    slots = {}
    for period in (decision.BODY_PERIOD,20_000_000):
        due = t[0]+np.arange(1,6_000_000_000//period+1)*period
        i = np.searchsorted(t,due,side="right")-1
        usable = due<expiry[i]
        need(np.all(t[i]<=due) and due[-1] <= t[-1], "acausal input")
        slots[str(10**9//period)] = dict(checks=len(due), at_start_valid=int(sum(usable)),
                                        at_start_unavailable=int(sum(~usable)),
                                        max_body_age_lower_ms=(due-est[i]).max()/1e6,
                                        distinct_samples=len(np.unique(i)),
                                        unusable_slots_one_based=(np.flatnonzero(~usable)+1).tolist())
    return dict(snapshot=snap, t=t, estimate=est, tick=tick[keep], imu=body[:,:7], qv=qv,
                p=pose_t, pose_value=pose_value, paired_vio=paired[-1], jumps=jumps, slots=slots,
                phase_bound=bound, test_rows=i[usable], test_slots=np.flatnonzero(usable)+1)


def review():
    a = reconstruct()
    b = read_pin(COUNTER/"traffic.json","65339a66265ea5076d587bdb4bbca79e862c902c8468fa116e5ad56433887c1c")
    need(b["duration_s"] == 5 and b["physical_commands"] == b["samples_retained"] == 0
         and not b["acquired"] and not b["hardware_ready"] and b["started"]>a["snapshot"]["ended"],
         "independent count scope")
    prior = read_pin(HERE/"hand-link-01.json","e21503452b1c3de71d5d8fb092f39465597766287311f60d43a780b32bfe0826")["status"]
    later = read_pin(HERE/"hand-link-02.json","dbe571306a0402696835e19423145502954ddbb4e5d2e23aa3181c1d66963e32")["status"]
    need(prior["service"]["MainPID"] != later["service"]["MainPID"] == a["snapshot"]["onboard"]["service"]["MainPID"]
         and prior["status_topics"]["left"]["samples"]==0
         and all(later["status_topics"][k]["sources"]==1 for k in ("left","right")), "service change")
    f = diagnose.review()["windows"][-1]
    txt = (ROOT/f["folder"]/"states.txt").read_text()
    rows = [x.split() for x in txt.splitlines() if x.startswith("B ")]
    x = np.array([r[17:] for r in rows],float).reshape(-1,29,4)
    time = np.array([int(r[1]) for r in rows],np.int64)
    after = (time-time[0]) >= 3_000_000_000
    names = json.loads((ROOT/"data/hardware/put_cup-20261217/metatron/robot37.json").read_bytes())["joint_names"]
    axis = np.argmax(np.ptp(x[:,:,0],axis=0))
    return dict(schema="chair3-timing-reconstruction/1", first_full_exit=3,
                observed_blockers=a["snapshot"]["decision"]["blockers"], tick_skips=a["jumps"],
                slots=a["slots"], phase_bound_with_relative_queue=a["phase_bound"],
                offline_scope="fixed-phase previous arrivals, no interpolation, no waiting for future samples",
                command_count_later=b["counts"], concurrent_with_first_probe=False, field_exclusive=None,
                onboard_before=prior["status_topics"], onboard_after=later["status_topics"],
                operator_adjusted_arm=dict(folder=f["folder"], axis=names[axis],
                    range_deg=np.ptp(x[:,axis,0])*180/np.pi, peak_rad_s=abs(x[:,axis,1]).max(),
                    confirmed_manual=True, excluded_first_s=3, remaining_max_dq=abs(x[after,:,1]).max()),
                hardware_ready=False, physical_commands=0)


if __name__=="__main__":
    sys.stdout.write(encode(review()))
