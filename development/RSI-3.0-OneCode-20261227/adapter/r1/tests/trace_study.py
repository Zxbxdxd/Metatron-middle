"""Archived timing replay. No policy or device is instantiated; no action payloads are exported."""
from pathlib import Path
import hashlib
import json
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import receipt_report as review

RUNS=("6bvqzpdx","c4aiqyof","wzb5d6xd","11dcwzhu","kli4qvxx","ao5s78k3","43mv2yd_","07c6in6t")
WIRE=np.dtype([("t","<i8",13),("payload","V1104")])
POLICY=np.dtype([("t","<i8",7),("payload","V928")])
assert WIRE.itemsize==1208 and POLICY.itemsize==984


def stats(ns):
    v=np.array(ns,dtype=float)/1.e6
    if not len(v):return {}
    return {k:round(float(x),6) for k,x in zip(("min","p50","p95","p99","p999","max"),
                                               np.percentile(v,[0,50,95,99,99.9,100]))}


def one(name):
    folder=review.locate(name)
    report=review.analyze(folder)
    actual=review.load(folder,"native.json")
    task=review.load(folder,"task.json")
    h=np.fromfile(folder/"writes.bin",WIRE)["t"]
    h=h[h[:,0]!=3]
    pol=np.fromfile(folder/"policy.bin",POLICY)["t"]
    m=h[:,0]==1
    assert len(h)==actual["body_attempts"] and np.sum(m)==actual["accepted"]==np.sum(pol[:,6]==2)
    assert actual["history_commits"]==actual["accepted"] and np.all(h[:,12]==1)
    # Independent, original-prefix decision comparison, never invent a subsequent receipt.
    starts=h[:,10]
    gaps=np.r_[0,np.diff(h[:,11])]
    prior=np.r_[actual["key_S_ns"],h[:-1,11]]
    pulse=np.maximum.accumulate(np.where(m,h[:,11],0))
    pulse=np.r_[0,pulse[:-1]]
    stop=np.minimum(prior+20_000_000,np.where(pulse>0,pulse+60_000_000,prior+20_000_000))
    deadline=np.minimum.reduce([h[:,5]+8_000_000,h[:,7]+40_000_000,h[:,8]+40_000_000,
                                h[:,9]+100_000_000,stop])
    slack=deadline-starts
    risk_at=np.maximum.accumulate(np.where(gaps>=8_000_000,h[:,11],0))
    recovery=starts-np.r_[0,risk_at[:-1]]<60_000_000
    due=prior+2_500_000
    room=np.where(recovery,6_000_000,3_000_000)
    def prefer(t):
        queued=(t-np.r_[0,risk_at[:-1]]<1_000_000_000)&(h[:,6]<due)&(t-h[:,6]>=500_000)
        return (~m)&(t>=due)&(t-prior<5_000_000)&(stop-t>10_500_000)&(queued|(deadline-t<room))
    prefer_late=prefer(starts)
    prefer_early=prefer(np.maximum(due,h[:,6]))
    elapsed=h[:,11]-starts
    info=dict(run=name,reason=actual["reason"],writes=len(h),confirmed_policy=int(sum(m)),holds=actual["hold_packets"],
              hold_checks=int(sum(~m)),duration_ms=stats(elapsed),age_at_start_ms=stats(starts-h[:,5]),
              call_over_2500us=int(sum(elapsed>=2_500_000)),call_over_5000us=int(sum(elapsed>=5_000_000)),
              response_ms=stats(pol[:,4]-pol[:,2]),observed_send_interval_ms=stats(gaps[1:]),
              deferred_if_tested_at_original_begin=int(prefer_late.sum()),
              lower_than_slot_plus_reserve=int(np.sum((~m)&(slack<3_000_000))),
              held_prefix_permitted_elsewhere=False,requested_keys=task["motion_keys_ns"],
              source_sha256=review.digest(folder/"receipt.json"))
    intervals=h[m,5][100:]-h[m,5][:-100]
    info["arbitrary_100_intervals"]=dict(count=len(intervals),below_2s=int(sum(intervals<2_000_000_000)),
                                        duration_ms=stats(intervals))
    if report.get("delivery_unknown"):
        info["last"]=dict(report["delivery_unknown"],would_delay_at_begin=bool(prefer_late[-1]),
            would_delay_at_earliest=bool(prefer_early[-1]),recent_long_gap=bool(recovery[-1]),
            already_waiting_ms=float(starts[-1]-h[-1,6])/1e6)
    return info


def loop(folder):
    measurements={}
    for role in ["base","perf","any"]:
        files=sorted(folder.glob("latency-ab-"+role+"-*.csv"))
        if not files:continue
        observations=np.vstack([np.loadtxt(p,dtype="i8",delimiter=",",skiprows=1) for p in files])
        elapsed=observations[:,1]-observations[:,0]
        measurements[role]=dict(n=len(observations),elapsed_ms=stats(elapsed),
            wake_lag_ms=stats(observations[:,3]),wake_over_2500us=int(sum(observations[:,3]>2_500_000)),
            call_over_500us=int(sum(elapsed>500_000)),call_over_2500us=int(sum(elapsed>2_500_000)),
            hashes={p.name:review.digest(p) for p in files})
    return measurements


def check(folder):
    cases=[one(k) for k in RUNS]
    unknown=[case for case in cases if "last" in case]
    assert [case["run"] for case in unknown]==["11dcwzhu","07c6in6t"]
    assert all(case["last"]["delivery_unknown"] and not case["last"]["committed"] and
               case["last"]["kind"]==2 and case["last"]["would_delay_at_begin"] and
               case["last"]["would_delay_at_earliest"] for case in unknown)
    return dict(scope="offline_original_timestamps_only",hardware_connected=False,real_writes=0,
        note="Decisions at recorded opportunities with the original prefix. Not a prediction of hardware success. 100-interval windows overlap and are not completed O or A holds.",
        totals={k:sum(v[k] for v in cases) for k in ("writes","confirmed_policy","holds","hold_checks",
            "call_over_2500us","call_over_5000us","deferred_if_tested_at_original_begin")},
        policy_intervals={k:sum(v["arbitrary_100_intervals"][k] for v in cases) for k in ("count","below_2s")},
        archived=cases,local_synthetic_no_hardware=loop(folder))

if __name__=="__main__":
    d=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parent.parent/"evidence"
    print(json.dumps(check(d),indent=2,allow_nan=False))

