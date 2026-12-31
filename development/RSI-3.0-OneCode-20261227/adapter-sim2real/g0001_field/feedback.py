"""Causal g0001 input review on raw reader records. Never substitute a missing lane or physical state."""
from pathlib import Path
import json
import numpy as np
from preflight import site, d, ensure, ROOT
from diagnostic import TASK

STATES = ("body","left","right","vio")
LIMITS = {"body":d.BODY_PERIOD, "left":d.HAND_LIMIT,"right":d.HAND_LIMIT,"vio":d.POSE_LIMIT}
SOURCES = ("states.txt","pose.txt","receiver.log")


def read(out,snapshot):
    files=snapshot["files"]
    ensure("states.txt" in files and "pose.txt" in files and set(files)<=set(SOURCES),"incomplete_input_stream")
    for name,digest in files.items():
        file=out/name
        ensure(file.resolve(strict=True)==file and site.fingerprint(file)==digest,"input_changed_"+name)
    c=snapshot["capture"]
    lanes=site.diagnose.parse((out/"states.txt").read_bytes(), c["start_ns"],c["end_ns"])
    errors=[]
    for code,values in lanes.items():
        name=site.diagnose.SIDE[code]
        stat=site.diagnose.analyze(code,values)
        ensure(json.loads(site.diagnose.encode(stat))==json.loads(site.diagnose.encode(snapshot["streams"][name])),
               "state_replay_differs_"+name)
        errors.extend(name+"_"+k for k in stat["issues"] if k not in (
            "dequeue_gap_over_2.5ms_reference","tick_gap"))
    raw=[(int(a),b) for a,b in (row.split(" ",1) for row in (out/"pose.txt").read_text().splitlines())]
    stat,vi=d.poses(raw,None)
    orig=snapshot["vio"]
    excluded=set()
    if "vio_alignment" in snapshot:
        from vio_alignment import startup_exclusions
        details=startup_exclusions(raw,stat,vi)
        ensure(details and details==snapshot["vio_alignment"],"startup_exclusion_mismatch")
        excluded={x["line"] for x in details["excluded"]}
        stat=dict(stat,issues=[])
    ensure(all(val==orig[k] for k,val in stat.items() if k!="issues") and
           set(stat["issues"])<=set(orig["issues"]),"pose_replay_differs")
    ensure(snapshot["pairing"]==d.pairing(lanes,vi),"pairing_replay_differs")
    errors.extend("vio_"+k for k in orig["issues"])
    # A repeated pose is not a new measurement. Do not pick a later version of a duplicate.
    unique=[]
    last=None
    for line,(recv,row) in enumerate(raw,1):
        fields=row.split()
        if fields[1]!=last and line not in excluded:
            unique.append((recv,list(map(float,fields[4:]))))
            last=fields[1]
    if not orig["issues"]:
        ensure(len(unique)==len(vi) and all(u[0]==v[0] for u,v in zip(unique,vi)),"ambiguous_vio")
    body=lanes["B"]
    ensure(len(body)>1,"body_missing")
    t,s,tick=np.asarray([[int(row[j]) for j in (1,2,5)] for row in body],np.int64).T
    delta=(np.diff(tick)+2**31)%2**32-2**31
    ensure(not any(k.startswith("body_") for k in errors) and np.all(delta>=0) and
           np.all(np.diff(s)>0) and all(r[8]==r[9] for r in body),"body_source_or_crc")
    b=np.asarray([r[10:] for r in body],float)
    imu=b[:,:7]
    ensure(np.isfinite(b).all() and np.max(abs(np.linalg.norm(imu[:,:4],axis=1)-1))<=.01,"imu_invalid")
    qv=b[:,7:].reshape(len(b),29,4)
    # Estimate age relative to the best offset seen so far. This is a LOWER bound, not absolute latency.
    lag=(t-s)-np.minimum.accumulate(t-s)
    keep=np.r_[True,delta>0]
    est=t-lag
    ensure(np.all(np.diff(est)>=0),"source_clock_regression")
    history={"body":np.column_stack((t[keep],est[keep])),
             "vio":np.array(vi,dtype=np.int64).reshape(-1,2)}
    hands={}
    for code in ("L","R"):
        name=site.diagnose.SIDE[code]
        history[name]=np.asarray(d.hand_times(lanes[code]),np.int64).reshape(-1,2)
        hands[name]=np.asarray([r[5:] for r in lanes[code]],float).reshape(-1,6,4)
    return dict(history=history,imu=imu[keep],qv=qv[keep],hands=hands,tick=tick[keep],
                source=s[keep],pose_values=None if orig["issues"] else np.asarray([v[1] for v in unique]),
                errors=errors,delivery=delivery(t,s,lag),tick_gaps=int(np.sum(delta>1)))


def delivery(t,s,lag):
    gaps=np.flatnonzero(np.diff(t)>d.BODY_PERIOD)
    i=int(np.argmax(np.diff(t)))
    return dict(source_over_2_5_ms=int(sum(np.diff(s)>d.BODY_PERIOD)),
                read_over_2_5_ms=len(gaps),source_max_ms=float(np.max(np.diff(s))/1e6),
                read_max_ms=float((t[i+1]-t[i])/1e6),
                corresponding_source_gap_ms=float((s[i+1]-s[i])/1e6),
                same_batch_pairs=int(sum(np.diff(t)==0)),delay_lower_peak_ms=float(lag.max()/1e6))


def sample(history,due):
    """Last arrived only. Nothing is read at t+epsilon. A missing stream stays missing."""
    indexes={}
    valid={}
    ages={}
    for key in STATES:
        arr=history[key]
        if not len(arr):
            indexes[key]=np.full(len(due),-1,dtype=np.int64)
            valid[key]=np.zeros(len(due),bool)
            ages[key]=None
            continue
        ensure(np.all(np.diff(arr[:,0])>=0) and np.all(arr[:,1]<=arr[:,0]),"noncausal_"+key)
        idx=np.searchsorted(arr[:,0],due,side="right")-1
        present=idx>=0
        age=np.zeros(len(idx),np.int64)
        age[present]=due[present]-arr[idx[present],1]
        valid[key]=present & (age>=0) & (age<LIMITS[key])
        ages[key]=age
        indexes[key]=idx
    return indexes,valid,ages


def schedule(series,period):
    b=series["history"]["body"]
    count=int((b[-1,0]-b[0,0])//period)
    ensure(count>0,"short_stream")
    due=b[0,0]+np.arange(1,count+1,dtype=np.int64)*period
    indexes,ok,ages=sample(series["history"],due)
    body_idx=indexes["body"]
    # The native transport must advance on real ticks. Never count a repeated read as a fresh tick.
    ok["body"] &= np.r_[True,np.diff(body_idx)>0]
    paired=np.logical_and.reduce([ok[k] for k in STATES])
    if series["errors"]:
        paired[:]=False
    best=streak=0
    for fresh in ok["body"]:
        streak=0 if fresh else streak+1
        best=max(streak,best)
    return dict(hz=10**9//period,slots=count,body_candidates=int(ok["body"].sum()),
                body_unavailable=int(sum(~ok["body"])),consecutive_body_misses=best,
                age_lower_peak_ms=float(ages["body"].max()/1e6),
                missing_or_stale={k:int(sum(~ok[k])) for k in STATES},
                paired_candidates=int(paired.sum()),missing_body_slots=(np.flatnonzero(~ok["body"])+1).tolist()
                ),(due,indexes,ok,paired)


def summarize(series):
    report={}
    for period in (20_000_000,d.BODY_PERIOD):
        stat,_=schedule(series,period)
        report[str(stat["hz"])]=stat
    cfg=json.loads((site.METATRON/"robot37.json").read_bytes())
    qv=series["qv"]
    worst=int(np.max(np.abs(qv[:,:,1]),axis=0).argmax())
    return dict(schema="g0001-sensor-review/1",task=TASK,
                basis="fixed phase from first body arrival, distinct ticks, causal arrival and relative-age lower bounds",
                delivery=series["delivery"],body_axes=qv.shape[1],tick_jumps=series["tick_gaps"],
                advancing_ticks=len(qv),peak_speed_joint=cfg["joint_names"][worst],
                peak_abs_speed_rad_s=float(np.max(np.abs(qv[:,:,1]))),
                hands={side:dict(samples=len(values),axes=6 if len(values) else None)
                       for side,values in series["hands"].items()},
                unavailable=series["errors"],scheduled=report,foot_load_N=None,stationary_ready=None,
                timing_qualified=False,physical_commands=0,closed_loop=False,task_success=None)

