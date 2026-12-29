"""Bounded g0001 receiver diagnostic. Evaluate on the original time line, never close a control loop."""
import subprocess as sp
import time
import numpy as np
from preflight import HERE,site,ensure,d
from feedback import read

BIN=HERE/"bin/timed"
AFFINITY_SHA="dd48829cea2d96d6185fa4cb8f5411b771ba30bcec3fddec5da12fdab293c4e5"
SHA="af559b987e0bac703c99669fc9bbd535e98029d97f682c738f28f374186559d9"
RESERVE=500_000
COUNT=2400
PERIOD=d.BODY_PERIOD


def verify():
    ensure(BIN.resolve(strict=True)==BIN and site.fingerprint(BIN)==SHA and
           site.fingerprint(HERE/"timed.cpp")=="37ebf3ccc0150954e949992431e1ac90f7696374289339bf996438210ec74fab",
           "receiver_digest_mismatch")
    ensure(not any(k in BIN.read_bytes() for k in
               (b"dds_create_writer",b"dds_write",b"DataWriter",b"LowCmd",b"MotionSwitcher",
                b"rt/arm_sdk",b"rt/lowcmd",b"/cmd")) and site.command([BIN,"--check"])[0]==0,
           "unexpected_sender")


def states(fd,out,ready):
    verify()
    ready.wait(timeout=2.0)
    start=time.monotonic_ns()
    with (out/"states.txt").open("xb") as states_file,(out/"receiver.log").open("xb") as err,(
            out/"slots.log").open("xb") as slots:
        result=sp.run([BIN,"--observe-timing",str(fd),str(slots.fileno())],stdin=sp.DEVNULL,
           stdout=states_file,stderr=err,env=site.ENV,timeout=17,pass_fds=(fd,slots.fileno()))
    end=time.monotonic_ns()
    lanes=site.diagnose.parse((out/"states.txt").read_bytes(),start,end)
    complete=all(lanes.values())
    status=(out/"receiver.log").read_bytes()
    ensure((result.returncode==0 and complete and not status) or
           (result.returncode==1 and not complete and status==b"incomplete stream discovery\n"),
           "timed_receiver_failed")
    return lanes,dict(start_ns=start,end_ns=end,complete=complete,reader_exit=result.returncode,
                    slots_sha256=site.fingerprint(out/"slots.log"),receiver_sha256=SHA)


def parse(raw):
    sources={key:{} for key in "BLR"}
    attempts=[]
    best={}
    last={}
    for line in raw.splitlines():
        fields=line.split()
        if fields[0]=="S":
            code=fields[1]
            stamp,callback,available,mapped,changed=map(int,fields[2:])
            ensure(code in sources and changed in (0,1) and 0<mapped<=callback<=available,
                   "state_timing_bounds")
            ensure(stamp>last.get(code,0),"stamp_order")
            best[code]=min(best.get(code,callback-stamp),callback-stamp)
            ensure(mapped==stamp+best[code],"clock_replay")
            last[code]=stamp
            sources[code][stamp]=(available,mapped,changed,callback)
        else:
            ensure(fields[0]=="T" and len(fields)==9,"slot_layout")
            attempts.append(tuple(map(int,fields[1:])))
    return sources,attempts


def audit(out,snap):
    cap=snap["capture"]
    record=out/"slots.log"
    ensure(cap["complete"] and record.resolve()==record and cap["receiver_sha256"] in (SHA,AFFINITY_SHA) and
           site.fingerprint(record)==cap["slots_sha256"],"timing_record_changed")
    if cap["receiver_sha256"]==AFFINITY_SHA:
        ensure(site.fingerprint(out/"cpu.json")==cap["cpu_sha256"],"timing_layout_drift")
    sources,attempts=parse(record.read_text())
    ensure(len(attempts)==COUNT,"clock_window_incomplete")
    raw=site.diagnose.parse((out/"states.txt").read_bytes(),cap["start_ns"],cap["end_ns"])
    for name,seq in raw.items():
        ensure(len(seq)==len(sources[name]),"reader_coverage")
        prior=None
        for row,(stamp,(arrival,_,advanced,_)) in zip(seq,sources[name].items(),strict=True):
            ensure(stamp==int(row[2]) and arrival==int(row[1]),"raw_time_pair")
            if name=="B":
                ensure(int(advanced)==int(row[5]!=prior),"tick_flag")
                prior=row[5]
            else:ensure(advanced==1,"hand_flag")
    history=read(out,snap)
    poses=history["history"]["vio"]
    taps=np.asarray(list(sources["B"].values()),np.int64)
    first=used=paired=recovered=late=0
    last=-1
    misses=[]
    worst=gap=0
    waits=[]
    max_age=np.zeros(4)
    initial=attempts[0][0]
    pose_ok=not snap["vio"]["issues"] and snap["pairing"]["full"]
    for i,(due,seen,done,b,l,r,ok,valid) in enumerate(attempts):
        ensure(due==initial+i*PERIOD and cap["start_ns"]<=due<=seen<=done<=cap["end_ns"] and
               ok in (0,1) and valid in (0,1),"slot_order")
        first+=ok
        late+=int(seen>due+PERIOD-RESERVE)
        if valid:
            ensure(b>last and done<=due+PERIOD-RESERVE,"late_or_reused_body")
            last=b
            for j,(lane,k) in enumerate(zip("BLR",(b,l,r))):
                available,mapped,changed,_=sources[lane][k]
                limit=PERIOD if j==0 else d.HAND_LIMIT
                ensure(changed and available<=done and 0<=done-mapped<limit,"invalid_state_age")
                max_age[j]=max(max_age[j],done-mapped)
            used+=1
            recovered+=int(not ok)
            waits.append(done-due)
            j=int(np.searchsorted(poses[:,0],done,side="right")-1)
            if j>=0 and pose_ok and 0<=done-poses[j,1]<d.POSE_LIMIT:
                max_age[3]=max(max_age[3],done-poses[j,1])
                paired+=1
                gap=0
                continue
        else:
            ensure(b==l==r==-1,"invalid_slot_state")
        misses.append(i+1)
        gap+=1
        worst=max(worst,gap)
    return dict(schema="g0001-input-deadlines/1",receiver=SHA,slots=COUNT,duration_s=6.0,
         reference_period_ms=PERIOD/1e6,reserved_ms=RESERVE/1e6,
         body_hand_at_first_poll=first,body_hand_within_slot=used,recovered_before_reserve=recovered,
         body_hand_not_ready=COUNT-used,late_first_checks=late,paired_vio_after_collection=paired,
         missing_slots=misses,longest_unavailable_slots=worst,
         callback_gap_max_ms=float(np.max(np.diff(taps[:,3]))/1e6),
         callback_to_ready_peak_ms=float(np.max(taps[:,0]-taps[:,3])/1e6),
         wait_peak_ms=max(waits,default=0)/1e6,
         peak_age_lower_bound_ms=dict(zip(("body","left","right","vio"),(max_age/1e6).tolist())),
         firmware_skipped_ticks=snap["streams"]["body"]["skipped_ticks"],
         command_monitor_window_s=snap["coverage"]["overlap_s"],
         scope="live body and hand sampler, causal offline VIO join; excludes inference, submission and acknowledgements",
         task_accepted=None,action_qualified=False,physical_commands=0)

