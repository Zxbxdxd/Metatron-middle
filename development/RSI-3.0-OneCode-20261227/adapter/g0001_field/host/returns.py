"""Streaming, post-exit reconciliation of the g0001 rig writer's own receipts.
Read-only. This module neither issues nor retries a write or clears any lock.
"""
from pathlib import Path
import csv
import json
import struct
import numpy as np
from policy import ensure,site

TRACE=struct.Struct("<17q87d87f4x12d")
BASIS=1184
BATCH=5712
SLOT=2_500_000
PERIOD=8*SLOT
FEEDBACK="g0001-rig-feedback/1"
RELEASE="g0001-rig-r2/1"
BODY_LIMIT=8_000_000
assert TRACE.size==1280


def rows(path,width):
    ensure(path.is_file() and path.resolve()==path and path.stat().st_size%width==0,
           "incomplete_trace_"+path.name)
    with path.open("rb") as f:
        while data:=f.read(width):
            ensure(len(data)==width,"partial_trace_"+path.name)
            yield data


def check_trace(raw,kind):
    vals=TRACE.unpack(raw)
    k,i,j,phase,index,policy,sensor,tick,ready,mapped,left,right,pose,due,before,after,good=vals[:17]
    ensure(k==kind and i>=0 and j>=0 and phase==index==0 and good in (0,1) and
           sensor>0 and 0<=tick<2**32 and 0<mapped<=ready<=before and
           min(left,right,pose)>0 and max(left,right,pose)<=ready and
           due<=before and (after>=before or after==0) and not (not after and good) and
           np.isfinite(vals[17:]).all(),"rig_trace_invalid")
    wire=np.frombuffer(raw,"<f4",offset=832,count=87).reshape(3,29)
    return vals[:17],wire


def check_request(raw):
    sample=struct.unpack_from("<12q",raw)
    seq,phase,index,n,nonce,expires=struct.unpack_from("<6q",raw,BASIS)
    ensure(sample[0]==seq>0 and sample[-1] in (2,6) and phase==index==n==nonce==expires==0
           and raw[-96:]==bytes(96),"non_rig_proposal")
    values=np.frombuffer(raw,"<f8",offset=BASIS+48,count=696).reshape(8,3,29)
    ensure(np.isfinite(values).all(),"invalid_proposal")
    return sample,values.astype("<f4")


def check_forecasts(out,m,accepted,commits,result):
    path=out/"forecast.csv"
    ensure(path.resolve()==path and path.is_file(),"missing_forecast_record")
    last_seq=m["first_seq"]
    last_count=0
    released=[]
    drops=[]
    with path.open(newline="") as f:
        records=csv.reader(f)
        ensure(next(records)==["seq","complete","source","produced","received","discarded"],"forecast_columns")
        for row in records:
            seq,n,source,produced,received,discarded=map(int,row)
            ensure(seq>last_seq and 1<=n<=len(commits) and n>=last_count and
                   0<source<=produced<=received and commits[n-1]<=produced and
                   discarded in (0,1),"forecast_out_of_order")
            if discarded:
                drops.append((seq,n))
            else:
                ensure(received+2*SLOT+500_000<source+PERIOD,"forecast_expired")
                released.append((seq,n,source))
            last_seq,last_count=seq,n
    started=accepted[1:]
    ensure(len(drops)==m["late_policy_dropped"] and len(started)<=len(released)<=len(started)+1 and
           released[:len(started)]==started,"forecast_dispatch_disagreement")
    if m["body_attempts"] and not m["unknown"]:
        ledger=json.loads((out/"forecast-drops.json").read_bytes())
        ensure([(x["seq"],x["completed"]) for x in ledger["dropped"]]==drops,"forecast_drop_disagreement")
        actor=json.loads((out/"actor.json").read_bytes())
        native=json.loads((out/"minimal.json").read_bytes())
        ensure(actor["complete_cycles"]==native["committed"]==len(commits) and
               native["substeps"]==m["body_returned"]-m["hold_returned"] and
               native["substeps"]//8==native["committed"],"native_history_disagreement")
        result["native_history_verified"]=True
    result.update(discarded_forecasts=len(drops),forecast_sha256=site.fingerprint(path))


def audit(out,m):
    ensure(m.get("release_clock") in (None,FEEDBACK,RELEASE),"unknown_release_clock")
    r2=m.get("release_clock")==RELEASE
    paced=r2 or m.get("release_clock")==FEEDBACK
    ensure(m["schema"]=="g0001-dds-owner/1" and
           m["finger_attempts"]==m["left_returned"]==m["right_returned"]==0 and
           not m["grip_authorized"],"unexpected_hand_output")
    paths=[out/name for name in ("submissions.bin","proposals.bin","damping.bin")]
    result=dict(schema="g0001-rig-audit/1",command_source="g0001 native writer",
           physical_acceptance=None,publisher_delivery_confirmed=False,returned_by_dds=0,
           native_substeps_checked=0,complete_cycles=0,damping_returns=0,unreturned=0,
           late=0,unconfirmed_proposal_prefix=0,max_sensor_age_ns=0,max_write_ns=0,
           trace_digests={},verified=False)
    # Receipts from the single-key rig record the physical key separately
    # from the later, freshly sampled handover. Preserve old receipt formats.
    if "key_S_ns" in m:
        key=m["key_S_ns"]
        if m["operator_S_ns"] or m["body_attempts"]:
            proof=json.loads((out/"permission.json").read_bytes())
            ensure(proof==dict(scope="rig_body_only",mode="operator_confirmed_full_rig",
                               key="S",at_ns=key,prompt_ns=m["prompt_ns"],allow_camera=False,
                               allow_walk=False,allow_hand=False) and
                   0<m["prompt_ns"]<=key<=m["operator_S_ns"]<m["prompt_ns"]+5_000_000_000 and
                   m["operator_S_ns"]-key<8_000_000,"rig_permission_disagreement")
        if m["body_attempts"]:
            ensure(key<=m["first_mapped_ns"]<=m["operator_S_ns"]<=m["first_request_ns"]
                   <=m["first_reply_ns"]<=m["first_ready_ns"]<m["first_deadline_ns"] and
                   m["first_deadline_ns"]<=m["first_mapped_ns"]+PERIOD-2*SLOT,
                   "rig_first_policy_disagreement")
        result.update(operator_key_received=bool(key),handover_confirmed=bool(m["operator_S_ns"]))
    if not any(p.exists() for p in paths):
        ensure(not any(m[k] for k in ("operator_S_ns","body_attempts","body_returned",
              "cycles_complete","damping_attempts","damping_returned")),"missing_writer_evidence")
        result.update(verified=True,status="no_writer_activity")
        return result
    proposals=iter(rows(paths[1],BASIS+BATCH))
    prev_wire=None
    last_basis=last_feedback=0
    count=0
    gap=0
    last=m["operator_S_ns"]
    basis=None
    expected=None
    latest_due=0
    last_tick=None
    first_end=min_gap=max_gap=0
    intervals=[]
    commits=[]
    accepted=[]
    hold_attempts=holds=changed=0
    first_q=None
    max_measured_delta=max_error=0.
    for raw in rows(paths[0],TRACE.size):
        keep=r2 and struct.unpack_from("<q",raw)[0]==3
        head,wire=check_trace(raw,3 if keep else 1)
        _,cycle,sub,_,_,seq,sensor,tick,ready,mapped,left,right,pose,due,before,after,good=head
        if keep:
            ensure(count>0 and not count%8 and cycle==count//8 and sub==holds and
                   seq==last_basis and prev_wire is not None and wire.tobytes()==prev_wire.tobytes(),
                   "hold_not_last_committed_endpoint")
            hold_attempts+=1
        else:
            ensure((cycle,sub)==divmod(count,8),"native_substep_order")
        ensure(sensor>last_feedback and last>0 and
            before>=last and (not latest_due or due==(last if paced else latest_due)+SLOT),
            "rig_trace_order")
        if paced:
            ensure((count or due==m["first_ready_ns"]) and tick!=last_tick and
                   before<due+BODY_LIMIT and before-mapped<SLOT and before-last<PERIOD and
                   before-min(left,right)<40_000_000 and before-pose<120_000_000,
                   "invalid_rig_release")
            last_tick=tick
        if not keep and not sub:
            ensure(seq>last_basis,"reused_policy_frame")
            request=next(proposals,None)
            if request is not None:
                basis,expected=check_request(request)
                ensure(basis[0]==seq and basis[6]<=before,"proposal_basis")
                if r2:
                    accepted.append((seq,cycle,basis[5]))
                if not count and "key_S_ns" in m:
                    ensure(seq==m["first_seq"] and basis[5]==m["first_mapped_ns"] and
                           m["first_ready_ns"]<=before and after==m["first_write_return_ns"] and
                           (not good or after-m["key_S_ns"]<PERIOD),"rig_first_write_disagreement")
            else:
                # The two fixed latency rows can have been sent before a lost
                # reply. Preserve them, but never attribute a new policy target.
                basis=expected=None
            last_basis=seq
        ensure(seq==last_basis,"wrong_cycle")
        if keep:
            ensure(expected is not None and np.array_equal(wire,expected[-1]),"hold_endpoint_changed")
        elif expected is not None:
            ensure(wire.tobytes()==expected[sub].tobytes(),"proposal_wire_mismatch")
        else:
            ensure(not r2 and prev_wire is not None and sub<2,"missing_policy_return")
            result["unconfirmed_proposal_prefix"]+=1
        if prev_wire is not None and sub<2:
            ensure(wire.tobytes()==prev_wire.tobytes(),"altered_latency_channel")
        if r2:
            measured=np.frombuffer(raw,"<f8",count=29,offset=136)
            if first_q is None:first_q=measured.copy()
            max_measured_delta=max(max_measured_delta,float(np.max(np.abs(measured-first_q))))
            max_error=max(max_error,float(np.max(np.abs(measured-wire[0]))))
            if good and not keep and sub>=2 and not changed and not np.array_equal(wire[0],expected[0,0]):
                changed=after
            if good and commits:
                ensure(after-commits[-1]<3*PERIOD,"policy_heartbeat_lost")
        if after:
            if keep:holds+=1
            result["returned_by_dds"]+=1
            result["max_sensor_age_ns"]=max(result["max_sensor_age_ns"],after-mapped)
            result["max_write_ns"]=max(result["max_write_ns"],after-before)
            gap=max(gap,after-last)
            if not count:
                first_end=after
            else:
                max_gap=max(max_gap,after-last)
                min_gap=min(min_gap or after-last,after-last)
                if r2:intervals.append(after-last)
            if good:
                limit=min(due+BODY_LIMIT,max(due,ready)+SLOT) if paced else due+SLOT
                ensure(after<limit and after-mapped<SLOT and after-last<PERIOD and
                       after-min(left,right)<40_000_000 and after-pose<120_000_000 and
                       (keep or basis is None or (after-min(basis[7:9])<40_000_000 and after-basis[9]<120_000_000
                         and (sub!=2 or after-basis[5]<PERIOD))),"invalid_successful_write_time")
            else:
                result["late"]+=1
            last=after
        else:
            result["unreturned"]+=1
        if not keep and sub==7 and good:
            result["complete_cycles"]+=1
            if r2:commits.append(after)
        if not keep and expected is not None:
            result["native_substeps_checked"]+=1
        latest_due=due
        last_feedback=sensor
        prev_wire=wire
        if not keep:count+=1
    # One proposed frame can be rejected by a guard before its first write.
    remaining=next(proposals,None)
    if remaining is not None:
        b,_=check_request(remaining)
        ensure(count%8==0 and b[0]>last_basis and next(proposals,None) is None,"extra_proposals")
    result["unsubmitted_proposals"]=int(remaining is not None)
    ensure(count+hold_attempts==m["body_attempts"] and result["returned_by_dds"]==m["body_returned"]
           and result["complete_cycles"]==m["cycles_complete"] and gap==m["submission_gap_max_ns"]
           and (m["unknown"] or not (result["late"] or result["unreturned"])),"body_receipt_disagreement")
    if paced:
        ensure(max_gap==m["write_gap_max_ns"] and min_gap==m["write_gap_min_ns"] and
               (not result["returned_by_dds"] or last==m["last_write_return_ns"]),"release_clock_disagreement")
        span=last-first_end if first_end else 0
        result.update(release_clock=m["release_clock"],actual_write_min_gap_ns=min_gap,actual_write_max_gap_ns=max_gap,
                      body_return_span_ns=span,
                      measured_return_hz=(result["returned_by_dds"]-1)*1e9/span if span else None)
    if r2:
        ensure(holds==m["hold_returned"] and hold_attempts==m["hold_attempts"] and
               changed==m["first_changed_ns"] and
               (commits[0] if commits else 0)==m["first_cycle_ns"] and
               (commits[-1] if commits else 0)==m["last_cycle_ns"] and
               (accepted[len(commits)-1][0] if commits else 0)==m["last_committed_seq"] and
               max((b-a for a,b in zip(commits,commits[1:])),default=0)==m["policy_gap_max_ns"],
               "s0_summary_disagreement")
        check_forecasts(out,m,accepted,commits,result)
        result.update(hold_packets=holds,first_changed_ns=changed,partial_steps=count%8,
            measured_cycle_hz=((len(commits)-1)*1e9/(commits[-1]-commits[0])) if len(commits)>1 else None,
            return_gap_ms_p50_p95_p99=(np.percentile(intervals,[50,95,99])/1e6).tolist() if intervals else [],
            measured_q_peak_from_start_rad=max_measured_delta,peak_same_sample_target_error_rad=max_error)
    damp_count=0
    for raw in rows(paths[2],TRACE.size):
        h,wire=check_trace(raw,2)
        ensure(h[2]==damp_count and h[5]==0 and not np.any(wire[:2]) and np.all(wire[2]==8.) and
               h[14]>=last and h[16]==int(h[15]>0),"unexpected_damping")
        if h[15]:
            last=h[15]
            result["damping_returns"]+=1
        damp_count+=1
    ensure(damp_count==m["damping_attempts"] and result["damping_returns"]==m["damping_returned"],
           "damping_receipt_disagreement")
    result["trace_digests"]={p.name:site.fingerprint(p) for p in paths}
    result.update(verified=True,status="writer_receipts_only",maximum_submission_gap_ns=gap)
    return result

