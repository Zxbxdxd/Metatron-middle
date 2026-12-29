"""Local GPU/IPC test using fixed geometry and *synthetic* DDS acknowledgements.
No field entry point, direction socket, DDS participant, robot or camera. No body
or hand commands are saved. No simulation step and no task-success judgement.
"""
from pathlib import Path
import sys
import os
import tempfile
import gc
import struct
import time
import json
import hashlib
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cases import (assets,bindings,robot_case,provision,synthetic_receipt,real,
                   np,taskport,grip_lane,site,HERE,digest)
from policy import Owner,Engine,ensure,clock
from slot_audit import stats


def exercise(engine,bundle,plan,public,s,stop_at):
    lane=grip_lane.NativeLane(Owner(bundle,engine))
    def tick(i):
        t=s["ns"]+i*20_000_000
        return dict(s,seq=s["seq"]+i,mapped=t,ns=t)
    owner=lane.owner
    serial=engine.used
    barrier=lane.propose(tick(0))
    ensure(lane.receive(synthetic_receipt(barrier)),"initial_hold")
    c=provision(plan,public)
    lane.queue(c)
    bridge=lane.propose(tick(1))
    ensure(lane.cursor is None and lane.queued is c and np.all(owner.pending[3:]==owner.pending[-1]),
           "queued_during_hold")
    ensure(lane.receive(synthetic_receipt(bridge,count=4)),"holding_prefix")
    lane.precompute(tick(2))
    ensure(not sum(c.counts) and lane.cursor is None and owner.cursor==1,"premature_handoff")
    ensure(lane.receive(synthetic_receipt(bridge)) and lane.cursor is c and lane.queued is None,"queued_approval")
    summary=hashlib.sha256()
    n=sum(i["sample_count"] for i in plan["segments"])
    cycles=stop_at or n
    samples=0
    times=[]
    overlap=[]
    rngs=[]
    for i in range(1,cycles+1):
        t=clock()
        row=lane.propose(tick(i+1))
        times.append(clock()-t)
        seq,phase,k,count,nid,expiry=struct.unpack_from("<6q",row)
        step=c.pending
        ensure((phase,k,count,nid,expiry)==(step.phase,step.index,step.ref.n,c.nonce,c.expiry),"wire_order")
        ensure(np.array_equal(np.frombuffer(row,"<f8",count=696,offset=48).reshape(8,3,29),
                              owner.pending),"wire_modified_body")
        ensure(np.array_equal(np.frombuffer(row,"<f8",offset=real.REQUEST-96),step.digits),"wire_modified_digits")
        summary.update(row[48:])
        ensure(owner.cursor==i+1 and owner.native.stats["committed"]==i+1,"predicted_history_committed")
        rngs.append(owner.native.ramps[-1])
        if np.all(owner.pending[3:]==owner.pending[-1]):
            ensure(lane.receive(synthetic_receipt(row,count=4)),"prefix_not_returned")
            t=clock()
            lane.precompute(tick(i+2))
            overlap.append(clock()-t)
            ensure(owner.native.stats["committed"]==i+1 and sum(c.counts)==i-1,"early_commit")
        if i==stop_at:
            lane.stop()
        ensure(lane.receive(synthetic_receipt(row)),"body_and_hands")
        ensure(owner.native.stats["committed"]==i+2 and sum(c.counts)==i,"missing_history")
        samples+=8
    ensure(c.state==("stopped" if stop_at else "holding"),"hold_transition")
    cmd=c.last_digits.copy()
    for i in range(cycles+1,cycles+4):
        row=lane.propose(tick(i+1))
        ensure(row[8:48]==bytes(40) and row[-96:]==bytes(96),"native_hold_replayed_hand")
        ensure(lane.receive(synthetic_receipt(row)) and np.array_equal(cmd,c.last_digits),"native_hold_mutation")
    ensure(owner.native.stats["committed"]==cycles+5 and c.state in ("stopped","holding"),"native_hold_receipts")
    ensure(engine.used-serial==1+len(overlap)-int(bool(stop_at)),"unexpected_forecast_count")
    return dict(scope="synthetic_unmoving_feedback",counts=c.counts,grip_cycles=cycles,substeps=samples,
                forced_hold_at=stop_at,terminal=c.state,native_hold_cycles_after=3,
                same_native_owner=True,initial_native_holds=2,queued_before_last_hold_receipt=True,
                precomputed=1+len(overlap),exact_tensor_matches=engine.used-serial,discarded_on_stop=int(bool(stop_at)),
                synthetic_hand_returns_each=cycles,advanced_during_prefetch=0,
                generated_data_sha256=summary.hexdigest(),graph_span_range=[int(min(rngs)),int(max(rngs))],
                policy_path=stats(times),precompute=stats(overlap) if overlap else None)


def run():
    os.umask(0o077)
    os.environ["OPENBLAS_NUM_THREADS"]="1"
    directory=site.folder()
    print("LOCAL ONLY",directory,flush=True)
    report=dict(schema="g0001-private-native-test/1",field_io=False,samples="test only, no contact model",
           real_receipts=0,motor_outputs=0,physical_acceptance=None,passed=False)
    try:
        bundle=assets.resolve()
        bindings()
        taskport.load()
        robot,view,s,geo=robot_case(bundle)
        report["geometry"]=geo
        with tempfile.TemporaryDirectory(prefix="g0001-planning-no-io-") as d:
            public,plan=robot.preview(view,Path(d)/"preview",native_start=robot.walker.measured()[0])
        report["planner"]=dict(assessment=public["assessment"],digest=digest(plan))
        # Run under the registered local GPU lock only. Never start the G1 owner.
        with Engine.active(directory) as engine:
            report["engine"]=engine.meta
            report["sources"]={p.name:site.fingerprint(p) for p in
                [Path(__file__),HERE/"tests/cases.py",*[HERE/"host"/k for k in
                    ("policy.py","real.py","engine","layout.txt","grip_lane.py","planning.py","taskport.py")]]}
            gc.collect()
            gc.disable()
            try:
                report["full"]=exercise(engine,bundle,plan,public,s,None)
                report["cancel"]=exercise(engine,bundle,plan,public,s,9)
            finally:
                gc.enable()
        report["passed"]=True
    except Exception as e:
        report["fault"]=str(e)
        raise
    finally:
        site.save(directory/"local-grip.json",report)
    print(json.dumps(report,allow_nan=False,indent=2))


if __name__=="__main__":
    run()

