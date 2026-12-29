"""Cross-check virtual hand writes against archived encoder data. No field access."""
import json
import sys
import subprocess
import tempfile
from copy import deepcopy
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
import binding,field_view,local_diagnosis,posture,ready_service,receipt_report,session,standing_spread

def rejected(fn,*args):
    try:fn(*args)
    except ValueError:return
    raise AssertionError("unexpected acceptance")

def historical_windows(path):
    """Feed archived hand arrivals to the C++ decision, with simulated rest.
    No reconstructed live session, camera or DDS. Only the paired inputs
    and the choice to skip or require opening are under test.
    """
    retained_cases=("lk79u62z","_ip6jms1")
    for key in ("ro_fwbsp","dn6hclo8","6ec7011y","rzlragca","ow2cafp9","f8fjqxxi",*retained_cases):
        folder=receipt_report.locate(key)
        source=folder/"states.txt"
        assert receipt_report.digest(source)==receipt_report.load(folder,"before.json",True)["files"]["states.txt"]
        last={}
        stream=[]
        with source.open() as log:
            for line in log:
                if line[:2] not in ("L ","R "):continue
                data=line.split()
                assert len(data)==29 and data[4]=="6"
                last[data[0]]=(int(data[1]),data[5::4])
                if len(last)!=2:continue
                l,r=last["L"],last["R"]
                stream.append(" ".join(map(str,[len(stream)+1,max(l[0],r[0]),l[0],r[0],*l[1],*r[1]])))
        with tempfile.TemporaryDirectory() as work:
            inputs=Path(work)/"hand-arrivals"
            inputs.write_text("\n".join(stream)+"\n")
            state=json.loads(subprocess.check_output([path.parent/"entry_logic",work,inputs],timeout=8))
        assert not state["attempted"] and not state["trace"] and not state["unknown"]
        assert state["drive_needed"] is (key=="f8fjqxxi")
        assert state["already_open"] is (key!="f8fjqxxi" and key not in retained_cases)
        assert state["retained_channel"]==(12 if key in retained_cases else 0)
        if state["verified"]:session.verify_opening(state)
        if key in retained_cases:
            assert .23<state["end"][11]<.24 and state["verified"] and state["returned"]==0
            for k,value in (("allow_rest",False),("retained_channel",6),("already_open",True),
                            ("returned",1),("attempted",1),("unknown",True)):
                rejected(session.verify_opening,dict(state,**{k:value}))
            print("retained",key,state["retained_channel"],state["end"][11],"writes",state["attempted"])
        print("Archived",key,"pairs",len(state["observation"]),"already_open",state["already_open"],
              "needs_drive",state["drive_needed"])

def check(path):
    historical_windows(path)
    for trial,key in enumerate(("ly7uc_e8","hhe4rbj6")):
        folder=receipt_report.locate(key)
        assert receipt_report.analyze(folder)["verified_files"]
        real=receipt_report.load(folder,"opening.json",True)
        assert real["pairs"]==12 and not real["verified"]
        modeled=json.loads((path.parent/f"open-end-{trial}.json").read_bytes())
        assert np.array_equal(real["start"],modeled["start"])
        assert modeled["trace"][12]["measured"][11]==real["end"][11]
        assert modeled["trace"][11]["target"][11]==real["target"][11]
        assert modeled["trace"][12]["target"][11]==0.
        session.verify_opening(modeled)
        print("PASS",key,"recorded initial shape and last little finger pair, synthetic continuation and dwell")
    # Actual pre-write observation, followed separately by simulated feedback.
    run=receipt_report.locate("nv43zwoh")
    assert receipt_report.analyze(run)["verified_files"]
    rows=receipt_report.load(run,"opening.json",True)["observation"]
    with tempfile.TemporaryDirectory() as work:
        samples=Path(work)/"hands"
        samples.write_text("".join(" ".join(map(str,[r["seq"],max(r["hand_ns"]),*r["hand_ns"],*r["q"]]))+"\n"
                                   for r in rows))
        decision=json.loads(subprocess.check_output([path.parent/"entry_logic",work,samples],timeout=8))
    assert decision["drive_needed"] and decision["passive_during_drive"]==12 and not decision["attempted"]
    mixed=json.loads((path.parent/"startup_mixed.json").read_bytes())
    session.verify_opening(mixed)
    assert mixed["retained_channel"]==12 and mixed["pairs"] and mixed["target"][11]==.25
    for field,value in (("retained_channel",0),("passive_during_drive",6),("allow_rest",False),("unknown",True)):
        rejected(session.verify_opening,dict(mixed,**{field:value}))
    bad=deepcopy(mixed)
    bad["trace"][1]["target"][11]-=.004
    rejected(session.verify_opening,bad)
    print("nv43zwoh recorded observation selects right little finger hold; independent synthetic readback verified")
    idle=json.loads((path.parent/"startup_skip_fixture.json").read_bytes())
    session.verify_opening(idle)
    for k,v in (("attempted",1),("first_ns",1),("observation",idle["observation"][1:]),
                ("drive_needed",True),("unknown",True)):
        rejected(session.verify_opening,dict(idle,**{k:v}))
    moved=deepcopy(idle)
    moved["observation"][2]["q"][7]=.081
    rejected(session.verify_opening,moved)
    data=json.loads(path.read_bytes())
    session.verify_opening(data)
    interrupted=receipt_report.locate("j18lmh83")
    first=receipt_report.analyze(interrupted)
    assert first["verified_files"] and first["reason"]=="opening_feedback_lost"
    assert first["startup_open"]["pairs"]==174 and first["finger_writes"]==348
    assert not first["startup_open"]["verified"] and not first["start_key"] and not first["captures"]
    session.verify_opening(receipt_report.load(interrupted,"opening.json",True))
    import csv
    with (interrupted/"feedback-tail.csv").open() as f:
        records={int(x["seq"]):x for x in csv.DictReader(f)}
    assert int(records[5409]["body_rx_ns"])-int(records[5408]["body_rx_ns"])==8120104
    assert int(records[5409]["body_ns"])-int(records[5408]["body_ns"])==1000418
    base=receipt_report.locate("f8fjqxxi")
    report=receipt_report.analyze(base)
    assert report["verified_files"] and report["captures"]==report["finger_writes"]==0
    s=local_diagnosis.read_sample(base,"takeover-sample.json")
    assert np.array_equal(data["start"],s["fingers"])
    for index,field in [(1,"target"),(12,"hand_ns"),(8,"begin_ns"),(5,"end_ns")]:
        bad=deepcopy(data)
        bad["trace"][index][field][0]=1
        rejected(session.verify_opening,bad)
    bad=deepcopy(data)
    bad["checked_ns"]=bad["last_ns"]+199_000_000
    rejected(session.verify_opening,bad)
    bundle=binding.verify_local()
    for ch,which in ((6,"left"),(12,"right")):
        sample=local_diagnosis.read_sample(receipt_report.locate("um7holii"),"spread-input.json")
        sample["fingers"].fill(0)
        sample["fingers"][ch-1]=.236
        observed=ready_service.new_robot(bundle,sample)
        hands=observed.sense()["hands"]
        ready_service.check_transit_shape(observed,hands,ch)
        # Passive measured finger shapes are swept by actual mesh boxes; only
        # a command/encoder mismatch still reads as non-passive/unloaded fail.
        ready_service.check_transit_shape(observed,hands,18-ch)
        ready_service.check_transit_shape(observed,hands)
        assert field_view.check_pinky_envelope(observed,which)>0
        hands[which]["command_rad"][5]=0
        rejected(ready_service.check_transit_shape,observed,hands,ch)
    p=posture.Measured(bundle,s)
    read=posture.field_reading(p)
    assert not {"sides","initial_body_gaps","ready"}.intersection(read)
    assert read["source"]=="encoder" and max(read["measured_rad"]["right"])>1.
    s["anchor"]=p.walker.measured()[0]
    robot=ready_service.new_robot(bundle,s)
    robot.prepare()
    sense=robot.sense()
    chest=robot.walker.measured()[0][0]
    rejected(field_view.check_observed_hand,robot,sense,chest)
    robot.passive_fingers=True
    field_view.check_observed_hand(robot,sense,chest)
    invalid=deepcopy(sense)
    invalid["hands"]["right"]["command_source"]="assumed_open"
    rejected(field_view.check_observed_hand,robot,invalid,chest)
    r=receipt_report.locate("4fwclldl")
    s=local_diagnosis.read_sample(r,"spread-input.json")
    p=ready_service.new_robot(bundle,s)
    p.prepare()
    p.passive_fingers=p.track_palms=True
    job=standing_spread.plan(p,s)
    assert job.public["reference_sha256"]==receipt_report.load(r,"offer-8.json")["reference_sha256"]
    print("PASS measured f8fjqxxi shape + synthetic follow, no task writes, unchanged 4fwclldl spread",
          data["pairs"],"pairs, ideal ms",(data["checked_ns"]-data["first_ns"])/1e6)

if __name__=="__main__":check(Path(sys.argv[1]))

