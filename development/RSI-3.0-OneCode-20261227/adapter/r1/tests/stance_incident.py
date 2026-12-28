"""Local receipts and geometry. No DDS, frame acquisition or policy invocation."""
import csv,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import binding,ready_service,receipt_report as rr,local_diagnosis as ld
import standing_spread as ss

def spread(bundle,key):
    import view_clearance as vc
    folder=rr.locate(key)
    previous=rr.analyze(folder)
    assert previous["verified_files"]
    s=ld.read_sample(folder,"spread-input.json")
    p=ready_service.new_robot(bundle,s)
    p.prepare()
    p.passive_fingers=p.track_palms=True
    plan=ss.plan(p,s)
    detail=plan.public["assessment"]
    assert detail["feasible"] and not detail["issues"] and detail["terminal_envelope"]["available"]
    opening=detail["natural_departure"]
    assert not opening["failure"] and opening["samples"]==81
    if key=="um7holii":
        assert not opening["separating_digits"]
        assert plan.public["reference_sha256"]==rr.load(folder,"offer-8.json",True)["reference_sha256"]
    else:
        old=rr.load(folder,"spread-assessment.json",True)
        assert not old["feasible"] and old["natural_departure"]["failure"]=="unverified_start_pair"
        digits=opening["separating_digits"]
        if key=="w1u0dm2n":
            assert len(digits)==4
            same_hip={x["links"][0].split("/")[-1]:x["clear_at"] for x in opening["pairs"]
                      if x["links"][1]=="robot_1/right_hip_yaw_link"}
            assert same_hip=={"right_index_distal_link":18,"right_index_touch_link":21}
            finger=next(x for x in digits if p.m.body(int(p.m.geom_bodyid[x[1]])).name.endswith("_hip_yaw_link"))
            for side,other in (("left","right"),("right","left")):
                def geom(name):
                    return int(np.flatnonzero(p.m.geom_bodyid==p.m.body("robot_1/"+name).id)[0])
                tip=geom(f"revo2_{side}/{side}_index_touch_link")
                for part,allowed in ((side+"_hip_yaw_link",True),(other+"_hip_yaw_link",False),
                                     (side+"_knee_link",False)):
                    keypair=(tip,geom(part))
                    rows=[{keypair:g} for g in (-.004,-.003,-.001,.0006)]
                    assert vc.opening_digit(p.m,keypair,rows)==allowed
                    assert not vc.resting_pair(p.m,keypair)
        else:
            finger,=digits
        pair=tuple(finger)
        check=lambda vals:vc.opening_digit(p.m,pair,[{pair:v}for v in vals])
        assert check([-.002,-.001,.0002,.0006])
        for bad in ([-.002,-.002,.001],[-.002,-.0021,.001],[-.002,0,.001],[-.002,np.nan,.001],
                    [-.002,-.001],[-.006,-.004,.001]):
            assert not check(bad)
        assert not vc.resting_pair(p.m,pair)
        assert vc.opening([{pair:-.002},{pair:.001},{pair:.0002}],3,lambda _:True)[1]=="new_or_returning_pair"
        assert vc.opening([{pair:-.002},{pair:-.001},{pair:-.0006}],3,lambda _:True)[1]=="still_close_at_first_waypoint"
    return dict(pairs=[(a["links"][0].split("/")[-1],a["links"][1].split("/")[-1],a["clear_at"]) for a in opening["pairs"]],
                software_preview=True,physical_acceptance=None)

def main():
    bundle=binding.verify_local()
    result={k:spread(bundle,k)for k in ("w1u0dm2n","isjxp9oo","jat_qms0","um7holii")}
    path=rr.locate("isjxp9oo")
    report=rr.analyze(path)
    assert report["reason"]=="no_fresh_feedback_for_control_cycle" and not report["captures"]
    t0=rr.load(path,"native.json")["last_return_ns"]
    t1=rr.load(path,"submission.json")["stop_ns"]
    with (path/"feedback-tail.csv").open() as f:
        states=[int(s["ready_ns"]) for s in csv.DictReader(f) if t0<int(s["ready_ns"])<=t1]
    assert len(states)==33 and t1-t0>20_000_000
    result["schedule"]=dict(last_write_to_snapshot_ms=(t1-t0)/1e6,new_samples=len(states),
                            peak_ready_interval_ms=max(np.diff(states))/1e6)
    prior=rr.locate("um7holii")
    last=rr.load(prior,"task.json")["fixed_support"][1]
    assert last["reason"]=="planted_ankle_shift" and last["samples"]==251
    assert rr.load(prior,"receipt.json")["motion_readbacks"]["1"]["count"]==250
    assert 10.24<last["peak_mm"][3]<10.26
    result["A"]=dict(recorded_peak=last["peak_mm"],missing_trigger_pose=True,physical_acceptance=None)
    print(json.dumps(result,indent=2))

if __name__=="__main__":main()

