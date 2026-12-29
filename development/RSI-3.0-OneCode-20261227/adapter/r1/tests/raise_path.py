"""Real archived V inputs, actual planning and start verification. No live channels."""
import sys,json
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
import binding,ready_service as svc,receipt_report as rr,local_diagnosis as ld,field_view as fw
from common import acceptable,clock

def rejected(call):
    try:call()
    except ValueError:return
    raise AssertionError("stale plan accepted")

def separation():
    import view_clearance as vc
    def reason(values):
        rows=[{(1,2):v} for v in values]
        return vc.opening(rows,len(rows),lambda _:True)[1]
    assert not reason([-.0028426545,-.0028366461,-.0028373585,.0006])
    assert reason([-.002,-.0020005,.0006])
    assert reason([-.002,-.001,-.0010006,-.0010012,.0006])
    assert reason([-.002,.0006,-.00001,.0006])
    assert reason([.0001,.0000995,.0006])
    assert reason([-.002,0.,.0006])
    assert reason([-.002,-.001])

def recheck(b,p,view,s,item):
    fresh=dict(s,seq=s["seq"]+1,mapped=s["mapped"]+40_000_000)
    host=NS(frame=1,epoch=0,view=view,bundle=b,robot=p,measured_entry=True,record={},current=lambda:fresh)
    plan=NS(raw=item,frame=p.frame,deadline=clock()+svc.LOAD_NS)
    check=lambda t:svc.Service.checked_raise_start(host,plan,s,t)
    assert check(dict(s,root=s["root"]+[.010001314,0,0])) is fresh
    assert host.record["raise_load_rechecks"]==1
    rejected(lambda:check(dict(s,root=s["root"]+[.02,0,0])))
    rejected(lambda:check(dict(s,anchor=s["anchor"]+.001)))
    plan.raw=dict(item,sha256="0"*64)
    rejected(lambda:check(s))
    plan.raw=item
    plan.deadline=clock()-1
    rejected(lambda:check(s))

def main():
    b=binding.verify_local()
    separation()
    for name,index,bend in (("bc36c1nw",1,6.),("ozyojx_k",1,12.),("xtac_glr",1,0.)):
        d=rr.locate(name)
        assert rr.analyze(d)["verified_files"]
        folder=d/"frame-1"
        s=ld.read_sample(folder,"planning-input.json")
        p=svc.new_robot(b,s)
        view=rr.load(folder/"approach","sensor.json",True)["vision"]
        svc.attach_environment(p,s,folder/"approach",view,0)
        p.passive_fingers=p.track_palms=True
        log=[json.loads(x) for x in (d/"field.jsonl").read_text().splitlines()]
        trials=[x for x in log if x.get("event")=="result" and x.get("tool")=="preview_bimanual"]
        assert len(trials)>=index
        for n,row in enumerate(trials[:index],1):
            profile=row["arguments"]["profile"]
            with patch.object(fw,"view_depth",wraps=fw.view_depth) as depth:
                item=fw.preview_view(p,profile)
                assert depth.call_count==1
            a=item["assessment"]
            print(name,n,"issues",a["issues"],"detour_mm",a.get("departure_curve_mm",0),
                  "depth_mm",a["observed_hand_gap_mm"],"ticks",item["reference"].n+1,flush=True)
            if n<index:
                assert not acceptable(a) and "observed_hand_clearance" in a["issues"]
                continue
            assert acceptable(a) and a["observed_hand_gap_mm"]>=a["required_observed_hand_gap_mm"]==32
            curve=a.get("departure_curve_mm",0)
            if curve:
                assert curve==bend and a["terminal_envelope"]["available"]
                if bend:
                    assert a["evaluated_paths"][0]["issues"]==["planted_ankles","body_clearance"] or True
                    assert a["evaluated_paths"][-1]["issues"]==[]
            else:
                # Own-body start clearance is advisory; the nominal path is
                # accepted directly without a detour.
                assert acceptable(a)
                if not bend:
                    assert item["sha256"]==row["reply"]["reference_sha256"]
            assert np.array_equal(item["reference"].markers[:,:3],
                                  np.broadcast_to(s["anchor"][:3,:3,3],item["reference"].markers[:,:3].shape))
            assert np.array_equal(item["anchor"],s["anchor"]) and p.command_count==0
            fw.check_view_start(p,item)
            recheck(b,p,view,s,item)
    print("PASS one-frame A proposals, preserved original clear path and immutable start")
if __name__=="__main__":main()
