"""Three immutable real inputs plus synthetic negative tests. No device, camera or transport."""
import json,sys,tempfile
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(1,str(Path(__file__).resolve().parent))
from common import *
import receipts,receipt_report as rr,ready_service,standing_spread,posture,collision_shell,local_diagnosis,binding


def check():
    bundle=binding.verify_local()
    records={}
    for key in ("4fwclldl","gy3g5qzy","bovo1qwo"):
        path=rr.locate(key)
        rep=rr.analyze(path)
        assert rep["verified_files"] and not rep["delivery_unknown"] and not rep["captures"]
        assert not rep["capture_attempts"] and not any(rep["captures_ns"])
        assert not rep["finger_writes"] and not (path/"progress.bin").stat().st_size
        boot=rr.load(path/"frame-1","remote-closed.json",True)
        assert not boot["exposures"] and not boot["frame_present"]
        source=path/"source-recheck" if (path/"source-recheck").exists() else path
        src=rr.load(source,"summary.json" if source!=path else "before.json",True)
        assert signature(source/"states.txt")==src["files"]["states.txt"]
        data=site.diagnose.parse((source/"states.txt").read_bytes(),src["capture"]["start_ns"],src["capture"]["end_ns"])
        pose=posture.from_lanes(bundle,data)
        records[key]=dict(reason=rep["reason"],physical_captures=rep["captures"],verified=rep["verified_files"],
               confirmed=rep["accepted"],duration=rep["active_s"],gaps=pose["initial_body_gaps"],
               receipt_sha256=signature(path/"receipt.json"),new_device_access=False)
    assert records["bovo1qwo"]["reason"]=="first_command_timed_out"
    assert not records["bovo1qwo"]["confirmed"]
    right=records["bovo1qwo"]["gaps"]["right"]
    assert right["method"]=="convex_interval" and right["raw_gap_mm"]==0 and 1.94<right["gap_mm"]<1.96
    assert len(right["checked"])==3 and all(x["lower_mm"]>1.9 for x in right["checked"])
    assert records["gy3g5qzy"]["reason"]=="moving_at_handoff"
    left=records["gy3g5qzy"]["gaps"]["left"]
    assert left["unresolved"] and left["gap_mm"]<-22
    assert len(left["checked"])>=2 and all(item["method"]=="closed_hip_slices" for item in left["checked"])
    assert records["4fwclldl"]["confirmed"]==1182
    path=rr.locate("4fwclldl")
    pose=local_diagnosis.read_sample(path,"spread-input.json")
    preview=local_diagnosis.check_spread(bundle,pose,tracked=True)
    assert preview["feasible"]
    assert preview["reference_sha256"]==rr.load(path,"offer-8.json")["reference_sha256"]
    assert len(preview["assessment"]["natural_departure"]["pairs"])>=1
    first=rr.load(path,"spread-settle.json")["samples"][0]["mapped_ns"]
    rows=[a for a in rr.read_rows(path,"writes.bin",rr.WIRE) if a[0] in (1,2) and a[5]>=first]
    old=pose["mapped"]
    when=next(a for a in rows if a[5]>=old and max(abs(np.array(a[13:42])-pose["q"]))>.015)
    axis=int(np.argmax(abs(np.array(when[13:42])-pose["q"])))
    assert axis==18
    metrics=[]
    for hz in (10,20,30,50):
        steady=standing_spread.JointSettle()
        prior=0
        for i,a in enumerate(rows):
            if a[5]-prior<1e9/hz:continue
            prior=a[5]
            if steady.observe(dict(q=a[13:42],mapped=a[5]),max(map(abs,a[42:71]))<=.2):
                q=np.array(a[13:42])
                peak=max(np.max(abs(np.array(row[13:42])-q)) for row in rows[i:]if row[5]-a[5]<=5.e9)
                metrics.append(dict(sample_hz=hz,extra_s=(a[5]-old)*1.e-9,following_5s_peak_rad=peak))
                assert a[5]>when[5] and peak<.015
                break
    assert len(metrics)==4
    return inside(dict(archives=records,original_spread_path_unchanged=True,first_joint_drift_after_s=(when[5]-old)/1.e9,
               axis=axis,retimed_joint_only=metrics,hand_and_base_at_O_unrecorded=True,physical_acceptance=None))


def cue():
    # Only a correctly keyed pre-dispatch cancellation can cause a re-preview.
    s=receipts.reading(clock()-4_000_000,42)
    plan=NS(kind=SPREAD,nonce=51,count=296)
    raw=receipts.packet(plan,0,s)
    h=HEAD.pack(-2,51,5,42,0,0)
    msg=h+raw[HEAD.size:]
    for trial,reads in [(plan,[raw,msg]),(NS(kind=RAISE,nonce=51,count=296),[msg]),
                        (NS(kind=SPREAD,nonce=52,count=296),[msg])]:
        try:ready_service.collect_motion(receipts.Source(reads),trial,dict(count=0,complete=False))
        except ready_service.UnissuedSpread:raise AssertionError("invalid replacement")
        except ValueError:pass
        else:raise AssertionError("unexpected plan")
    with tempfile.TemporaryDirectory() as tmp:
        out=Path(tmp)
        audit=dict(kind=8,token=51,count=0,complete=False,planned=296)
        row=dict(spread_requested=True,motion_readbacks={"8":audit})
        host=ready_service.Service(out,None,row,{},None)
        host.issued=host.spread_offered=True
        host.confirmed.add("old")
        for file in ("spread-settle","spread-input","spread-assessment","spread-preview"):
            site.save(out/(file+".json"),dict(original=True))
        site.save(out/"offer-8.json",dict(token=51,plan_id="old",preview_seq=3,kind=8))
        with patch.object(host,"alive",return_value=None):
            try:ready_service.collect_motion(receipts.Source([msg]),plan,audit)
            except ready_service.UnissuedSpread as exc:host.retire_unissued(exc)
            else:raise AssertionError("cancellation not received")
        assert host.retired["seq"]==42 and not host.issued and not host.confirmed
        assert not host.spread_verified and not host.spread_offered and not host.frame
        assert (out/"unissued-O/offer-8.json").exists() and not (out/"offer-8.json").exists()
        # A second adjustment before any physical action has the same effect.
        host.issued=host.spread_offered=True
        host.confirmed.add("new")
        for file in ("spread-settle","spread-input","spread-assessment","spread-preview"):
            site.save(out/(file+".json"),dict(next=True))
        site.save(out/"offer-8.json",dict(token=52,plan_id="new",preview_seq=43,kind=8))
        decline=ready_service.UnissuedSpread(44)
        row["motion_readbacks"]["8"]=dict(count=0,complete=False,stopped=str(decline),token=52)
        with patch.object(host,"alive",return_value=None):host.retire_unissued(decline)
        assert len(row["retired_spreads"])==2 and (out/"unissued-O-2/offer-8.json").is_file()
        assert not host.issued and not host.confirmed and not host.frame
        for file in ("spread-settle","spread-input","spread-assessment","spread-preview"):
            site.save(out/(file+".json"),dict(next=True))
        host.spread_offered=True;host.confirmed.add("unsent")
        change=ready_service.MovedBeforeOffer(NS(kind=8,key="unsent",nonce=99,raw=dict(seq=45)),dict(seq=46))
        with patch.object(host,"alive",return_value=None):host.discard_unoffered(change)
        assert not host.confirmed and not host.spread_offered and not host.issued
        assert (out/"unoffered-O-1/spread-input.json").exists() and not (out/"unoffered-O-1/offer-8.json").exists()
    # Original arm origin is the actual key sample, not a motion receipt.
    for k in (SPREAD,RAISE):
        first=receipts.reading(s["mapped"]-10_000_000,41)
        head=HEAD.pack(9,51,k,42,296,s["mapped"])
        audit={}
        class Buffer(receipts.Source):
            def settimeout(self,t):self.timeouts.append(t)
        source=Buffer([head+raw[HEAD.size:]])
        start=ready_service.read_motion_origin(source,NS(kind=k,nonce=51,count=296),first,audit)
        assert start["seq"]==audit["origin"]["seq"]==42 and source.timeouts==[67,12]
        for bad in [raw,HEAD.pack(9,52,k,42,296,s["mapped"])+raw[HEAD.size:]]:
            try:ready_service.read_motion_origin(Buffer([bad]),NS(kind=k,nonce=51,count=296),first,{})
            except ValueError:pass
            else:raise AssertionError("incorrect start accepted")


def cover():
    # Manifold cube cut into convex covers. Every edge crossing remains
    # bounded by both neighbouring pieces, with neither holes nor scaling.
    from scipy.spatial import ConvexHull
    import itertools
    verts=np.array(list(itertools.product((-1.,1.),repeat=3)))
    hull=ConvexHull(verts)
    f=hull.simplices.copy()
    for i,(a,b,c) in enumerate(f):
        if np.dot(np.cross(verts[b]-verts[a],verts[c]-verts[a]),verts[a])<0:f[i]=[b,a,c]
    parts=collision_shell.closed_slices(verts,f)
    assert len(parts)==24
    for i,(low,high,batch) in enumerate(parts):
        np.testing.assert_allclose(low,[-1,-1,-1+2*i/24],atol=1.e-14)
        np.testing.assert_allclose(high,[1,1,-1+2*(i+1)/24],atol=1.e-14)
    assert not collision_shell.closed_slices(verts,f[:-1])
    assert not collision_shell.closed_slices(verts,np.vstack((f,f[0])))
    f[0]=f[0,::-1]
    assert not collision_shell.closed_slices(verts,f)


if __name__=="__main__":
    cue();cover();print(json.dumps(check(),indent=2))

