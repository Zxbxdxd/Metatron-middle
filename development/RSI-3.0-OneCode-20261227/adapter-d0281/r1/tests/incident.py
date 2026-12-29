"""Validate exact pre-O inputs and failure receipts with no owner or device."""
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import ROOT,SPREAD,SPREAD_TICKS,signature,digest,np
import binding
import ready_service as service
import standing_spread as spread
import reference
import receipt_report as report
import field_host

def test_holds():
    # Use the original ordered command feedback and deliberately vary its timing.
    def row(seq,ns,anchor):
        return dict(seq=seq,mapped=ns,dq=np.zeros(29),q=np.zeros(29),velocity=np.zeros(3),
                    imu=np.array([1.,0.,0.,0.,0.,0.,0.]),anchor=np.array([anchor]))
    def run(interval,supplement,expect=None):
        start=10**10
        rows=[row(1+i,start+i*interval,1) for i in range(101)]
        before=digest(rows)
        calls=[]
        def query():
            calls.append(1)
            return supplement(row(102,start+2_000_000_000,1))
        now=[start]
        def wait(d):now[0]+=round(1e9*d)
        try:
            extra=service.settle_readbacks(rows,query,now=lambda:now[0],wait=wait)
        except ValueError as exc:
            assert expect is not None and str(exc)==expect
            return
        assert not expect and before==digest(rows) and len(calls)==len(extra)
        assert len(extra)==int(interval<20_000_000)
    run(20_000_000,lambda s:s)
    run(19_940_000,lambda s:s)
    run(19_940_000,lambda s:dict(s,anchor=np.zeros(1)),"dwell_discontinuity")
    run(19_940_000,lambda s:dict(s,dq=np.ones(29)),"dwell_not_quiet_or_late")
    run(19_940_000,lambda s:dict(s,seq=101),"dwell_sample_redated")
    run(19_940_000,lambda s:dict(s,seq=100),"dwell_time_reversed")

def check():
    test_holds()
    directory=report.locate("07c6in6t")
    working=report.analyze(directory)
    assert working["verified_files"] and working["pending_confirmation"]==(directory/"next-start-review.json").exists()
    assert working["phases"][0]["stage"]=="prefix" and working["phases"][0]["count"]==23
    assert working["history"]==346 and working["holds"]==2229 and working["finger_writes"]==0
    assert working["delivery_unknown"]["seq"]==9743 and working["delivery_unknown"]["row"]==2576
    assert working["captures"]==working["damping"]==0 and not working["exit_key"]
    assert max(working["spread_measured"]["absolute_peak_deg"])<.003
    verified=field_host.audit(directory,report.load(directory,"native.json"),True)
    assert not verified["verified"] and verified["verified_prefix"]==2575
    assert verified["unknown_tail"]==report.load(directory,"return-audit.json")["unknown_tail"]
    data=report.load(directory,"spread-input.json")
    sample={k:np.array(v) if isinstance(v,list) else v for k,v in data.items()}
    bundle=binding.verify_local()
    p=service.new_robot(bundle,sample)
    p.prepare()
    job=spread.plan(p,sample)
    old=report.load(directory,"spread-preview.json")
    offer=report.load(directory,"offer-8.json")
    blob=reference.path_bytes(SPREAD,offer["token"],job.parts)
    assert hashlib.sha256(blob).hexdigest()==offer["sha256"]
    assert job.public["reference_sha256"]==old["reference_sha256"] and digest(old)==offer["preview_digest"]
    assert job.public["assessment"]["feasible"] and old["assessment"]["feasible"]
    parsed=reference.Path(blob)
    assert parsed.count==SPREAD_TICKS==296
    ref=parsed.parts[0][0]
    assert np.all(ref.markers[:36]==ref.markers[0]) and np.all(ref.rotations[:36]==ref.rotations[0])
    assert np.all(ref.markers[:,:3]==ref.markers[0,:3]) and np.all(ref.rotations[:,:3]==ref.rotations[0,:3])
    assert np.linalg.norm(ref.markers[-1,3:]-ref.markers[0,3:])>0.
    raw=working["delivery_unknown"]
    return dict(scope="recorded preview and timing diagnosis only",record=directory.name,
              physical_commands=0,camera_exposures=0,device_connected=False,
              same_nominal_path=True,same_serialized_request=True,original_sha256=offer["sha256"],
              committed_motion_steps=working["phases"][0]["count"],desired=offer["count"],
              measured_shoulder_peak_deg=working["spread_measured"]["absolute_peak_deg"],
              original_terminal_event=raw,passive_dwell_checks=6,physical_acceptance=None)

if __name__=="__main__":
    print(json.dumps(check(),indent=2,ensure_ascii=False))

