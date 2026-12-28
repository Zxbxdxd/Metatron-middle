"""Kinematic comparison of the preflight, original S anchor and pre-O reading. No device."""
from pathlib import Path
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import np,ROOT,inside,signature,site
import binding,field_host,posture,ready_service,receipt_report as review
from scipy.spatial.transform import Rotation


def first_pose(bundle,folder,frame):
    audit=review.load(folder,"return-audit.json",True)
    assert signature(folder/"policy.bin")==audit["files"]["policy.bin"]
    proposal=next(r for r in field_host.POLICY.iter_unpack((folder/"policy.bin").read_bytes()) if r[6]==2)
    s=dict(frame,seq=proposal[0],mapped=proposal[1],q=np.array(proposal[7:36]),dq=np.zeros(29),
           root=np.zeros(3),velocity=np.zeros(3),imu=np.array([1.,0.,0.,0.,0.,0.,0.]))
    # No historic target is used to command any physical or virtual actuator.
    zero=ready_service.new_robot(bundle,s).walker.measured()[0]
    transform=s["anchor"][0]@np.linalg.inv(zero[0])
    s["root"]=transform[:3,3].copy()
    s["imu"][:4]=np.roll(Rotation.from_matrix(transform[:3,:3]).as_quat(),1)
    check=ready_service.new_robot(bundle,s).walker.measured()[0]
    np.testing.assert_allclose(check,s["anchor"],atol=1.e-8,rtol=0.)
    return s


def check():
    folder=review.locate("07c6in6t")
    report=review.analyze(folder)
    assert report["verified_files"] and report["phases"][0]["stage"]=="prefix"
    b=binding.verify_local()
    pre=review.load(folder,"before.json",True)
    assert signature(folder/"states.txt")==pre["files"]["states.txt"]
    capture=pre["capture"]
    lanes=site.diagnose.parse((folder/"states.txt").read_bytes(),capture["start_ns"],capture["end_ns"])
    preS=posture.from_lanes(b,lanes)
    state={k:np.array(v) if isinstance(v,list) else v for k,v in review.load(folder,"spread-input.json",True).items()}
    initial=first_pose(b,folder,state)
    start=ready_service.new_robot(b,initial)
    end=ready_service.new_robot(b,state)
    atS=posture.stance_geometry(start)
    preO=posture.stance_geometry(end)
    delta=posture.relative_to_anchor(end,state["anchor"])
    assert atS["seq"]<state["seq"] and abs(atS["com_margin_mm"]+74.1)<.1
    assert preS["ready"] and -75<preS["stance_geometry"]["com_margin_mm"]<-74
    assert 72<preO["com_margin_mm"]<73
    np.testing.assert_allclose(delta["estimated_ankle_xy_mm"],[141.0,124.3],atol=.1)
    for s in [preS["stance_geometry"],atS,preO]:
        assert s["advisory_only"] and not s["foot_load_measured"]
    hint=ready_service.projection_hint(b,state)
    assert not hint["exposure_count"] and not hint["actual_visibility_verified"] and hint["registration"] is None
    return inside(dict(measurement="kinematic comparison only",scope="07c6in6t",device_access=False,
        preflight=preS["stance_geometry"],first_pose=atS,pre_O=preO,pre_O_relative_to_first=delta,
        pre_O_geometric_view=hint["common_points"],physical_acceptance=None,
        archived={"receipt":signature(folder/"receipt.json"),"pre_O":signature(folder/"spread-input.json")},
        limitations=["First root recovered from the static torso anchor, validated against all five slots.",
            "Finger pose at O used for S, no starting velocities available in historical policy.bin.",
            "No measured foot load, independent positioning or observation of slip."]))


if __name__=="__main__":print(json.dumps(check(),indent=2,ensure_ascii=False))

