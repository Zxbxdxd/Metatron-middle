"""The failed irregular-timing fixture is a synthetic *pose* only. No device."""
from pathlib import Path
from unittest.mock import patch
import sys
import json

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import entry,binding,local_diagnosis
from common import np,signature,inside
import mesh_interval


def run():
    path=Path(__file__).resolve().with_name("model-start-O.json")
    assert signature(path)=="48283c1b0bbcb07db360fccb824a9d01587bc6cfbd803ce69168467b60e03ff8"
    bundle=binding.verify_local()
    x=json.loads(path.read_bytes())
    s={k:np.asarray(v,float) if isinstance(v,list) else v for k,v in x.items()}
    def assess(tracked):return local_diagnosis.check_spread(bundle,s,tracked=tracked)
    # Unknown, touching or intersecting at the original zero may not be
    # treated as a positive gap. No one-frame bypass of the closing test.
    with patch.object(mesh_interval,"mesh_bounds",return_value=None):
        failed=assess(True)
        assert not failed["feasible"] and "unverified_start_pair" in failed["issue"]
    tracked=assess(True)
    normal=assess(False)
    assert tracked["feasible"] and normal["feasible"]
    assert normal["reference_sha256"]==tracked["reference_sha256"]
    detail=tracked["assessment"]["natural_departure"]
    assert detail["failure"] is None and detail["samples"]==81
    initial=[a for a in detail["zero_checks"] if not a["sample"]]
    assert len(initial)==2
    wrist,=[item for item in initial if "wrist_yaw" in item["links"][0]]
    thumb,=[item for item in initial if "thumb_proximal" in item["links"][0]]
    assert .152<wrist["lower_bound_mm"]<wrist["upper_bound_mm"]<.154
    assert .637<thumb["lower_bound_mm"]<thumb["upper_bound_mm"]<.638
    assert not wrist["cleared"] and thumb["cleared"]
    assert any(e["links"]==wrist["links"] and e["clear_at"]==9 for e in detail["pairs"])
    assert tracked["assessment"]["terminal_envelope"]["available"] is True
    return dict(initial=initial,opened=detail["pairs"],no_proof=failed["issue"],samples=detail["samples"],
                same_nominal_path=True,test_pose_only=True,physical_acceptance=None)


if __name__=="__main__":print(json.dumps(run(),ensure_ascii=False,indent=2))

