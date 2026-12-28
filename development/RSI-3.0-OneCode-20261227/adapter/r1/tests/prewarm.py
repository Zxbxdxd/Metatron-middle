"""CPU reference worker lifecycle on private Unix sockets. No owner, DDS or sensor streams."""
import sys
import time
from pathlib import Path
import contextlib
import tempfile
import json
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import session,binding,field_mount
from common import PROJECT

def run():
    b=binding.verify_local()
    info,program,tools=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    measurements=[]
    for mode in ("normal","cancelled","handoff_identity_mismatch"):
        with tempfile.TemporaryDirectory() as temp:
            entry=session.Entry(b,info,program,tools,spread=True,track_palms=True)
            record=dict(scope="onecode",binding={"field_hand_mount":field_mount.installed().copy()})
            with contextlib.ExitStack() as stack:
                entry.warm_reference(stack,Path(temp),record)
                actor,ref,ctrl=entry.reference
                if mode=="normal":
                    entry.check_reference(record)
                    assert record["reference_ready"]
                elif mode=="handoff_identity_mismatch":
                    record["binding"]["field_hand_mount"]["id"]="not-the-field-profile"
                    try:entry.check_reference(record)
                    except ValueError as e:assert "different_wrist_mount" in str(e)
                    else:raise AssertionError("wrong identity")
            assert actor.poll() is not None and ref.fileno()==ctrl.fileno()==-1
            assert not (Path(temp)/"permission.json").exists()
            measurements.append({"mode":mode,"ready":record.get("reference_ready",False),
                                 "wait_ms":record.get("reference_wait_ms"),"reaped":True})
    return measurements

if __name__=="__main__":print(json.dumps(run(),indent=2))
