"""Only in-memory states and synthetic replies, no OS command channel."""
from pathlib import Path
import copy
import json
import sys
import tempfile
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import ROOT,PROJECT,SPREAD,RAISE,GRIP,COMPACT,STATIC,FREEZE,HEAD,SPREAD_TICKS,acceptable,digest
import binding,reference,standing_spread,ready_service
import terminal_feedback as terminal
from reference import FieldLane as Lane,Path as Packet,path_bytes
from torso_target import level_torso


def denied(fn):
    try:fn()
    except (ValueError,RuntimeError):return
    raise AssertionError("unapproved transition")


def check():
    b=binding.verify_local()
    record=ROOT/"data/hardware/chair3-preflight-s0-07c6in6t"
    x=json.loads((record/"spread-input.json").read_bytes())
    x={k:np.array(v) if isinstance(v,list) else v for k,v in x.items()}
    x["seq"]=1
    p=ready_service.new_robot(b,x)
    p.track_palms=True
    p.prepare()
    # The diagnostic starts from a static measured pose. The separate
    # incident regression verifies the exact archived pre-O anchor.
    x["anchor"]=level_torso(p.walker.measured()[0])
    j=standing_spread.plan(p,x)
    assert j.public["assessment"]["terminal_envelope"]["available"]
    j.correct=terminal.HAND_XYZ
    _,pg,_=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    with tempfile.TemporaryDirectory() as tmp:
        service=ready_service.Service(Path(tmp),b,{"spread_requested":True,"track_palms":True},
                                      {"program_version":pg.version},None)
        unapproved=copy.copy(j)
        unapproved.correct=-1
        denied(lambda:service.offer(unapproved,{}))
        service.offer(j,dict(preview=digest(j.public)))
        assert j.count==SPREAD_TICKS and j.frame is None and not service.issued
        denied(lambda:service.offer(j,{}))
    lane=Lane(b)
    state=x.copy()
    first=lane.propose(state,0,STATIC,0,0)
    ack=state["seq"]
    packed=path_bytes(SPREAD,91,j.parts,terminal.HAND_XYZ)
    path=lane.load(packed)
    denied(lambda:lane.load(packed))
    denied(lambda:Packet(path_bytes(COMPACT,129,j.parts,terminal.HAND_XYZ)))
    original=j.raw["reference"]
    prior=original.markers[0].copy()
    peak=0.
    replayed=0
    for i in range(path.count):
        state=dict(state,seq=state["seq"]+1)
        reply=lane.propose(state,ack,SPREAD,91,i)
        if i in (0,125,155,194,path.count-1):
            # Unissued proposals may be dropped. The model state and correction
            # must be identical on the next fresh sensor sequence.
            state=dict(state,seq=state["seq"]+1)
            second=lane.propose(state,ack,SPREAD,91,i)
            assert second[HEAD.size:]==reply[HEAD.size:]
            replayed+=1
        ack=state["seq"]
        assert HEAD.unpack_from(reply)[5]==4
        anchor=lane.pending[1].last
        assert np.array_equal(original.rotations[i],anchor[:,:3,:3])
        assert np.array_equal(original.markers[i,:3],anchor[:3,:3,3])
        correction=anchor[3:,:3,3]-original.markers[i,3:]
        peak=max(peak,float(np.max(np.linalg.norm(correction,axis=1))))
        assert peak<=terminal.SPREAD_LIMIT_M+1.e-9
        if i<path.count-174:assert not np.any(correction)
        if i>=path.count-100:np.testing.assert_array_equal(prior,anchor[:,:3,3])
        prior=anchor[:,:3,3].copy()
    state=dict(state,seq=state["seq"]+1)
    held=lane.propose(state,ack,STATIC,0,0)
    np.testing.assert_array_equal(lane.pending[1].last[:,:3,3],prior)
    assert held[HEAD.size:]==reply[HEAD.size:]
    ack=state["seq"]
    state=dict(state,seq=state["seq"]+1)
    stopped=lane.propose(state,ack,FREEZE,0,0)
    assert stopped[HEAD.size:]==held[HEAD.size:]
    return dict(limited_to_two_positions=True,drop_same_result=replayed,
                peak_mm=1000*peak,held_end_identical=True,freeze_same=True)
if __name__=="__main__":
    print(json.dumps(check(),indent=2))

