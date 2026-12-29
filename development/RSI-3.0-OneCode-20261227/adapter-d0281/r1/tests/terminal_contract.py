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
    # The end check uses the same paired displacement as the owner. A
    # mixed-time peak remains visible, and a synchronized overrun still fails.
    from types import SimpleNamespace as NS
    start=2_000_000_000
    plan=NS(origin_body=p.body().copy(),origin_support=dict(vio_ns=start,xy_m=[0.]*4),
            goal={s:np.array(h['fk']) for s,h in p.sense()["hands"].items()})
    rows=[]
    for i in range(110):
        stamp=start+(i+1)*20_000_000
        rows.append(dict(x,seq=i+2,mapped=stamp+64_000_000,dq=np.zeros(29),
                         root=x["root"]+([.011,0.,0.] if i==5 else [0.,0.,0.]),
                         support=dict(seq=i+2,vio_ns=stamp,xy_m=[.009 if i==5 else 0.,0.,0.,0.])))
    clean,_=ready_service.metrics(b,rows,plan)
    assert clean["passed"] and clean["raw_ankle_peak_mm"]>10 and clean["values"]["ankle_peak_mm"]==9.
    # A common-mode VIO estimate drift of 30 mm, with no relative or vertical
    # foot change, is tolerated by the revised real-machine tolerance.
    rows[5]["support"]["xy_m"][0]=.030
    tolerated,_=ready_service.metrics(b,rows,plan)
    assert tolerated["passed"] and tolerated["values"]["ankle_peak_mm"]==30.
    rows[5]["support"]["xy_m"][0]=.036
    bad,_=ready_service.metrics(b,rows,plan)
    assert not bad["passed"] and not bad["checks"]["ankle_peak_mm"]
    rows[5]["support"]["xy_m"][0]=0.
    # A real 15.75 mm terminal common-mode drift with small relative motion is
    # tolerated below the 25 mm end limit; 26 mm still stops the terminal check.
    rows[-1]["support"]["xy_m"][0]=.024
    tolerated_end,_=ready_service.metrics(b,rows,plan)
    assert tolerated_end["passed"] and tolerated_end["values"]["ankle_end_mm"]==24.
    rows[-1]["support"]["xy_m"][0]=.016
    assert ready_service.metrics(b,rows,plan)[0]["passed"]
    rows[-1]["support"]["xy_m"][0]=.026
    bad_end,_=ready_service.metrics(b,rows,plan)
    assert not bad_end["passed"] and not bad_end["checks"]["ankle_end_mm"]
    rows[-1]["support"]["xy_m"][0]=0.
    # 511zqose: a four-sample R1 hold ripple at 0.204 rad/s passed all other
    # terminal checks; a sustained >0.35 rad/s hold still rejects.
    rows[50]["dq"]=np.zeros(29);rows[50]["dq"][3]=.204
    tolerated_speed,_=ready_service.metrics(b,rows,plan)
    assert tolerated_speed["passed"] and abs(tolerated_speed["values"]["hold_speed"]-.204)<1e-9
    rows[50]["dq"][3]=.36
    bad_speed,_=ready_service.metrics(b,rows,plan)
    assert not bad_speed["passed"] and not bad_speed["checks"]["hold_speed"]
    rows[50]["dq"]=np.zeros(29)
    rows[5].pop("support")
    # Field policy records a missing paired support row as an over-limit
    # diagnostic and still returns the executed motion trace.
    missing,_=ready_service.metrics(b,rows,plan)
    assert not missing["passed"] and missing["support_missing_rows"]>=1
    assert missing["checks"]["support_readback_complete"] is False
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
    # Own-body clearance and posture preference are advisory for the
    # field A, while real support/tilt issues still block.
    import view_clearance as vc
    a=dict(feasible=False,issues=["body_clearance","stance_twist","wrist_position","planted_ankles"],
           wrist_mm=12.,ankle_mm=3.5,
           natural_departure=dict(raw_min_mm=-3.,failure="unverified_start_pair"))
    vc.relax_field_view(a)
    assert a["feasible"] and a["issues"]==[] and a["wrist_mm"]==12.
    assert set(a["self_clearance_advisory"]["dropped"])=={"body_clearance","stance_twist","wrist_position","planted_ankles"}
    b=dict(feasible=False,issues=["body_clearance","support_margin","planted_ankles"],wrist_mm=30.,
           ankle_mm=7.,max_tilt_deg=22.)
    vc.relax_field_view(b)
    assert not b["feasible"] and b["issues"]==["support_margin","planted_ankles"]
    # Wider complete backrest rims up to 25% beyond CAD are accepted; grossly
    # oversized, narrow or incomplete rims still reject.
    import rim_width
    for half,ok in ((.24,True),(.262,True),(.29,True),(.30,True),(.33,False),(.20,False)):
        edge=np.array([-half,half]); below=np.linspace(-half,half,160)
        try: rim_width.check_width(edge,.467,below,.00487)
        except ValueError: assert not ok, half
        else: assert ok, half
    return dict(limited_to_two_positions=True,drop_same_result=replayed,
                peak_mm=1000*peak,held_end_identical=True,freeze_same=True,
                self_advisory=True,width_fraction=.25)
if __name__=="__main__":
    print(json.dumps(check(),indent=2))

