"""Recorded frame through frozen OneCode request and private A packet.
No SDK, sockets, keys or output. Post-frame translation is synthetic, not
a claim that the original failed trial would have reached an accepted key.
"""
import sys,struct,tempfile,json
from pathlib import Path
from copy import deepcopy
sys.path[:0]=[str(Path(__file__).resolve().parents[1]),str(Path(__file__).resolve().parent)]
from common import *
import binding,receipt_report as rr,local_diagnosis as ld,ready_service as svc,session,reference
from port import Port
from sensor_bridge import Buffer

def denied(call):
    try:call()
    except ValueError:return
    raise AssertionError("invalid start accepted")

class Boundary(Buffer):
    def __init__(self):
        super().__init__([],None)
        self.offered=None
    def send(self,raw):
        assert self.writes==1 and not self.answer and self.offered is None
        assert len(raw) in (HEAD.size+49*8,HEAD.size+50*8)
        h=HEAD.unpack_from(raw)
        assert h[:4]==(RAISE,self.ref.token,self.ref.count,1)
        tail=raw[HEAD.size+48*8:]
        self.yaw_mask=struct.unpack_from("<q",tail,8)[0] if len(tail)==16 else 0
        self.offered=(h,raw[HEAD.size:HEAD.size+48*8],struct.unpack_from("<d",tail)[0])
        return len(raw)
    def recv(self,n):
        if self.answer:return super().recv(n)
        assert self.offered is not None
        raise ValueError("test_stop_before_any_key")

class Recorded(svc.Service):
    motion=False
    def capture(self):
        assert not self.frame and not self.seen
        folder=self.source/'frame-1'
        s=ld.read_sample(folder,'planning-input.json')
        view=rr.load(folder/'approach','sensor.json',True)['vision']
        self.frame=1;self.seen.add(view["frame_id"])
        self.view=view;self.exposure=s
        p=svc.new_robot(self.bundle,s)
        self.robot=svc.attach_environment(p,s,folder/"approach",view,0)
        p.passive_fingers=p.track_palms=True
        self.record["views"]=[dict(frame_id=p.frame,exposure_seq=s["seq"])]
        self.last=svc.public(p,view)
        return self.last
    def current(self):
        self.counter+=1
        s=self.exposure
        if self.source.name.endswith(("4jbpupee","0g26yhe1","8iect9va","0q3x_hnw","tw6683oc","8bs79244","52ybgdp5")):
            measured=rr.load(self.source,"receipt.json",True)["lift_plans"][0]["start"]
            r={k:np.array(v) if isinstance(v,list) else v for k,v in measured.items()}
            return dict(r,seq=r["seq"]+self.counter-1,mapped=r["mapped"]+(self.counter-1)*20_000_000)
        return dict(s,seq=s["seq"]+self.counter,mapped=s["mapped"]+20_000_000*self.counter,
                    root=s["root"]+[self.shift+(self.drift if self.issued_test else 0.),0,0])
    def alive(self):
        assert isinstance(self.peer,Boundary) and self.peer is self.ctrl
    def dispatch(self,plan):
        assert not self.issued and self.frame==1 and self.epoch==0 and plan.kind==RAISE
        self.issued_test=True
        self.plan=plan
        return super().dispatch(plan)

def support_wait(b,info):
    d=rr.locate("0q3x_hnw")
    assert rr.analyze(d)["verified_files"]
    for variant in ("quiet","not_ready","anchor_changed"):
        with tempfile.TemporaryDirectory() as tmp:
            host=Recorded(Path(tmp),b,dict(track_palms=True,full_grip=True),info,None)
            host.source=d;host.counter=0;host.capture()
            start=host.current()
            s=host.robot
            assert svc.standing_spread.support_sample(s,s.prepare().k)["static_margin_mm"]<0.
            tick=[0]
            def wait(interval):tick[0]+=round(1e9*interval)
            def sample():
                r=dict(start,seq=start["seq"]+tick[0]//1_000_000,mapped=start["mapped"]+tick[0])
                if variant=="anchor_changed":r["anchor"]=r["anchor"]+.01
                return r
            host.current=sample
            call=lambda:host.settled_lift_sample(s,start,now=lambda:tick[0],wait=wait)
            if variant=="anchor_changed":denied(call)
            elif variant=="not_ready":assert call() is None and not host.record["stance_wait"]["settled"]
            else:
                # Isolate scheduling and use a virtual, continuously settled
                # interval. Never turn this synthetic result into an offer.
                from unittest.mock import patch
                def observe(robot,k):
                    return dict(seq=robot.seq,mapped_ns=robot.ns,quiet=True,
                                static_margin_mm=20. if tick[0]>200_000_000 else 0.,sole_gap_mm=0.)
                with patch.object(svc.standing_spread,"support_sample",observe):
                    assert call()["mapped"]-start["mapped"]>=750_000_000
                assert host.record["stance_wait"]["settled"]
            assert not host.issued and not host.confirmed and len(host.seen)==1
            denied(call)
    print("PASS bounded stance wait, single frame, no action; synthetic recovery and refusal")

def knee_check(proc,plan,origin):
    # Closest archived measured q and IMU immediately before rejection.
    # VIO direction was not recorded; retain the planning base in this test.
    d=proc.source
    when=next(r["monotonic_ns"] for r in map(json.loads,(d/"field.jsonl").read_text().splitlines())
              if r["event"]=="failure")
    wire=max((r for r in rr.read_rows(d,"writes.bin",rr.WIRE) if r[0] in (1,2) and r[12] and r[5]<when),
             key=lambda r:r[5])
    fresh=dict(origin,q=np.array(wire[13:42]),imu=np.array(wire[-7:]),dq=np.array(wire[42:71]),
               seq=wire[2],mapped=wire[5])
    assert when-wire[5]<2_500_000 and not svc.same_pose(fresh,plan.start,translation=plan.common_m)
    assert svc.same_pose(fresh,plan.start,translation=plan.common_m,lift=True)
    assert proc.checked_raise_start(plan,plan.start,fresh) is fresh
    bad=deepcopy(fresh);bad["q"][15]+=.03
    denied(lambda:proc.checked_raise_start(plan,plan.start,bad))
    print("PASS knee FK near rejected A",when-wire[5],"ns before prior error; no original key or VIO replay")

def wrist_check(proc,plan):
    d=proc.source
    event=next(e for e in map(json.loads,(d/"field.jsonl").read_text().splitlines())
               if e["event"]=="failure")
    at=event["monotonic_ns"]
    wire=max((r for r in rr.read_rows(d,"writes.bin",rr.WIRE) if r[0] in (1,2) and r[5]<at),
             key=lambda r:r[5])
    delta=rr.load(d,"task.json")["rejection_delta"]
    assert delta["joint_index"]==21 and plan.yaw_mask==1
    # Original encoder and IMU near the rejected key. Translation direction
    # and digit packets are missing. Simulate the reported shift along X.
    s=dict(plan.start,seq=wire[2],mapped=wire[5],q=np.array(wire[13:42]),dq=np.array(wire[42:71]),
           imu=np.array(wire[-7:]),root=plan.start["root"]+[delta["translation_mm"]*.001,0,0])
    assert at-wire[5]<8_000_000
    assert not svc.same_pose(s,plan.start,translation=plan.common_m,lift=True)
    assert svc.same_pose(s,plan.start,translation=plan.common_m,lift=True,yaw_mask=plan.yaw_mask)
    assert proc.checked_raise_start(plan,plan.start,s) is s
    for name,j,v in [("q",28,.018),("q",21,.021),("q",19,.011),("q",15,.016),("fingers",1,.001)]:
        bad=deepcopy(s);bad[name][j]=plan.start[name][j]+v
        assert not svc.same_pose(bad,plan.start,translation=plan.common_m,lift=True,yaw_mask=plan.yaw_mask)
    assert not svc.yaw_allowance(dict(plan.raw["assessment"],swept_gap_m=.052))
    print("PASS left wrist only; nearest feedback age ns",at-wire[5],"yaw delta rad",
          s["q"][21]-plan.start["q"][21],"radius",plan.raw["assessment"]["wrist_yaw_radius_m"])

def support_limits(bundle):
    import site_support
    from unittest.mock import patch
    # The last transmitted pose in gm22p0vp, before the target-angle
    # refusal. Translation and digits use the initial sample, since the
    # wire receipt contains only joint/IMU measurements.
    d=rr.locate("gm22p0vp")
    report=rr.analyze(d)
    assert report["verified_files"] and report["angle_fault"]["source"]=="target"
    last=[r for r in rr.read_rows(d,"writes.bin",rr.WIRE) if r[0]==1][-1]
    s=ld.read_sample(d,"takeover-sample.json")
    s.update(seq=last[2],mapped=last[5],q=np.array(last[13:42]),dq=np.array(last[42:71]),
             imu=np.array(last[-7:]))
    p=svc.new_robot(bundle,s);k=p.prepare().k
    assert svc.standing_spread.support_sample(p,k)["static_margin_mm"]<0
    try:_,result=site_support.measured(k,p.body())
    except ValueError as ex:assert str(ex)=="insufficient_sole_points"
    else:assert result["static_margin_mm"]<0
    feet=list(k.poses(p.body())[:2])
    feet[0]=(feet[0][0]+np.array([0.,0.,.2]),feet[0][1])
    denied(lambda:site_support.footprint(k,feet))
    with patch.object(site_support.site,"fingerprint",return_value="wrong"):
        denied(site_support.native_feet.__wrapped__)
    print("PASS angle-event stance, lifted foot and wrong model cannot certify a start")

def admissible_advisory(a, name):
    return (a.get("feasible") is True and a.get("issues")==[] and
            name in (a.get("self_clearance_advisory") or {}).get("dropped",[]))


def run(path):
    b=binding.verify_local()
    info,program,api=binding.load(path)
    support_limits(b)
    support_wait(b,info)
    for key,shift,drift in (("tw6683oc",0.,0.),("8bs79244",0.,0.),("52ybgdp5",0.,0.),
                            ("8iect9va",0.,0.),("0g26yhe1",0.,0.),
                            ("hyepg5pk",0.,.015295516),("1z0jh7y4",.008,.010),
                            ("uh5_enzk",0.,0.),("4jbpupee",0.,0.)):
        d=rr.locate(key)
        history=rr.analyze(d)
        assert history["verified_files"] and history["captures"]==1
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)
            proc=Recorded(out,b,dict(track_palms=True,full_grip=True),info,None)
            proc.peer=proc.ctrl=Boundary()
            proc.source=d;proc.counter=0;proc.issued_test=False
            proc.shift=shift;proc.drift=drift
            port=Port(out,proc,program,api)
            result=port.run()
            calls=[x["tool"] for x in port.ledger]
            if proc.peer.offered is None:
                for line in (out/"field.jsonl").read_text().splitlines():
                    x=json.loads(line)
                    if x.get("event")=="failure":print(x.get("detail",x))
            assert calls==["observe","preview_bimanual","move_bimanual"] and len(proc.seen)==1
            assert not result["physical_success"] and proc.peer.consumed==0
            plan=proc.plan
            h,proof,room=proc.peer.offered
            assert proof==proof_target(plan.start) and h[5]==plan.start["seq"]>proc.exposure["seq"]
            assert proc.record["motion_readbacks"]["1"]["stopped"]=="test_stop_before_any_key"
            assert room==plan.common_m and drift<=room<=svc.MAX_COMMON_M
            assert np.array_equal(plan.start["anchor"],proc.exposure["anchor"])
            a=plan.raw["assessment"]
            if key in ("tw6683oc","8bs79244","52ybgdp5"):
                recorded=rr.load(d,"receipt.json",True)["lift_plans"][0]
                assert plan.raw["sha256"]==recorded["reference_sha256"]
                assert plan.yaw_mask==proc.peer.yaw_mask
                assert not proc.record.get("stance_wait")
            if key=="tw6683oc":
                review=a["sole_review"]
                assert recorded["issues"]==["support_margin"] and review["used"] and review["knots"]==269
                assert 0<review["original_com_mm"]<6<min(a["com_margin_mm"],a["capture_margin_mm"])
                assert a["com_margin_mm"]==review["com_mm"] and plan.count==483
                print("PASS native sole review",review)
            if key=="8bs79244":wrist_check(proc,plan)
            if key=="0g26yhe1":
                # Own-body start clearance is now recorded as advisory; the
                # nominal path is accepted without the former lateral detour.
                assert admissible_advisory(a, "body_clearance")
                assert a["natural_departure"]["failure"]=="unverified_start_pair"
            if key=="4jbpupee":
                assert admissible_advisory(a, "body_clearance")
                assert plan.start["seq"]==rr.load(d,"receipt.json")["lift_plans"][0]["start"]["seq"]
            if key=="uh5_enzk":
                # Own-body and small IK foot excursion are advisory now; the
                # nominal first candidate is accepted without a detour.
                assert admissible_advisory(a, "body_clearance")
                assert "planted_ankles" in a["self_clearance_advisory"]["dropped"]
            assert a["swept_gap_m"]>=.032+room and a["feasible"] and a["issues"]==[]
            origin=proc.current()
            if key=="8iect9va":knee_check(proc,plan,origin)
            bad=dict(origin,anchor=origin["anchor"]+.0001)
            denied(lambda:svc.view_start_robot(b,proc.robot,proc.exposure,bad))
            bad=dict(origin,root=proc.exposure["root"]+[.1,0,0])
            denied(lambda:svc.view_start_robot(b,proc.robot,proc.exposure,bad))
            denied(lambda:proc.checked_raise_start(plan,plan.start,bad))
            test_data=dict(lift_start=dict(room_m=room,translation_at_key_m=drift,local_fk_at_key_m=0.,
                                           yaw_mask=proc.peer.yaw_mask))
            grant=rr.load(out,"offer-1.json",True)
            session.check_lift_receipt(proc.record,test_data,grant,origin)
            denied(lambda:session.check_lift_receipt(proc.record,test_data,dict(grant,start_binding=''),origin))
            print("PASS",key,calls,"A",plan.count,"measured_waist",a.get("measured_waist_prior",False),
                  "curve_mm",a.get("departure_curve_mm",0),"simulated_shift_mm",shift*1000,
                  "simulated_drift_mm",drift*1000,"no key, no motion")
if __name__=="__main__":run(Path(sys.argv[1]))
