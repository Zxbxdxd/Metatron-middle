"""Exercise the field consent/feedback parser using model-only sensor rows.
Only test doubles with byte buffers. No session, DDS, capture, environment
registration, hand output, device or estimator confidence is manufactured.
"""
from pathlib import Path
import hashlib
import json
import struct
import sys
import tempfile
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parent))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import receipts
import binding,ready_service as service,reference,standing_spread,terminal_feedback
from common import HEAD,LENGTH,NS,PROJECT,np,SPREAD,RAISE,WALK,COMPACT,inside,digest,proof_target,acceptable
from scipy.spatial.transform import Rotation


def rows(folder,key):
    with np.load(folder/("simulated-"+key+".npz"),allow_pickle=False) as f:
        values={k:f[k] for k in f.files}
    assert set(values)=={"seq","mapped","q","dq","imu","velocity","fingers","rates","root","anchor"}
    count=len(values["seq"])
    assert all(len(v)==count and np.isfinite(v).all() for v in values.values())
    result=[dict({k:x[i] for k,x in values.items()},commands=np.zeros(12)) for i in range(count)]
    for row in result:
        for k in ("mapped","seq"):row[k]=int(row[k])
    return result


class Buffer:
    """Accept the private framing in memory only. No permission can reach a writer."""
    def __init__(self,rows,fresh):
        self.start=fresh
        self.samples=rows
        self.writes=0
        self.consumed=0
        self.permit=None
        self.answer=b""
    def settimeout(self,t):assert t in (4,service.READBACK_S,service.FIRST_RECEIPT_S)
    def sendall(self,raw):
        assert self.writes==0 and LENGTH.unpack_from(raw)[0]==len(raw)-LENGTH.size
        plan=self.ref=reference.Path(raw[LENGTH.size:])
        ans=struct.pack("<3q",plan.kind,plan.token,plan.count)+plan.sha
        self.answer=LENGTH.pack(len(ans))+ans
        self.writes=1
    def send(self,raw):
        assert self.writes==1 and self.permit is None and not self.answer
        kind,tok,n,epoch,limit,seq=self.permit=HEAD.unpack_from(raw)
        assert (kind,tok,n)==(self.ref.kind,self.ref.token,self.ref.count)
        self.plan=NS(kind=kind,nonce=tok,count=n)
        assert len(self.samples)==n and limit>0 and seq>0 and epoch in (0,1,2,3)
        if epoch==3:assert kind==service.GRIP
        return len(raw)
    def recv(self,n):
        if self.answer:
            value,self.answer=self.answer[:n],self.answer[n:]
            return value
        assert self.permit is not None
        if self.start is not None and self.plan.kind in (SPREAD,RAISE):
            s,self.start=self.start,None
            sample=receipts.packet(self.plan,0,s)
            return HEAD.pack(9,self.plan.nonce,self.plan.kind,s["seq"],self.plan.count,s["mapped"])+sample[HEAD.size:]
        i=self.consumed
        self.consumed+=1
        item=receipts.packet(self.plan,i,self.samples[i])
        assert len(item)<n
        return item


class Simulated(service.Service):
    motion=False
    def alive(self):
        assert isinstance(self.peer,Buffer) and self.ctrl is self.peer
    def current(self):
        return self.fresh
    def capture(self):
        raise AssertionError("no camera in model interface test")
    def bind_buffers(self,fresh,sensors):
        self.fresh=fresh
        self.peer=self.ctrl=Buffer(sensors,fresh)


def run(folder):
    report=json.loads((folder/"model-result.json").read_bytes())
    assert report["test"]=="simulation_only" and not report["device_network"] and not report["physical_writes"]
    assert not report["camera_access"] and report["arm_feedback"]=="hand-xyz"
    assert report["phase"]=="completed_model_diagnostic"
    bundle=binding.verify_local()
    delivery,program,_=binding.load(PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip")
    log=dict(spread_requested=True,track_palms=True)
    with tempfile.TemporaryDirectory() as tmp:
        host=Simulated(Path(tmp),bundle,log,delivery,None)
        before,check,*observed=rows(folder,"O")
        p=service.new_robot(bundle,before)
        p.track_palms=True
        p.prepare()
        plan=standing_spread.plan(p,before)
        plan.correct=terminal_feedback.HAND_XYZ
        host.offer(plan,dict(preview=digest(plan.public)))
        host.bind_buffers(check,observed)
        host.dispatch(plan)
        assert host.spread_verified and log["spread_result"]["passed"] and host.peer.consumed==296
        expected=report["spread"]["values"]
        assert log["spread_result"]["values"]==expected
        # Only the geometry subroutine uses a distant artificial plane.
        # No undeclared observation or chair is sent to a OneCode program.
        frame,ready,*raised=rows(folder,"A")
        assert np.array_equal(frame["anchor"],observed[-1]["anchor"])
        p=service.new_robot(bundle,frame)
        p.prepare()
        from rsi_sim2real.minimal import static
        p.frame="synthetic-non-exposure"
        p.latest=dict(frame_id=p.frame,stale=False)
        p.command_count=0
        p.walker.mounts=p.walker.measured()[1]
        p.walker.native=NS(last=frame["anchor"],ref=static(frame["anchor"]))
        p.track_palms=True
        host.frame=1
        host.view=p.latest
        host.exposure=frame
        host.robot=p
        profiles=binding.normalize(program.document["stages"][1]["cells"][0]["code"])[1]
        i=report["arm_profile"]
        args=dict(observation_id=p.frame,motion="view_ready",profile=profiles[i-1])
        def no_obstacles(robot):
            return np.array([frame["root"]+[2.,0.,0.]]),dict(source="unit_test_no_obstacles")
        with patch.object(service.view_tools,"view_depth",no_obstacles):
            public,plan=host.preview(args,i)
        assert plan and acceptable(public["assessment"]) and public["assessment"]["terminal_envelope"]["available"]
        # Replace a single synthetic point with one inside the end envelope.
        palm=plan.goal["left"]
        def occupied(robot):
            return np.array([palm[:3,3]+palm[:3,0]*.105]),dict(source="negative_test")
        with patch.object(service.view_tools,"view_depth",occupied):
            rejected=service.view_tools.preview_view(p,args["profile"])["assessment"]
        assert not acceptable(rejected) and "observed_hand_clearance" in rejected["issues"]
        plan.public=public
        host.offer(plan,dict(preview=digest(public)))
        host.bind_buffers(ready,raised)
        result,state=host.dispatch(plan)
        assert result["view_ready"] and result["assessment"]["passed"]
        assert result["assessment"]["values"]==report["raise"]["values"]
        raised_values=result["assessment"]["values"]
        assert state["vision"]["stale"] and not state["task"]["success"]
        assert log["after_raise_projection"]=={"left":3,"right":3}
        if (folder/"simulated-W.npz").is_file():
            frame,*compact=rows(folder,"P")
            closed=json.loads((PROJECT/"runs/r3-g0010-13316/job/receipt/tools.json").read_bytes())
            # Supply only the published navigation hint and motion arguments
            # from the closed virtual branch. No camera frame is created.
            view=closed[3]["output"]["observation"]["vision"]
            p=service.new_robot(bundle,frame)
            p.prepare()
            p.frame=view["frame_id"];p.latest=view
            p.command_count=1
            p.walker.mounts=p.walker.measured()[1]
            p.walker.native=NS(last=frame["anchor"],ref=static(frame["anchor"]))
            p.current_environment=np.array([frame["root"]+[2.,0.,0.]])
            host.frame=2;host.view=view;host.robot=p;host.exposure=frame
            public,job=host.compact()
            job.public=public
            host.offer(job,dict(preview=digest(public)))
            host.bind_buffers(frame,compact)
            prep=host.dispatch(job)
            assert prep["ticks"]==len(compact) and prep["body_translation_m"]<=.03
            started,*walk=rows(folder,"W")
            assert np.array_equal(started["q"],compact[-1]["q"])
            public,job=host.stance(closed[4]["args"])
            job.public=dict(public,entry=prep)
            host.offer(job,dict(preview=digest(job.public)))
            host.bind_buffers(dict(started,stationary_prompt=True),walk)
            result,state=host.dispatch(job)
            assert result["entry"]==prep and result["vision_stale"] and state["vision"]["stale"]
            assert log["walk_load"]["reference_ready"] and host.epoch==2
            assert result["actual_xy_m"]==report["walk_result"]["actual_xy_m"]
            assert log["after_walk_projection"]==report["walk_result"]["projected"]
        return dict(source=folder.name,scope="buffer only, artificial depth points, no exposure or custody",
                    spread=log["spread_result"]["values"],raise_metrics=raised_values,
                    readbacks={key:row["count"] for key,row in log["motion_readbacks"].items()},
                    rejected_obstacle=True,walk_result=log.get("walk_result"),visual_registration=None,
                    device_output=0,physical_acceptance=None)


if __name__=="__main__":
    print(json.dumps(inside(run(Path(sys.argv[1]))),indent=2))

