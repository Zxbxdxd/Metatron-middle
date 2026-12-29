"""In-memory operator receipts. No socket, owner, camera, agent or service."""
import copy
import struct
import sys
from pathlib import Path
import tempfile
import shutil
import json
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import np,HEAD,NS,SPREAD,RAISE,COMPACT,WALK,GRIP,clock,inside
import ready_service,receipt_report as review


def reading(t,seq):
    return dict(mapped=t,seq=seq,q=np.zeros(29),dq=np.zeros(29),root=np.zeros(3),velocity=np.zeros(3),
                imu=np.array([1.,0.,0.,0.,0.,0.,0.]),fingers=np.zeros(12),rates=np.zeros(12),
                anchor=np.tile(np.eye(4),(5,1,1)),commands=np.zeros(12))


def packet(plan,index,s,*,token=None,count=None):
    stamp=int(s["mapped"])
    msg=HEAD.pack(plan.kind,plan.nonce if token is None else token,index,s["seq"],
                  plan.count if count is None else count,stamp-500_000)
    header=struct.pack("<12q",int(s["seq"]),1,1,stamp,stamp,stamp,stamp,stamp,stamp,stamp,stamp,8)
    data=np.r_[s["q"],s["dq"],np.zeros(29),s["imu"],s["root"],s["velocity"],
               s["fingers"],s["rates"],np.zeros(12)].astype("<f8")
    return msg+header+data.tobytes()+s["anchor"].astype("<f8").tobytes()+s["commands"].astype("<f8").tobytes()


class Source:
    def __init__(self,samples):
        self.data=iter(samples)
        self.timeouts=[]
    def settimeout(self,t):
        self.timeouts.append(t)
    def recv(self,limit):
        v=next(self.data,b"")
        assert len(v)<limit
        return v


def readings():
    begin=clock()-40_000_000_000
    seq=200
    for k in (SPREAD,RAISE,COMPACT,WALK,GRIP):
        n={SPREAD:296,RAISE:498,COMPACT:405,WALK:162,GRIP:424}[k]
        plan=NS(kind=k,nonce=13,count=n)
        def at(i):return reading(begin+(i+1)*20_000_000,seq+i+1)
        def emit(i):return packet(plan,i,at(i))
        one=[emit(i) for i in range(n)]
        audit={}
        stream=Source(one)
        assert len(ready_service.collect_motion(stream,plan,audit,waiting_for_key=True))==n
        assert stream.timeouts==[67,12]
        broken=Source([])
        try:ready_service.collect_motion(broken,plan,{},waiting_for_key=True)
        except ValueError:pass
        else:raise AssertionError("empty first read accepted")
        assert broken.timeouts==[67,12]
        assert audit["count"]==n and audit["last_seq"]==seq+n and audit["complete"]
        for bad in (b"",one[22],one[24],one[23][:-1],packet(plan,23,at(22)),
                    packet(plan,23,at(23),token=12),packet(plan,23,at(23),count=n-1),
                    packet(plan,23,dict(at(23),mapped=at(21)["mapped"]))):
            audit={"complete":False}
            try:ready_service.collect_motion(Source([*one[:23],bad]),plan,audit)
            except ValueError:pass
            else:raise AssertionError("truncated or stale feedback was accepted")
            assert audit["last_seq"]==seq+23 and audit["count"]==23 and not audit["complete"]
            assert audit["last_observation"]["seq"]==seq+23 and audit["stopped"]
            inside(audit)


def foot_feedback(path):
    raw=path.read_bytes()
    message,s=ready_service.feedback(Source([raw]))
    p=s['support']
    assert message[0]==RAISE and s["mapped"]-p["vio_ns"]==70_469_736
    assert p["before_ns"]<p["vio_ns"]<p["after_ns"]<=s["mapped"]
    assert len(p["xy_m"])==4
    packet=ready_service.FOOT_FRAME
    fields=packet.unpack_from(raw,ready_service.MESSAGE)
    for field,bad in [(0,s["seq"]+1),(1,p["vio_ns"]+1),(2,p["vio_ns"]+1000),
                      (3,p["after_ns"]+3_000_000),(4,float("nan"))]:
        data=list(fields);data[field]=bad
        try:ready_service.feedback(Source([raw[:ready_service.MESSAGE]+packet.pack(*data)]))
        except ValueError:pass
        else:raise AssertionError("wrong support evidence")
    print("PASS timed native feedback, sensor time preserved, invalid pairs refused")

def operator_wait(path):
    old=review.locate("7rkxuzdp")
    prior=review.analyze(old)
    r=review.load(old,"receipt.json",True)
    assert prior["verified_files"] and prior["reason"]=="prestart_task_channel_closed" and not prior["start_key"]
    assert r["tool_error"]=="TimeoutError" and r["native"]["body_attempts"]==0 and r["captures"]==0
    assert 90.<=1.e-9*(r["native"]["end_ns"]-r["native_launch_ns"])<91.
    data=path.read_bytes()
    status=[data[i:i+HEAD.size] for i in range(0,len(data),HEAD.size)]
    assert len(status)==13
    t=HEAD.unpack(status[-1])[-1]
    fresh=reading(t+3_000_000_000,1000)
    init=HEAD.pack(0,0,0,fresh["seq"],151,0)+packet(NS(kind=RAISE,nonce=77,count=100),0,fresh)[HEAD.size:]
    def read(rows,record,owner=lambda:None):
        sk=Source(rows)
        def virtual_clock():
            return HEAD.unpack(sk.current)[-1]+1_000_000
        def receive(n):
            sk.current=next(sk.data,b"")
            assert len(sk.current)<n
            return sk.current
        sk.recv=receive
        answer=ready_service.initialization_feedback(sk,record,owner,now=virtual_clock)
        assert sk.timeouts==[90]
        return answer
    evidence={}
    header,measurement=read(status+[init],evidence)
    assert header[0]==0 and header[4]==151 and measurement["seq"]==fresh["seq"]
    assert evidence["waiting_for_s"]["status_count"]==13
    def lost():raise ValueError("lost_custody")
    for sequence,guard in ((status,lambda:None),([status[0],status[0],init],lambda:None),
                          ([HEAD.pack(9,1,1,1,2,3),init],lambda:None),([status[0],init],lost)):
        try:read(sequence,{},guard)
        except ValueError:pass
        else:raise AssertionError("bad standby state")
    try:ready_service.initialization_feedback(Source([status[0]]),{},lambda:None,now=lambda:t)
    except ValueError:pass
    else:raise AssertionError("stale waiting status accepted")
    try:ready_service.feedback(Source([status[0]]))
    except ValueError:pass
    else:raise AssertionError("waiting status advanced task")
    print("PASS 7rkxuzdp observed 90s prestart timeout; 120s virtual wait, then synthetic initialization, no output")

def archived():
    last=review.analyze(review.locate("52ybgdp5"))
    assert last["verified_files"] and last["delivery_unknown"]["committed"] is False
    title=review.headline(last)
    assert "67/525，回读 67" in title and "策略写入送达未知" in title
    assert not last["progress"]["lift_complete"] and not last["progress"]["second_view"]
    waiting=review.analyze(review.locate("tw6683oc"))
    assert "支撑余量不足" in review.headline(waiting) and waiting["reason"]=="policy_heartbeat_lost"
    assert "观测未返回" in review.headline(review.analyze(review.locate("m6959qx1")))
    fault=review.analyze(review.locate("gm22p0vp"))
    assert any("未发送" in s and "8.11°" in s for s in review.explain(fault))
    for run,segment,n in (("kd4tmyf2","终点保持",615),("t2zeo_tf","抬升段",124),("ll0z4go_","抬升段",218)):
        item=review.analyze(review.locate(run))
        p=item["progress"]
        assert item["verified_files"] and p["lift_segment"]==segment
        assert not p["lift_complete"] and not p["second_view"] and p["lift_submitted"]==n
        assert p["lift_readbacks"]==n-1 and p["stance_stop"]=="planted_ankle_shift"
    for run,request,prompt,count in (("uh5_enzk",False,False,0),("1z0jh7y4",True,False,0),
                                     ("hyepg5pk",True,True,0),("ct0yzp8a",True,True,81)):
        item=review.analyze(review.locate(run))
        p=item["progress"]
        assert item["verified_files"] and p["lift_request"] is request and p["lift_prompt"] is prompt
        assert p["lift_submitted"]==count and not p["second_view"] and not p["grip_verified"]
        assert not p["lift_complete"] and not p["grip_submitted"]
    source=review.locate("07c6in6t")
    with tempfile.TemporaryDirectory() as tmp:
        d=Path(tmp)
        for f in ("policy.bin","writes.bin","task.json","return-audit.json","native.json",
                  "progress.bin","offer-8.json","receipt.json"):
            shutil.copyfile(source/f,d/f)
        original=review.load(d,"receipt.json",True)
        audit=review.load(d,"return-audit.json",True)
        audit["files"]["progress.bin"]=review.digest(d/"progress.bin")
        original["audit"]=audit
        last=list(review.read_rows(d,"progress.bin",review.STEP))[-2]
        rb=dict(kind=8,count=22,token=last[1],last_submit_ns=last[-1],planned=296)
        original["motion_readbacks"]={"8":rb}
        (d/"return-audit.json").write_text(json.dumps(audit))
        def write(row):
            (d/"receipt.json").write_text(json.dumps(row))
        write(original)
        result=review.analyze(d)
        assert result["phases"][0]["readbacks"]==22 and result["phases"][0]["count"]==23
        assert result["delivery_unknown"]["row"]==2576 and not result["exit_key"]
        for change in ({"count":24},{"count":23},{"token":1},{"planned":32},{"last_submit_ns":0}):
            write(dict(original,motion_readbacks={"8":{**rb,**change}}))
            try:review.analyze(d)
            except ValueError:pass
            else:raise AssertionError("inconsistent readback")
        write(original)
        with (d/"progress.bin").open("ab") as f:f.write(b"x")
        try:review.analyze(d)
        except ValueError:pass
        else:raise AssertionError("unverified progress")

def transitions():
    origin=reading(clock(),1)
    host=ready_service.Service(None,None,{},None,None)
    host.frame=2
    host.epoch=1
    plan=NS(kind=WALK,epoch=1,deadline=clock()+5_000_000_000)
    late=dict(origin,stationary_prompt=False)
    ok=dict(origin,stationary_prompt=True)
    with patch.object(host,"current",side_effect=[late,late,ok]):
        host.before_walk_load(plan,origin)
    assert host.record["walk_load"]["queries"]==3 and host.record["walk_load"]["reference_ready"]
    with patch.object(host,"current",side_effect=[dict(ok,root=ok["root"]+[.006,0.,0.]),ok]):
        host.before_walk_load(plan,origin)
    assert host.record["walk_load"]["queries"]==2 and not host.issued
    q=origin["q"].copy();q[28]=.018
    with patch.object(host,"current",side_effect=[dict(ok,q=q),ok]):
        host.before_walk_load(plan,origin)
    assert host.record["walk_load"]["queries"]==2 and not host.issued
    for sample in [dict(ok,q=np.ones(29)),dict(ok,anchor=ok["anchor"]+.001),dict(ok,dq=np.ones(29))]:
        with patch.object(host,"current",return_value=sample):
            try:host.before_walk_load(plan,origin)
            except ValueError as exc:assert str(exc)=="walk_origin_changed"
            else:raise AssertionError("displaced start")
    before=clock()
    plan.deadline=before+90_000_000
    with patch.object(host,"current",return_value=late),patch.object(ready_service,"clock",
         side_effect=[before,before,before+90_000_000]):
        try:host.before_walk_load(plan,origin)
        except ValueError as exc:assert str(exc)=="waiting_for_static_reference"
        else:raise AssertionError("unconfirmed static prompt")
    assert not host.record["walk_load"]["reference_ready"] and not host.issued
    host.exposure=origin;host.hold_basis=dict(origin,seq=origin["seq"]+1)
    assert host.motion_basis(NS(kind=WALK))["seq"]==origin["seq"]+1
    assert host.motion_basis(NS(kind=RAISE)) is origin
    host.frame=1
    assert host.motion_basis(NS(kind=WALK)) is origin


if __name__=="__main__":
    if len(sys.argv)>1:
        foot_feedback(Path(sys.argv[1]))
        operator_wait(Path(sys.argv[1]).with_name("wait-s.bin"))
    readings()
    transitions()
    archived()
    print("PASS O/A/P/W/G receipt order and interruption, partial readback, identity and altered progress")

