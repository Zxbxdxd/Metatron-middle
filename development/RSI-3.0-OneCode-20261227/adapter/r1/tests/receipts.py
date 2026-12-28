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


def archived():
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


if __name__=="__main__":
    readings()
    transitions()
    archived()
    print("PASS O/A/P/W/G receipt order and interruption, partial readback, identity and altered progress")

