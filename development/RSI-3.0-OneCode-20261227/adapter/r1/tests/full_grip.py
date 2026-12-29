"""The frozen g0010 program and real planner with private in-memory transport.
Uses archived synthetic readbacks, virtual depth, and a no-contact hand echo.
No DDS, hardware, image acquisition or independent success signal.
"""
import json,sys,tempfile,contextlib,io
from pathlib import Path
from unittest.mock import patch
sys.path[:0]=[str(Path(__file__).resolve().parents[1]),str(Path(__file__).resolve().parent)]
from common import *
import chain,binding,ready_service as service,sensor_bridge as bridge,standing_spread,terminal_feedback
import grip_session
from geometry_preview import placement
from port import Port
from torso_target import level_torso

DATA=ROOT/"data/validation/r1-field-20261228-07c6in6t/raw/model-walk-p-c"
SRC=PROJECT/"runs/r3-g0010-13316/job/receipt/tools.json"
PINS={"O":"0c595b3d17d431318a1f03243d3e6286bdf9f6fb9ec69acaf790bcdc4dd24d12",
      "A":"798fb1c550c7b384a3b724c70df323cfc25aff590848aa9987f7695a6c6b87f1",
      "P":"de1ff0201129311a0e3bb41ffe99e953b67455836649b379e7e5d1298d21a37b",
      "W":"9d2054d029d31f9f4d51949c190e93cbe391cf188d550392b0edd80be7fa3ca8"}

def depth(p):
    return np.array([p.records()["base"][:3,3]+[2.,0.,0.]]),dict(source="unit_test_distant_point")

class Exercise(bridge.Simulated):
    def setup(self,reposition,retained=False):
        self.reposition=reposition
        self.inputs=json.loads(SRC.read_bytes())
        self.moves=[]
        self.ch=iter([0,3,5] if reposition else [0,5])
        self.settled=False
        self.saved={k:bridge.rows(DATA,k) for k in PINS if k!="O" or self.spread_requested}
        if retained:
            # Measured-shape fixture only. Keep this value throughout all
            # unloaded readbacks instead of silently straightening it at W.
            self.retained_channel=12
            for rows in self.saved.values():
                for sample in rows:sample["fingers"][11]=.236
        self.active=True
        if not self.spread_requested:
            assert not self.spread_offered and not self.spread_verified and "O" not in self.saved
            return
        s=self.saved["O"][0]
        p=service.new_robot(self.bundle,s)
        p.prepare()
        p.track_palms=p.passive_fingers=True
        plan=standing_spread.plan(p,s)
        plan.correct=terminal_feedback.HAND_XYZ
        self.offer(plan,dict(preview=digest(plan.public)))
        self.dispatch(plan)
        assert self.spread_verified
    def capture(self):
        from rsi_sim2real.minimal import static
        assert self.frame==self.epoch and self.spread_verified==self.spread_requested and not self.issued
        idx=next(self.ch)
        if self.frame:
            assert self.view["stale"] is True
        if idx==5 and self.reposition:assert self.settled and self.frame==2
        item=self.inputs[idx]["output"]["observation"]
        view=clone(item["vision"])
        if idx==5:
            # Sequence advances at 1 kHz during the synthetic quiet interval,
            # so an old frame index must never be recycled after W.
            s=chain.sample(self.bundle,item,self.record.get("landing",{}).get("seq",1800)+100)
            if self.retained_channel:s["fingers"][11]=.236
            s["mapped"]=40_000_000_000
            five=service.new_robot(self.bundle,s).walker.measured()[0]
            s["anchor"]=five if self.reposition else level_torso(five)
        else:
            s=self.saved["A" if not idx else "P"][0]
        p=service.new_robot(self.bundle,s)
        p.prepare()
        p.walker.mounts=p.walker.measured()[1]
        p.walker.native=NS(last=s["anchor"],ref=static(s["anchor"]))
        p.current_environment=depth(p)[0]
        p.track_palms=p.passive_fingers=not idx
        p.frame=view["frame_id"];p.latest=view;p.command_count=self.epoch
        self.robot=p;self.view=view;self.exposure=s;self.hold_basis=s;self.frame+=1
        assert p.frame not in self.seen
        self.seen.add(p.frame)
        self.record["captures"]=self.frame
        self.record.setdefault("views",[]).append(dict(frame_id=p.frame,exposure_seq=s["seq"],
            registered=service.registered(view),quiet=bool(p.ready),missing=[] if idx else ["chair","left","right"],
            placement=placement(view) if idx else None))
        self.last=service.public(p,view)
        return self.last
    def current(self):
        peer=getattr(self,"peer",None)
        if (getattr(getattr(peer,"ref",None),"kind",None)==COMPACT and
                peer.consumed>=len(peer.samples) and getattr(self,"_compact_end",None) is not None):
            return dict(self._compact_end,stationary_prompt=True)
        return self.fresh
    def dispatch(self,plan):
        k=plan.kind
        self.moves.append(k)
        if k in (RAISE,SPREAD):
            _,fresh,*sensor=self.saved["O" if k==SPREAD else "A"]
        elif k in (WALK,COMPACT):
            fresh,*sensor=self.saved["W" if k==WALK else "P"]
            if k==COMPACT:self._compact_end=sensor[-1]
            fresh=dict(fresh,stationary_prompt=True)
        elif k==GRIP:
            assert plan.raw["observation_id"]==self.view["frame_id"]==plan.frame
            assert self.frame==2+int(self.reposition)
            fresh=dict(self.exposure,seq=self.exposure["seq"]+1,mapped=40_010_000_000)
            if self.retained_channel:
                assert abs(plan.parts[0][1][0,11]-.236)<.001
            if self.reposition:
                original=self.record["walk_result"]["frame_invalidated"]
                self.record["walk_result"]["frame_invalidated"]=self.view["frame_id"]
                try:grip_session.evidence(self,plan)
                except ValueError:pass
                else:raise AssertionError("old walk frame admitted")
                finally:self.record["walk_result"]["frame_invalidated"]=original
            sensor=[]
            for ref,digits in plan.parts:
                for q in digits:
                    j=len(sensor)+1
                    sensor.append(dict(fresh,seq=fresh["seq"]+j,mapped=fresh["mapped"]+20_000_000*j,
                                       fingers=q.copy(),commands=q.copy()))
            assert len(sensor)==plan.count and len(plan.parts)==5
        else:raise AssertionError(k)
        self.bind_buffers(fresh,sensor)
        if k!=WALK:
            result=super().dispatch(plan)
        else:
            prev=service.wait_landing
            def settle(last,current):
                t=[0]
                def sleep(seconds):t[0]+=int(seconds*1e9)
                def sample():
                    return dict(last,seq=last["seq"]+t[0]//1_000_000,mapped=last["mapped"]+t[0],
                                dq=np.zeros(29),velocity=np.zeros(3),imu=np.r_[last["imu"][:4],0.,0.,0.],
                                stationary_prompt=True)
                final,proof=prev(last,sample,now=lambda:t[0],wait=sleep)
                self.settled=True
                return final,proof
            with patch.object(service,"wait_landing",settle):
                result=super().dispatch(plan)
        assert self.peer.consumed==plan.count
        return result

def landing_checks():
    last=dict(seq=1,mapped=1_000_000_000,anchor=np.tile(np.eye(4),(5,1,1)),q=np.zeros(29),
              dq=np.zeros(29),velocity=np.zeros(3),imu=np.array([1,0,0,0,0,0,0.]))
    for cause in ("motion","different_anchor","repeated","jump","not_holding","short","eventually_ready"):
        t=[0];n=[0]
        def advance(duration):t[0]+=40_000_000
        def current():
            n[0]+=1
            if cause=="repeated":return last
            s=dict(last,seq=n[0]+1,mapped=last["mapped"]+t[0],stationary_prompt=cause!="not_holding")
            if cause=="motion" or (cause=="eventually_ready" and n[0]<7):s["dq"]=np.ones(29)
            if cause=="different_anchor":s["anchor"]=last["anchor"]+.01
            if cause=="jump":s["mapped"]=last["mapped"]+5*t[0]
            if cause=="short" and n[0]%10==0:s["dq"]=np.ones(29)
            return s
        try:s,proof=service.wait_landing(last,current,now=lambda:t[0],wait=advance)
        except ValueError:
            assert cause!="eventually_ready",cause
        else:
            assert cause=="eventually_ready" and proof["quiet_s"]>=.5 and n[0]>=20

def run(path):
    landing_checks()
    assert signature(SRC)=="94db2348d6c9f5a7fa726e54735d43dbaf267365c3ceb2a76d0068eddf0f387a"
    for k,d in PINS.items():assert signature(DATA/f"simulated-{k}.npz")==d
    info,program,api=binding.load(path)
    bundle=binding.verify_local()
    for move,retained,spread in ((False,False,False),(True,False,False),(False,True,False),
                                 (True,True,False),(False,False,True),(True,True,True)):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp)
            log=dict(spread_requested=spread,track_palms=True,full_grip=True)
            s=Exercise(out,bundle,log,info,None)
            s.setup(move,retained)
            port=Port(out,s,program,api)
            with patch.object(service.view_tools,"view_depth",depth):
                result=port.run()
            print("fixture",move,result,"commands",s.moves)
            if result["dispatch"]!="complete":
                for row in (out/"field.jsonl").read_text().splitlines():
                    x=json.loads(row)
                    if x.get("event")=="failure":print(x.get("detail",x))
            assert result["dispatch"]=="complete" and not result["physical_success"] and not result["program_verified"]
            assert s.moves==([SPREAD] if spread else [])+([RAISE,COMPACT,WALK,GRIP] if move else [RAISE,GRIP])
            assert (out/"offer-8.json").exists()==spread
            assert s.frame==len(s.seen)==2+int(move) and result["exposures"]==s.frame
            assert result["outcome"]["reason"]=="grasp_unconfirmed"
            record=json.loads((out/"grip-readback.json").read_bytes())
            assert not record["independent_confirmation"] and not record["encoder_resistance"]
            assert [v["phase"] for v in record["readbacks"]]==list(PHASES)
            assert record["readbacks"][-1]["at_step"]==log["motion_readbacks"]["3"]["count"]
            log["onecode"]=result
            # Synthetic bookkeeping only. The separate hand ledger tests cover
            # the two writes, uncertain delivery and partial-pair prefixes.
            counts=[0]*9;keys=[0]*9
            for n,kind in enumerate(s.moves,1 if spread else 2):
                counts[kind]=log["motion_readbacks"][str(kind)]["count"]
                keys[kind]=n*10_000_000_000
            keys[GRIP]=65_000_000_000
            grant=json.loads((out/"offer-3.json").read_bytes())
            task=dict(counts=counts,motion_keys_ns=keys,capture_keys_ns=[15_000_000_000,25_000_000_000,
                55_000_000_000 if move else 0],grip_phases=grant["lengths"],hold_warning=False,hold_samples=51,
                first_hold_ns=76_000_000_000,last_hold_ns=77_000_000_000,grip_committed=True)
            native=dict(unknown=False,finger_unknown=False,key_S_ns=1,key_X_ns=78_000_000_000,
                        reason="operator_exit",end_ns=79_000_000_000)
            digits=dict(verified_pairs=counts[GRIP],verified=True)
            summary=grip_session.summarize(log,task,native,grant,digits)
            altered=keys.copy()
            altered[SPREAD]=0 if spread else 10_000_000_000
            try:grip_session.summarize(log,dict(task,motion_keys_ns=altered),native,grant,digits)
            except ValueError:pass
            else:raise AssertionError("O authority did not match the selected route")
            assert summary["motion_complete"] and summary["physical_acceptance"] is None
            assert not grip_session.summarize(log,task,dict(native,finger_unknown=True),grant,digits)["motion_complete"]
            assert not grip_session.summarize(log,dict(task,hold_samples=0),native,grant,digits)["motion_complete"]
            assert port.call("move_bimanual",plan_id=record["plan_id"])["dispatch"]=="none"
            print("PASS", "O-V-A" if spread else "V-A", "walk" if move else "direct", "retained" if retained else "open",
                  [p["at_step"] for p in record["readbacks"]],"no contact, no device")
if __name__=="__main__":run(Path(sys.argv[1]))

