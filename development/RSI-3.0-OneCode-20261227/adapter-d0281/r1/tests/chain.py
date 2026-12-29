"""Local contract checks on closed receipts. No DDS, GPU, camera, service or actuator replay."""
from pathlib import Path
import sys
import os
os.environ["CUDA_VISIBLE_DEVICES"]=""
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
from reference import Lane,path_bytes,Path as PathData, PROMPT_BYTES
from ready_service import new_robot,walk_path,view_tools
from scipy.spatial.transform import Rotation
import tempfile

def sample(bundle,obs,seq):
    from planning import rad_to_revo
    st=obs["robot"]
    base=np.array(st["base_T"])
    s=dict(seq=seq,mapped=1_000_000_000*seq,root=base[:3,3],imu=np.r_[np.roll(Rotation.from_matrix(base[:3,:3]).as_quat(),1),0.,0.,0.],
           velocity=np.zeros(3),q=np.array(st['q_rad']),dq=np.array(st["dq_rad_s"]),fingers=np.zeros(12),rates=np.zeros(12))
    mr=Measured(bundle,s)
    s['fingers']=np.concatenate([rad_to_revo(mr.hands[k].profile,st["hands"][k]["command_rad"]) for k in ("left","right")])
    return s

def frames(bundle,src):
    doc=json.loads((src/"tools.json").read_bytes())
    samples=[sample(bundle,x['output']['observation'],i+1) for i,x in enumerate(doc) if x['skill']=='observe']
    anchor=np.load(src/"view-reference.npz",allow_pickle=False)['anchor']
    for j,s in enumerate(samples):
        p=new_robot(bundle,s)
        p.prepare()
        p.latest=doc[0 if j==0 else 3]["output"]["observation"]['vision']
        p.frame=p.latest['frame_id']
        p.image=src/f"frames/view_{j:02d}/rgb.png"
        p.command_count=j
        p.body_at_capture=p.body()
        p.p=NS(root=p.walker.base,robot_rows=p.walker.channels)
        p.ep=NS(readout=lambda x:np.array(x))
        p.calibration=None
        p.view=dict(id=p.frame,findings=dict(worktop=None))
        from rsi_sim2real.minimal import static
        from rsi_sim2real.compact_approach import sensed_path
        p.walker.mounts=p.walker.measured()[1]
        p.walker.native=NS(last=anchor.copy(),ref=static(anchor))
        sensed_path(p,p.latest,p.records()["base"])
        yield p,s

def run(src):
    bundle=platform()
    tools=json.loads((src/"tools.json").read_bytes())
    alias=json.loads((src/"frames/view_00/camera.json").read_bytes())
    rows=list(frames(bundle,src))
    robot,s=rows[0]
    print("scaffold",len(rows),robot.ready,alias.get('source'),robot.frame,flush=True)
    from rsi_sim2real.metatron_walk import Reference
    def from_npz():
        with np.load(src/"view-reference.npz") as a:
            return Reference(a["markers"],a["rotations"],a["yaw"],len(a["yaw"])-1,(),0)
    ref=from_npz()
    marks=np.load(src/"view-reference.npz")['anchor']
    # Check the original reference window separately from a local preview.
    lane=Lane(bundle)
    first=lane.propose(s,0,STATIC,0,0)
    assert len(first)==HEAD.size+ANCHOR+96+PROMPT_BYTES
    assert np.allclose(np.frombuffer(first,'<f8',80,HEAD.size).reshape(5,4,4),
                       robot.walker.measured()[0],atol=1e-10)
    print("hold",len(first),flush=True)
    lane.sync(s["seq"])
    # The closed simulator has a different measured origin. Only exercise
    # the software comparison, never use a recorded pose for physical input.
    lane.live.last=marks
    lane.live.ref=lane.static(marks)
    lane.live.index=0
    s["seq"]+=1
    static=lane.propose(s,lane.last_ack,STATIC,0,0)
    lane.sync(s["seq"])
    path=lane.load(path_bytes(RAISE,62,[(ref,None)]))
    times=[]
    for i in range(path.count):
        s["seq"]+=1
        begin=clock();pkt=lane.propose(s,lane.last_ack,RAISE,path.token,i)
        times.append((clock()-begin)/1e6)
        if not i:assert pkt[-PROMPT_BYTES:]==static[-PROMPT_BYTES:]
        if i==76:
            s["seq"]+=1
            same=lane.propose(s,lane.last_ack,RAISE,path.token,i)
            assert same[HEAD.size:]==pkt[HEAD.size:]
        lane.sync(s["seq"])
    print("A",path.count,"first slot identical; cancelled reference rollback OK",np.percentile(times,[50,99]),flush=True)
    robot,s=rows[1]
    ref,info=walk_path(robot,robot.latest,tools[-1]["args"])
    p=lane.load(path_bytes(WALK,63,[(ref,None)]))
    for j in range(ref.n):
        window=ref.window(j,lane.live.floor)
        window["points"][:,:,:2]+=np.array([.003,-.007])
        assert lane.prompt.walk_packet(p,j,window)==lane.prompt.packet(window)
    print("FK11 measured position update identical to native packing",ref.n)
    steps=0;times=[]
    for i in range(p.count):
        s["seq"]=lane.last_ack+1
        begin=clock();pkt=lane.propose(s,lane.last_ack,WALK,63,i);times.append((clock()-begin)/1.e6)
        assert HEAD.unpack_from(pkt)[5]==int(i<ref.n)
        lane.sync(s["seq"]);steps+=1
    print("FK11",ref.n,"and settle",steps-ref.n,"diagnostic ms",np.percentile(times,[50,99]),flush=True)
    assert not lane.live.ref.transfers and lane.live.index==0
    print("transit",info["transit_input"]["changed_slots"],info["empty_hand_clearance_m"],flush=True)

if __name__=="__main__":
    run(PROJECT/"runs/r3-g0007-13316/job/receipt")

