"""Read closed g0010 geometry. Never pipe this fixture into a command host."""
from pathlib import Path
import sys,os,tempfile,contextlib,importlib.util
os.environ.update(OPENBLAS_NUM_THREADS="1",CUDA_VISIBLE_DEVICES="",OMP_NUM_THREADS="1")
sys.path.insert(0,str(Path(__file__).resolve().parent))
import chain
from common import *
from ready_service import view_tools,walk_path,new_robot,metrics
from reference import path_bytes,Path as Parsed
import binding

SRC=PROJECT/"runs/r3-g0010-13316/job/receipt"
ZIP=PROJECT/"delivery/OneCode-chair-approach-grip-g0010.zip"

def build():
    info,_,_=binding.load(ZIP)
    assert info["r1_intake"]=="closed_simulation" and info["package_sha256"]=="b81a4d8f1f500d7307aefa74c924ea72757497936e4df8a2896c52895e9ac3d6"
    bundle=platform()
    ops=bindings()
    actions=json.loads((SRC/'tools.json').read_bytes())
    steps=[v["skill"] for v in actions]
    assert steps==["observe","preview_bimanual","move_bimanual","observe","change_stance","observe","preview_bimanual","move_bimanual"]
    helper=SRC.parents[1]/"view_ready.py"
    assert signature(helper)==view_tools.UPSTREAM
    # Use the registered simulation helper only on its own observation.
    # The real port requires actual Insight9 provenance and rejects these frames.
    spec=importlib.util.spec_from_file_location("fixture_view",helper)
    sim=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim)
    observations=list(chain.frames(bundle,SRC))
    p,s=observations[0]
    try:view_tools.preview_view(p,actions[1]["args"]["profile"])
    except (AttributeError,ValueError):pass
    else:raise ValueError("simulated camera mistaken for field observation")
    first=sim.preview_view(p,actions[1]['args']['profile'])
    assert acceptable(first["assessment"])
    sim.check_view_start(p,first)
    a=first["reference"]
    expected=np.load(SRC/'view-reference.npz')
    print("view",a.n+1,"position residual from logged pose m",
          float(np.max(abs(expected["markers"]-a.markers))))
    assert np.all(a.markers[:36]==a.markers[0]) and np.all(a.rotations[:36]==a.rotations[0])
    assert a.n+1==actions[1]["output"]["reference_ticks"]
    def after(sample):
        m=bundle[1];layout=bundle[2]
        return dict(seq=int(sample[0]*1000),mapped=int(sample[0]*1e9),root=sample[1:4],
                    imu=np.r_[sample[4:8],sample[1+m.nq+3:1+m.nq+6]],velocity=sample[1+m.nq:1+m.nq+3],
                    q=sample[1+layout.q],dq=sample[1+m.nq+layout.v],fingers=s["fingers"],rates=s["rates"])
    simlog=np.load(SRC/'trajectory.npz',allow_pickle=False)
    rows=[after(row) for row in simlog['states'][np.isin(simlog['phases'],['view_ready','view_settle','view_hold'])]]
    measured,trace=metrics(bundle,rows,NS(origin_body=p.body(),goal=first["goal"]))
    print("kinematic observation summary from logged sensor poses",measured)
    p1,s1=observations[1]
    p1.walker.native.last[:,:3,3]=a.markers[-1]
    p1.walker.native.last[:,:3,:3]=a.rotations[-1]
    compact,stats,hashval=view_tools.preview_compact(p1,first["anchor"])
    assert acceptable(stats) and compact.n+1==actions[4]["output"]["entry"]["ticks"]
    last=after(simlog['states'][np.flatnonzero(simlog['phases']=="view_departure")[-1]])
    end=new_robot(bundle,last);end.walker.mounts=end.walker.measured()[1]
    end.current_environment=p1.current_environment.copy()
    gait,detail=walk_path(end,p1.latest,actions[4]["args"])
    assert detail["transit_input"]["before"]==detail["transit_input"]["after"]
    print("compact",compact.n+1,"walk",gait.n,"only hands changed",detail["transit_input"]["changed_slots"])
    obs=actions[5]["output"]["observation"]
    last=chain.sample(bundle,obs,11)
    end=new_robot(bundle,last)
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.devnull,"w") as sink,contextlib.redirect_stdout(sink):
            result,plan=end.preview(obs["vision"],Path(tmp)/"fresh",native_start=end.walker.measured()[0])
        assert acceptable(result["assessment"])
        segments=compile_plan(plan)
        print("fresh two-hand preview",result["assessment"])
    jobs=[(RAISE,[(a,None)]),(COMPACT,[(compact,None)]),(WALK,[(gait,None)]),
          (GRIP,[(r,d) for r,d,_ in segments])]
    for k,parts in jobs:
        data=Parsed(path_bytes(k,321+k,parts))
        print("motion",k,"policy samples",data.count,"parts",[r.n for r,d in parts])
    return p,s,jobs

if __name__=="__main__":
    build()

