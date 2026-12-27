"""In-memory loopback test ONLY. Synthetic receipts on recorded observations.
Does not open any device on G1, start the DDS owner or use the field entrypoint.
"""
import gc
import json
import os
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent))
from slot_audit import read_closed,stats,CASE,require
from policy import assets,Engine,Owner,site,np,clock
from real import decode

def main():
    os.umask(0o077)
    read_closed()
    # decode checks measurement epochs with monotonic clock. Only the original
    # host boot is valid; don't shift historical samples into a new live epoch.
    data=np.fromfile(CASE/"cold.bin",dtype="<i8").reshape(-1,864)
    frames=[decode(x[2:150].tobytes()) for x in data]
    require(all(s["flags"]==1 for s in frames))
    bundle=assets.resolve()
    directory=site.folder()
    print(directory,flush=True)
    times=[]
    overlap=[]
    commits=[]
    gpu=[]
    with Engine.active(Path(directory)) as engine:
        owner=Owner(bundle,engine)
        invoke=engine.run
        def checked(*args):
            cached=engine.precomputed is not None
            t=clock()
            y=invoke(*args)
            if not cached:
                gpu.append(clock()-t)
            return y
        engine.run=checked
        gc.collect()
        gc.disable()
        try:
            for i,s in enumerate(frames):
                before=clock()
                seq=owner.propose(s)
                t=clock()
                if i==0:
                    first=data[0,156:852].copy().view(np.float64).reshape(8,3,29)
                    np.testing.assert_allclose(seq,first,atol=1e-6,rtol=0)
                require(owner.native.stats["committed"]==i and not owner.partial)
                start=clock()
                wire=seq.astype("<f4")
                if i+1<len(frames) and np.all(seq[3:]==seq[-1]):
                    owner.accept(s["seq"],4,wire[:4],prefix=True)
                    before_prediction=clock()
                    owner.precompute(frames[i+1])
                    overlap.append(clock()-before_prediction)
                    require(owner.native.stats["committed"]==i and owner.partial==4)
                    start=clock()
                owner.accept(s["seq"],8,wire)
                commits.append(clock()-start)
                times.append(t-before)
                if i+1<len(frames):
                    # Exercise realistic inter-proposal gaps without a network.
                    time.sleep(max(0.,.02-(clock()-before)/1e9))
            require(owner.native.stats["committed"]==len(frames))
        finally:
            gc.enable()
    require(len(gpu)==len(frames))
    report=dict(schema="g0001-local-loopback/2",inputs=str(CASE),samples=len(frames),
         program_files={k:site.fingerprint(Path(__file__).parent/k) for k in
             ("engine","profile_hot.py","policy.py","real.py","layout.txt","slot_audit.py")},
         controller_device=engine.meta,graph_calls=len(gpu),
         observation_geometry="recorded at listen3 before pelvis-origin correction, timing only",
         all_motor_returns_synthetic=True,physical_acceptance=None,robot_io=False,
         includes_dds_or_other_process_scheduling=False,first_ms=times[0]/1e6,
         post_commit=stats(times[1:]),overlap=stats(overlap),tensor_matches=engine.used,
         graph_and_ipc=stats(gpu[1:]),commit=stats(commits),
         hot_over_7ms=sum(t>=7000000 for t in times[1:]),hot_over_20ms=sum(t>=20000000 for t in times[1:]))
    site.save(directory/"loopback.json",report)
    site.save(directory/"elapsed-ns.json",dict(post_commit=times,overlap=overlap,graph=gpu,commit=commits))
    print(json.dumps(report,indent=2,allow_nan=False))
if __name__=="__main__":
    main()

