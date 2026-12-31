"""One measured cold proposal per valid slot on the local controller GPU. No robot I/O."""
import os
from pathlib import Path
import sys
import json
sys.path.insert(0,str(Path(__file__).resolve().parent))
from policy import Owner,Engine,assets,site,transition,ensure,np,clock
import feedback


def sources(bundle,folder):
    snap = json.loads((folder/"before.json").read_text())
    series = feedback.read(folder,snap)
    _,(due,idx,_,good) = feedback.schedule(series,20_000_000)
    rt,m,layout,cfg,project,quat = bundle
    w = rt.Walker(m,layout,runtime=(None,cfg))
    history = series["history"]["body"]
    xyz,anchor = project(dict(estimate=history[:,1],p=series["history"]["vio"],t=history[:,0],
        pose_value=series["pose_values"],imu=series["imu"],qv=series["qv"],tick=series["tick"]),w)
    for slot in np.flatnonzero(good):
        i,j = idx["body"][slot],idx["vio"][slot]
        if j<anchor["first_vio_index"]:
            continue
        yield dict(seq=int(i+1),slot=int(slot+1),ns=int(due[slot]),q=series["qv"][i,:,0],
            dq=series["qv"][i,:,1],imu=series["imu"][i],velocity=np.zeros(3),
            root=xyz[j],index=int(i),data=series)


def check():
    os.umask(0o077)
    bundle = assets.resolve()
    rt,m,layout,cfg,_,quat = bundle
    out = site.folder()
    print(out,flush=True)
    source = site.ROOT/"data/hardware/chair3-preflight-lleqrq5l"
    entries = list(sources(bundle,source))
    ensure(len(entries)==276 and sum(s["slot"]==164 for s in entries)==1,"changed_sensor_evidence")
    sample = next(s for s in entries if s["slot"]==164)
    cpu,cpu_cfg = rt.policy_from_release(diagnostic_cpu=True)
    ensure(cpu_cfg==cfg and cpu.graph.get_providers()==["CPUExecutionProvider"],"CPU_check_only")
    cpu_w = rt.Walker(m,layout,runtime=(cpu,cfg))
    assets.bind_sample(cpu_w,sample["data"]["qv"][sample["index"]],sample["imu"],quat,sample["root"])
    ctrl = cpu_w.bind_native({},require_cuda=False)
    cpu_seq = ctrl.samples(ctrl.command(cpu_w,"hold"))
    items = []
    with Engine.active(out) as gpu:
        for s in entries:
            owner = Owner(bundle,gpu)
            start = clock()
            seq = owner.propose(s)
            elapsed = clock()-start
            ensure(owner.native.stats["committed"]==0 and not owner.actor.yesterday,"history_mutation")
            result = dict(slot=s["slot"],elapsed_ns=elapsed,**transition(owner,s,seq))
            if s["slot"]==164:
                for name,value in owner.actor.inputs.items():
                    ensure(np.array_equal(cpu.inputs[name],value),"sensor_or_mask_diff_"+name)
                np.testing.assert_allclose(cpu_seq,seq,rtol=.001,atol=.001)
                result["cpu_max_abs_diff"] = float(np.max(abs(cpu_seq-seq)))
                result["cpu_transition"] = transition(owner,s,cpu_seq)
                print(result,flush=True)
            items.append(result)
        record = dict(source=str(source),gpu=gpu.meta,backend=gpu.get_providers(),slots=len(items),
            body_writes=0,hand_writes=0,hardware_acceptance=None,history_commits=0,
            largest_step=max(items,key=lambda r:r["largest_step_rad"]),
            max_effort_ratio=max(r["peak_estimated_effort_ratio"] for r in items),
            cold_time_ms=np.percentile([r["elapsed_ns"]/1e6 for r in items],[50,95,100]).tolist())
        site.save(out/"graph-check.json",dict(record,items=items))
        print(record)


if __name__=="__main__":
    check()

