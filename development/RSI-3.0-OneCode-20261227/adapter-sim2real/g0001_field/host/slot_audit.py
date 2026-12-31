"""Pure post-run checks on a closed NO_TX trial. No driver, DDS, SSH or control session."""
import hashlib
import json
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
CASE = HERE.parents[4]/"data/hardware/chair3-preflight-qdrrek3m"
EVIDENCE = {
    "ingress.csv":"df6e4fea0a7e373cbc089a220eb19528d9a36ece7f99fd1f1607e57efaa986ee",
    "slots.csv":"3a4b2863dae5b3b88bd84e4c849ffb815bc0bdf97d2a4bbe87020db49476dbca",
    "cold.bin":"bb01790ba6f94bdd0c4ec2109b8847f78ffd2039d95b0c8f754ea93e1fa5f567",
    "owner.json":"de8e2a997050f23abc0ab32c8237fdfc408549ab02e53757f6cf1c1ba874c684",
    "receipt.json":"f13ad9ab63caf9bd7a8d1621e0ff80dc97ac2fe133cb4002d5631a010f9ad555"
}


def require(test):
    if not test:
        raise ValueError("reception evidence mismatch")


def read_closed():
    for file,key in EVIDENCE.items():
        require(hashlib.sha256((CASE/file).read_bytes()).hexdigest()==key)
    record=json.loads((CASE/"receipt.json").read_bytes())
    d=json.loads((CASE/"owner.json").read_bytes())
    require(record["scope"]=="listen" and record["owner"]==d and not record["captured"] and
            not any(d[k] for k in ("body_attempts","finger_attempts","damping_attempts")))
    return d


def stats(ns):
    return dict(zip(("p50_ms","p95_ms","p99_ms","max_ms"),
                    np.round(np.percentile(ns,[50,95,99,100])/1e6,6).tolist()))


def analyze():
    d=read_closed()
    def table(name):
        return np.loadtxt(CASE/name,delimiter=",",skiprows=1,dtype=np.int64)
    t=table("slots.csv")
    r=table("ingress.csv")
    r=r[r[:,0]>0]
    x=r[(r[:,0]>d["first_seq_exclusive"])&(r[:,0]<=d["last_seq"])]
    require(len(t)==d["scheduled"] and np.all(np.diff(t[:,0])==2500000) and
            np.all(np.diff(r[:,0])==1) and np.all(np.diff(r[:,5])>0))
    count=[int((t[:,3]==v).sum()) for v in range(3)]
    require(count==[d["new_feedback"],d["late"],d["stale"]])
    used=t[t[:,3]==0]
    a=r[np.searchsorted(r[:,0],used[:,5])]
    require(np.array_equal(a[:,0],used[:,5]) and np.all(used[:,1]>=used[:,0]) and
            np.all(used[:,2]>=a[:,5]) and np.all(used[:,2]<used[:,0]+2000000) and
            np.all(used[:,2]<a[:,3]+2000000) and np.all(used[:,5]>used[:,4]) and
            np.all(used[:,2]+500000<np.minimum(a[:,6],a[:,7])+40000000) and
            np.all(used[:,2]+500000<a[:,8]+120000000))
    # Necessary condition: any locally ready sample inside the slot, even with
    # hypothetical immediate scheduling. No uniqueness or other guards applied.
    impossible=[]
    for index,due in enumerate(t[:,0]):
        begin,end=np.searchsorted(r[:,5],[due-2000000,due+2000000])
        f=r[begin:end]
        if not np.any(np.maximum(due,f[:,5])-f[:,3]<2000000):
            impossible.append(index)
    require(np.all(t[impossible,3]!=0))
    j=np.flatnonzero(np.diff(x[:,1])!=1)
    cold=np.fromfile(CASE/"cold.bin",dtype="<i8").reshape(-1,864)
    require(len(cold)==d["warmup"] and np.all(cold[:,2]==cold[:,150]))
    v=cold[:,156:852].copy().view(float).reshape(-1,8,3,29)[:,:,0]
    q=cold[:,14:43].copy().view(float)
    return dict(source=str(CASE),schema="g0001-receive-audit/1",no_robot_io=True,
        usable=count[0],late=count[1],no_usable_by_deadline=count[2],
        min_missing_even_with_immediate_wakeup=len(impossible),
        also_late=int(np.count_nonzero(t[impossible,3]==1)),indices=impossible,
        source_jumps=[[int(x[i,1]),int(x[i+1,1])] for i in j],
        tick_sample_count=len(x),source_delta=stats(np.diff(x[:,2])),
        arrival_delta=stats(np.diff(x[:,4])),late_arrival_intervals=int((np.diff(x[:,4])>2500000).sum()),
        receipt_processing=stats(x[:,5]-x[:,4]),wake=stats(t[:,1]-t[:,0]),
        proposal_response=stats(cold[:,1]-cold[:,0]),qualified_proposals=d["warmup_valid"],
        max_first_wire_delta_rad=float(np.max(abs(v[:,0]-q))),
        max_endpoint_rad=float(np.max(abs(v[:,-1]-q))),
        max_step_rad=float(np.max(abs(np.diff(v,axis=1)))),
        metatron_commits=0,physical_acceptance=None)


if __name__=="__main__":
    print(json.dumps(analyze(),indent=2,allow_nan=False))

