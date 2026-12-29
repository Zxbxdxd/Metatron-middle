"""Replay recorded input times only. Synthetic request/return clocks, no network."""
from __future__ import annotations
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
import trace_study as archive
import receipt_report as review


def collection(folder):
    states={x:[] for x in (b"B",b"L",b"R")}
    before=review.load(folder,"before.json",True)
    for name in ("states.txt","pose.txt"):
        if name in before.get("files",{}):
            assert review.digest(folder/name)==before["files"][name]
    with (folder/"states.txt").open("rb") as f:
        for line in f:
            tag,t,stamp,_=line.split(maxsplit=3)
            states[tag].append((int(t),int(stamp)))
    def normalize(values):
        a=np.asarray(sorted(values),dtype=np.int64)
        arrival,source=a[:,0],a[:,1]
        return arrival,source+np.minimum.accumulate(arrival-source)
    arrive,body=normalize(states[b"B"])
    left=normalize(states[b"L"])
    right=normalize(states[b"R"])
    pose=[]
    for line in (folder/"pose.txt").read_bytes().splitlines():
        t,tag,origin,wall,sent,_=line.split(maxsplit=5)
        assert tag==b"V1"
        pose.append((int(t),int(origin),int(wall),int(sent)))
    v=np.array(pose,dtype=np.int64)
    t,origin,wall,sent=v.T
    vio=t,sent+np.minimum.accumulate(t-sent)-(wall-origin)
    def previous(stream):
        rx,mapped=stream
        i=np.searchsorted(rx,arrive,side="right")-1
        return np.where(i>=0,mapped[np.maximum(i,0)],0)
    joined=np.column_stack((np.arange(len(body))+1,body,arrive,previous(left),previous(right),previous(vio)))
    # Start at a valid, synchronized state; retain every later burst.
    first=np.flatnonzero((arrive>=arrive[0]+250_000_000) &
        (arrive-body<7_500_000) & (arrive-np.min(joined[:,3:5],axis=1)<20_000_000) &
        (arrive-joined[:,5]<80_000_000))[0]
    return joined[first:]


def tail(folder):
    with (folder/"feedback-tail.csv").open() as f:
        rows=list(csv.DictReader(f))
    return np.array([[int(r[k]) for k in ("seq","body_ns","ready_ns","left_ns","right_ns","vio_ns")] for r in rows])


def timelines(folder,states):
    p=np.fromfile(folder/"policy.bin",archive.POLICY)["t"]
    w=np.fromfile(folder/"writes.bin",archive.WIRE)["t"]
    times=(p[:,4]-p[:,2]).tolist()
    received=w[(w[:,0]!=3)&(w[:,12]==1)]
    costs=(received[:,11]-received[:,10]).tolist()
    return states,times,costs


def run(exe):
    with tempfile.TemporaryDirectory(prefix="r1-clocks-") as tmp:
        files=[]
        lengths={}
        for name in archive.RUNS:
            f=review.locate(name)
            review.analyze(f)
            for stage,rows in [("pre",collection(f)),("tail",tail(f))]:
                if len(rows)<100:continue
                states,times,costs=timelines(f,rows)
                label=stage+"_"+name
                lengths[label]=dict(samples=len(rows),span_s=round((int(rows[-1,2])-int(rows[0,2]))/1e9,6))
                path=Path(tmp)/label
                with path.open("w") as stream:
                    print(label,len(states),file=stream)
                    np.savetxt(stream,states,fmt="%d")
                    for series in [times,costs]:
                        print(len(series),file=stream)
                        print(*series,file=stream)
                files.append(path)
        lines=subprocess.check_output([exe,*files],text=True).splitlines()
        events=list(map(json.loads,lines))
        assert len(events)==len(files)
        for row in events:
            row.update(lengths[row["case"]])
            for role in ("baseline","candidate"):
                v=row[role]
                assert v["accepted"]<=v["requests"] and v["guard_stops"]+v["unknown_stops"]<=row["trials"]
                assert v["checks"]==v["accepted"]+v["holds"]+v["unknown_stops"]
        totals={}
        for role in ("baseline","candidate"):
            totals[role]={k:sum(row[role][k] for row in events) for k in
                 ("requests","accepted","holds","scheduled_deferrals","checks","room_below_3ms",
                  "guard_stops","unknown_stops","unissued","burst_windows")}
            totals[role]["max_confirmed_gap_ms"]=max(x[role]["max_write_gap_ms"] for x in events)
            totals[role]["mean_age_ms"]=sum(x[role]["checks"]*x[role]["mean_dispatch_state_age_ms"]
                                            for x in events)/totals[role]["checks"]
        return dict(scope="synthetic clock sensitivity only, not a physical replay or success rate",
                    assumptions=["100 us polling","preflight source alignment or native terminal receive timestamps",
                      "32 cyclic offsets per recorded trace, using only the request and write costs",
                      "no claim about the next motor command or network delivery"],
                    hardware=False,physical_output=0,cases=events,totals=totals)

if __name__=="__main__":
    print(json.dumps(run(Path(sys.argv[1]).resolve()),indent=2,allow_nan=False))

