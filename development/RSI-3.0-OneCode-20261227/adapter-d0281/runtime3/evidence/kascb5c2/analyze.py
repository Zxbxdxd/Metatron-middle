"""Read-only forward kinematics and timing for two closed S0 sessions. No backend."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import numpy as np

dest=Path(__file__).resolve().parent
rt=dest.parents[1]
root=rt.parents[3]
sys.path[:0]=[str(rt),str(root/"data/validation/rsi-compact-20261224/sim-deps")]
import station
from station import ensure
import mujoco as mj

def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()

robot=root/"data/hardware/put_cup-20261217/metatron/robot.xml"
ensure(digest(robot)=="232fb164352fe1557735e09169b32bbdf7221732231ea0546acabfe2d6f29a84","geometry")
m=mj.MjModel.from_xml_path(str(robot))
state=mj.MjData(m)
joints=m.actuator_trnid[:29,0]
idx=m.jnt_qposadr[joints]
names=[m.joint(int(i)).name for i in joints]
low,high=m.jnt_range[joints].astype("f").T
ids=[m.body(s).id for s in ("pelvis","torso_link","left_ankle_roll_link","right_ankle_roll_link","left_rubber_hand","right_rubber_hand")]
ensure(list(idx)==list(range(7,36)) and mj.__version__=="3.3.6","FK binding")

def fk(x,z):
    state.qpos[3:7]=z[:4]
    state.qpos[idx]=x
    mj.mj_kinematics(m,state)
    mj.mj_comPos(m,state)
    rot=state.xmat[ids].reshape(-1,3,3)
    pitch=np.degrees(np.arcsin(np.clip(-rot[:,2,0],-1,1)))
    roll=np.degrees(np.arctan2(rot[:,2,1],rot[:,2,2]))
    tilt=np.degrees(np.arccos(np.clip(rot[:2,2,2],-1,1)))
    P=state.xpos[ids]
    ctr=(P[2]+P[3])/2
    axis=rot[0,:,0].copy()
    axis[2]=0
    axis/=np.linalg.norm(axis)
    return np.r_[pitch[:4],roll[:2],tilt,1e3*((P[:2]-ctr)@axis),1e3*((state.subtree_com[ids[0]]-ctr)@axis),
                 1e3*((P[4:]-P[1])@rot[1])[:,0],1e3*((P[4:]-P[1])@rot[1])[:,2]]

cols="pelvis_pitch_deg torso_pitch_deg left_foot_pitch_deg right_foot_pitch_deg pelvis_roll_deg torso_roll_deg pelvis_tilt_deg torso_tilt_deg pelvis_ahead_mm torso_ahead_mm model_com_ahead_mm left_marker_forward_mm right_marker_forward_mm left_marker_height_mm right_marker_height_mm".split()
def describe(name):
    folder=root/("data/hardware/chair3-preflight-s0-"+name)
    def read(k):return json.loads((folder/k).read_bytes())
    pins=read("operator-reconciliation.json")["original_files"]
    ensure(all(digest(folder/k)==v for k,v in pins.items()),"sealed returns changed")
    n=read("native.json")
    a=read("initialization.json")
    receipt=read("receipt.json")
    ensure(n==receipt["native"] and receipt["task_dispatch"]=="none","session changed")
    audit=station.audit(folder,n,True)
    rows=[r for r in station.TRACE.iter_unpack((folder/"writes.bin").read_bytes()) if r[0]!=3]
    policies=list(station.POLICY.iter_unpack((folder/"policy.bin").read_bytes()))
    w=np.array([r[:13] for r in rows],np.int64)
    q=np.array([r[13:42] for r in rows])
    meas=np.stack([fk(x,r[-7:]) for x,r in zip(q,rows,strict=True)])
    commits=[p for p in policies if p[6]==2]
    deadlines=np.array([r[5] for r in commits])
    targets=np.array([r[36:65] for r in commits])
    clamped=(targets==low)|(targets==high)
    base=n["key_S_ns"]
    rel=lambda t:round((int(t)-base)/1e9,9) if t else None
    A,B=a["key_A_ns"],a["last_return_ns"]
    first=rel(A)
    stop=rel(n["end_ns"])
    phases={"initial":(base,A if A else n["end_ns"]+1)}
    if A:
        phases.update(before_A_1s=(A-10**9,A),raising=(A,B+1),holding=(B+1,n["end_ns"]+1))
    mm=dict(run=name,task=receipt["program"]["task_id"],source=receipt["binding"]["source"],
            operator_report="weight_on_feet_rig_for_fall_arrest_only",foot_force_measured=False,
            original_receipt_hashes=pins,start_to_exit_s=stop,start_to_A_s=first,raise_complete_s=rel(B),
            A_commits=a["progress"],V_pressed=bool(a["key_V_ns"]),captures=receipt["captures"],
            motion_accepted=None,reason=n["reason"],policy_accepted=len(commits),hold_packets=n["hold_packets"],
            native_clips=n["native_limit_count"],wire_receipt=audit,stage_metrics={},
            registered_reference_m=a["marker_xyz"],body_rx_gaps=n["rx_gaps"],body_source_gaps=n["source_gaps"])
    for label,(start,end) in phases.items():
        keep=(w[:,11]>=start)&(w[:,11]<end)
        points=meas[keep]
        sel=clamped[(deadlines>=start)&(deadlines<end)]
        stage=dict(measurements=int(keep.sum()),commits=len(sel),at_model_bounds={
                        names[j]:int(v) for j,v in enumerate(sel.sum(0)) if v},
                   first=dict(zip(cols,points[0].tolist())),last=dict(zip(cols,points[-1].tolist())),
                   minimum=dict(zip(cols,points.min(0).tolist())),maximum=dict(zip(cols,points.max(0).tolist())),
                   peak_after_S_s=dict(zip(cols,map(rel,w[keep,11][points.argmax(0)]))))
        mm["stage_metrics"][label]=stage
    if A:
        basis=policies[-1]
        ref=next(r for r in rows if r[2]==basis[0])
        assert basis[6]==1 and basis[1]==ref[5]
        mm["last_observation"]=dict(input_seq=basis[0],
            ages_ms_at_request=[(basis[2]-ref[j])/1e6 for j in (5,7,8,9)],
            ages_ms_at_reply=[(basis[4]-ref[j])/1e6 for j in (5,7,8,9)],
            last_write_ages_ms=[(rows[-1][11]-rows[-1][j])/1e6 for j in (5,7,8,9)],
            end_minus_last_return_ms=(n["end_ns"]-rows[-1][11])/1e6,
            sources=["body","left","right","vio"],terminal_feedback_source="not_recorded")
    else:
        last=rows[-1];ref=next(r for r in rows if r[2]==last[1])
        ensure(last[0]==1 and ref[0]==2 and n["unknown"],"tail")
        mm["last_observation"]=dict(input_seq=ref[2],dispatch_seq=last[2],
            begin_age_ms=(last[10]-ref[5])/1e6,end_age_ms=(last[11]-ref[5])/1e6,
            write_us=(last[11]-last[10])/1e3,begin_slack_us=(ref[5]+20_000_000-last[10])/1e3,
            return_overrun_us=(last[11]-ref[5]-20_000_000)/1e3,
            end_minus_previous_return_ms=(last[11]-rows[-2][11])/1e6)
    with (dest/(name+".csv")).open("w") as f:
        log=csv.writer(f)
        log.writerow(["time_after_S_s","body_sample_after_S_s","kind","feedback_seq",*cols,
                      "body_age_ms","left_age_ms","right_age_ms","vio_age_ms","left_ankle_limit","right_ankle_limit"])
        for index,(wrow,values) in enumerate(zip(rows,meas,strict=True)):
            tag="hold" if wrow[0]==2 else "policy"
            if index+1==len(rows) and n["unknown"]: tag="delivery_unknown"
            log.writerow([rel(wrow[11]),rel(wrow[5]),tag,wrow[2],*values.round(7),
                          *[(wrow[11]-wrow[j])/1e6 for j in (5,7,8,9)],
                          *[int(tag=="policy" and wrow[100+j] in (low[j],high[j])) for j in (4,10)]])
    return mm

if __name__=="__main__":
    data=[describe(n) for n in ("o1ywnvhj","kascb5c2")]
    (dest/"analysis.json").write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False))
    for d in data:
        print(d["run"],d["last_observation"])
        for k,m in d["stage_metrics"].items():
            print(k,m["commits"],m["at_model_bounds"],"peak torso",round(m["maximum"]["torso_pitch_deg"],3))

