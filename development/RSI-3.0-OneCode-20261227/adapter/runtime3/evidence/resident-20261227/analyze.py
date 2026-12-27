"""Read the three sealed position logs. Only forward kinematics, no simulation or inference."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
RT = HERE.parents[1]
ROOT = RT.parents[3]
sys.path[:0] = [str(RT),str(ROOT/"data/validation/rsi-compact-20261224/sim-deps")]
import station
import mujoco as mj

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

xml = ROOT/"data/hardware/put_cup-20261217/metatron/robot.xml"
assert sha(xml)=="232fb164352fe1557735e09169b32bbdf7221732231ea0546acabfe2d6f29a84" and mj.__version__=="3.3.6"
model = mj.MjModel.from_xml_path(str(xml))
ids = [model.body(n).id for n in ("pelvis","torso_link","left_rubber_hand","right_rubber_hand")]
joints = model.actuator_trnid[:29,0]
assert list(model.jnt_qposadr[joints])==list(range(7,36))
joint_names = [model.joint(int(i)).name for i in joints]
low,high = model.jnt_range[joints].T.astype('f')
state = mj.MjData(model)
bound = 29.79
assert "tilt=29.79*M_PI/180." in (RT/"feedback.hpp").read_text()


def kinematics(q,imu):
    state.qpos[3:7] = imu[:4]
    state.qpos[7:] = q
    mj.mj_kinematics(model,state)
    rot = state.xmat[ids].reshape(-1,3,3)
    tilt = np.degrees(np.arccos(np.clip(rot[:2,2,2],-1,1)))
    pitch = np.degrees(np.arcsin(np.clip(-rot[1,2,0],-1,1)))
    roll = np.degrees(np.arctan2(rot[1,2,1],rot[1,2,2]))
    hand = (state.xpos[ids[2:]]-state.xpos[ids[1]])@rot[1]
    return [*tilt,pitch,roll,*hand.ravel()]


def report(tag):
    folder = ROOT/("data/hardware/chair3-preflight-s0-"+tag)
    def get(f):
        return json.loads((folder/f).read_bytes())
    n = get("native.json")
    view = get("initialization.json")
    rec = get("receipt.json")
    sub = get("submission.json")
    assert rec["binding"]["host"]==sha(RT/"onecode-owner")
    assert n==rec["native"] and rec["captures"]==0 and view["key_V_ns"]==0
    assert sub==rec["submission"] and rec["audit"]["initialization"]==view
    audit = station.audit(folder,n,True)
    assert audit["verified"] and audit["files"]==get("return-audit.json")["files"]
    wires = list(station.TRACE.iter_unpack((folder/"writes.bin").read_bytes()))
    proposals = list(station.POLICY.iter_unpack((folder/"policy.bin").read_bytes()))
    first_damping = next(i for i,r in enumerate(wires) if r[0]==3)
    stop = wires[first_damping]
    assert stop[2]==sub["stop_state_seq"] and stop[6]<=sub["stop_ns"]<=stop[10]
    assert first_damping==n["body_returned"] and n["damping_returned"]==20
    pos = wires[:first_damping]
    actual = np.asarray([kinematics(r[13:42],r[-7:]) for r in pos])
    target = np.asarray([kinematics(r[100:129],r[-7:]) for r in pos])
    at_stop = kinematics(stop[13:42],stop[-7:])
    assert target[:,:2].max()<bound and actual[:,:2].max()<bound
    t0 = n["key_S_ns"]
    def rel(t):
        return round((t-t0)/1e9,9) if t else None
    x = np.array([rel(r[11]) for r in pos])
    accepted = np.array([r[0]==1 for r in pos])
    qd = np.array([r[100:129] for r in pos])
    actual_q = np.array([r[13:42] for r in pos])
    at_bound = (qd==low) | (qd==high)
    A = rel(view["key_A_ns"])
    B = rel(view["last_return_ns"])
    end = rel(sub["stop_ns"])
    phases = {"before_A":x<A if A else np.ones(len(x),dtype=bool)}
    if A:
        phases["raise"] = (x>=A)&(x<=(B or end))
    if B:
        phases["hold"] = x>B
    phases["last_500ms"] = x>=end-.5
    def phase(mask):
        a = mask & accepted
        max_index = np.argmax(np.where(mask,target[:,1],-1))
        return dict(proposals_sent=int(a.sum()),measured_torso_peak=float(actual[mask,1].max()),
            projected_target_peak=float(target[max_index,1]),peak_at_s=x[max_index],
            pitch_target_deg=np.rad2deg([qd[mask,14].min(),qd[mask,14].max()]).tolist(),
            at_joint_bound={k:int(c) for k,c in zip(joint_names,at_bound[a].sum(0)) if c})
    dif = n["replies"]-len(proposals)
    assert dif == int(n["reason"]=="hardware_angle_protection")
    assert len(proposals)==sum(p[6] in (1,2) for p in proposals)
    assert int(accepted.sum())==n["accepted"]==n["history_commits"]
    assert n["timely"]+n["late"]==n["replies"]
    if n["reason"]=="hardware_angle_protection":
        assert n["timely"]-int(accepted.sum())==dif and n["late"]==sum(p[6]==1 for p in proposals)
    result = dict(run=tag, reason=n["reason"], graph=rec["binding"]["graph"],host=rec["binding"]["host"],
        hashes={k:sha(folder/k) for k in ("native.json","writes.bin","policy.bin","initialization.json",
                                             "submission.json","return-audit.json","receipt.json")},
        measured_foot_load=None,receipt_tilt_peak_deg=n["peak_tilt_deg"],start_A_s=A,complete_A_s=B,
        stop_s=end,since_A_s=round(end-A,6) if A else None,since_completed_s=round(end-B,6) if B else None,
        progress=view["progress"],length=view["length"],measured_peak_deg=actual[:,:2].max(axis=0).tolist(),
        measured_stop_deg=at_stop[:2],stop_sequence=stop[2],stop_invalid_mask=sub["stop_invalid_mask"],
        stop_body_age_ms=sub["stop_ages_ns"]["body"]/1e6,stop_to_damping_us=(stop[10]-sub["stop_ns"])/1000,
        projected_peak_deg=target[:,1].max(),headroom_deg=bound-target[:,1].max(),
        last_position_sequence=pos[-1][2],last_torso_target_deg=target[-1,1],
        last_target_pitch_roll_deg=target[-1,2:4].tolist(),
        last_waist_feedback_deg=np.degrees(actual_q[-1,12:15]).tolist(),
        last_waist_target_deg=np.degrees(qd[-1,12:15]).tolist(),
        requested_markers_m=view["marker_xyz"] if A else None,measured_stop_markers_m=at_stop[4:],
        last_proposal_target_if_unlogged=None,unlogged_replies=dif,timely=n["timely"],late=n["late"],
        commits=n["history_commits"],n_limit=n["native_limit_count"],damping=n["damping_returned"],
        captures=rec["captures"],finger_writes=n["finger_writes"],physical_acceptance=None,
        phases={k:phase(v) for k,v in phases.items()})
    with (HERE/(tag+".csv")).open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["S_relative_s","feedback_seq","kind","actual_pelvis_deg","actual_torso_deg",
             "torso_using_sent_PD_targets_deg","waist_pitch_measured_deg","waist_pitch_sent_deg"])
        for i,r in enumerate(pos):
            writer.writerow([x[i],r[2],r[0],*np.round([*actual[i,:2],target[i,1],
                                    np.rad2deg(actual_q[i,14]),np.rad2deg(qd[i,14])],6)])
        writer.writerow([end,stop[2],"stop_basis",*np.round(at_stop[:2],6),"",np.degrees(stop[27]),""])
    return result


if __name__=="__main__":
    reports=[report(name) for name in ("x2svvja5","oqhap1jf","ks0_mhdb")]
    (HERE/"angles.json").write_text(json.dumps(reports,ensure_ascii=False,allow_nan=False,indent=2)+"\n")
    for item in reports:
        print(item["run"], item["reason"], item["measured_stop_deg"],item["projected_peak_deg"],item["phases"])

