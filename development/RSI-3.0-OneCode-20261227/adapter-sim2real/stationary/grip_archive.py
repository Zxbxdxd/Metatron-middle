"""Read the closed c0006 simulation only. No task execution, display or device inputs.
The original trajectory includes a stance change. Isolating rows cannot authorize a physical cut-in.
"""
from pathlib import Path
import json
import sys
import numpy as np
from history import geometry, ROBOT_PIN, MODEL_PIN, mj
from diagnose import ROOT, HERE, need, sha, encode

PROJECT = HERE.parents[1]
CLOSED = "f03c112cafa070ebe1a344e288f81918b75ef75396fe9dced13024a6042eecb2"
PROGRAM = "3faeb4f2102b5526e245ec37fbd15fff66f450c8f046717df2ac52841662cc5a"


def pinned(path, digest):
    body = path.read_bytes()
    need(sha(body)==digest, "changed evidence "+path.name)
    return json.loads(body)


def review():
    run = PROJECT/"runs/r3-c0006-13316"
    source = run/"job/receipt"
    closed = pinned(source/"closed.json", CLOSED)
    need(sha((run/"release.json").read_bytes())==closed["plan"]==
         "9ee7195be2238e73248a3a5bff3a79e4c740ed543a7402ac6d486df61d1b736e","unbound release")
    for key,pin in closed["files"].items():
        path=source/key
        need(path.resolve()==path and source in path.parents and sha(path.read_bytes())==pin, "changed "+key)
    audited = pinned(run/"offline-audit.json","6e061d1a0511987da657be13c5e4b2886a7bb096b8e862d06c7c6b82f779e1f7")
    sim_replay = pinned(PROJECT/"examples/r3-c0006-13316-motor-replay.json",
                        "bc78ed1572321aa8be36410f83c6735049ad026993d5d3e22f9874f11505542b")
    need(sim_replay["source"]==CLOSED and sim_replay["native"]==closed["files"]["native-control.npz"]
         and sim_replay["trajectory"]==closed["files"]["trajectory.npz"] and sim_replay["mismatches"]==0
         and not sim_replay["single_writer_proven"] and not sim_replay["direct_substep_feedback"],
         "replay identity")
    def get(key):
        return json.loads((source/(key+".json")).read_bytes())

    meta, result, calls, grip, gains = map(get, ("minimal","result","tools","grip-audit","gains"))
    need(result["accepted"] and result["simulation_only"] and not result["robot_output"]
         and audited["classification"]=="development_only" and audited["episode"]==closed["episode"]
         and audited["candidate"]==PROGRAM and grip["accepted"] and all(grip["gates"].values())
         and meta["owner"]=="Metatron" and meta["body_dofs"]==29 and meta["actor_hz"]==50
         and meta["fingers"]=="Revo2" and not meta["arm_servo"] and not meta["auxiliary_torque"]
         and meta["history"]=="submitted" and meta["history_samples"]==8 and not meta["incomplete"],
         "simulation scope")
    need([v["skill"] for v in calls[:6]]==["observe","change_stance","observe","preview_bimanual",
         "move_bimanual","push_bimanual"],"call order")
    stance, vision, preview, move=[r["output"] for r in calls[1:5]]
    vision = vision["observation"]["vision"]
    need(vision["registered"] and not vision["stale"] and not vision["calibration_qualified"]
         and vision["frame_id"]==preview["observation_id"] and move["completed"]
         and calls[3]["args"]==dict(observation_id=vision["frame_id"])
         and calls[4]["args"]==dict(plan_id=preview["plan_id"]), "frame and plan")
    rig=pinned(ROOT/"data/hardware/put_cup-20261217/metatron/robot37.json", ROBOT_PIN)
    c=rig["control"]
    names=rig["joint_names"]
    ankle_distance,_=geometry()
    scene=ROOT/"data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb"
    need(sha(scene.read_bytes())==MODEL_PIN,"axis model")
    m=mj.MjModel.from_binary_path(str(scene))
    j=m.actuator_trnid[:,0]
    need(m.nu==41 and np.all(j>=0) and m.nq==101 and m.nv==97 and
         [m.joint(k).name.split("/")[-1] for k in j[:29]]==names and
         all(("/revo2_"+side+"/") in m.joint(k).name for side,group in
             [("right",j[29:35]),("left",j[35:])] for k in group),"axis layout")
    cols,vel=m.jnt_qposadr[j[:29]],m.jnt_dofadr[j[:29]]
    with np.load(source/"native-control.npz", allow_pickle=False) as f:
        a,raw,history,last=(f[k] for k in ("packets","raw","previous_actions","last_submitted"))
    with np.load(source/"trajectory.npz", allow_pickle=False) as f:
        initial,states,ctrl,phase,opp,loads,feet=(f[k] for k in (
            "initial","states","controls","phases","opposed","loads","feet"))
    n=len(a)
    need(n==meta["inferences"]==meta["committed"]==len(states)==len(phase) and a.shape==(n,161)
         and len(ctrl)==8*n==meta["substeps"] and ctrl.shape[1]==41 and
         all(np.isfinite(z).all() for z in (a,raw,history,states,ctrl,loads,feet)),"length or nonfinite")
    need(np.array_equal(initial[cols],a[0,88:117]) and np.array_equal(states[:-1,0],a[1:,0])
         and np.array_equal(states[:-1,1:102][:,cols],a[1:,88:117])
         and np.array_equal(states[:-1,102:][:,vel],a[1:,117:146])
         and np.max(abs(a[:,0]-.02*np.arange(n)))<1e-8,"packet continuity")
    need(np.array_equal(np.clip(raw,*m.jnt_range[j[:29]].T),a[:,1:30]) and
         np.all(a[:,30:59].astype("f")==np.array(c["stiffness"],"f")) and
         np.all(a[:,59:88].astype("f")==np.array(c["damping"],"f")) and
         np.array_equal(last.ravel(),a[-1,1:88]),"target or native gain")
    prior=np.vstack((a[0,88:117],a[:-1,1:30]))
    need(np.array_equal(((prior-c["pd_action_offset"])/c["action_scale"]).astype("f"),history),
         "previous action")
    limits=np.asarray(c["effort_limits"])
    estimate=(a[:,1:30]-a[:,88:117])*a[:,30:59]-a[:,117:146]*a[:,59:88]
    ratio=abs(estimate)/limits
    motor_ratio=abs(ctrl[:,:29]*gains["gear"])/limits
    changed=np.any(raw!=a[:,1:30],axis=1)
    need(changed.sum()==meta["limited"], "limit count")
    segments={}
    for label in ("change_stance","stance_settle","raise","over","lower","grip","secure","push"):
        idx=np.flatnonzero(phase==label)
        need(len(idx)==meta["phase_counts"][label] and np.all(np.diff(idx)==1),"phase "+label)
        segments[label]=(int(idx[0]),int(idx[-1])+1)
    begin,end=segments["raise"][0],segments["push"][0]
    fixed=segments["change_stance"][1]
    need(abs(calls[4]["end_s"]-end*.02)<1e-7 and segments["secure"][1]==end and
         "change_stance" not in phase[fixed:end] and "push" not in phase[fixed:end],"stationary slice")
    spacing=ankle_distance(a[:,88:103])
    def section(first,stop):
        sl=slice(first*8,stop*8)
        v=ratio[first:stop]
        peak,axis=np.unravel_index(v.argmax(),v.shape)
        return dict(first_policy_tick=first,stop_tick_exclusive=stop,policy_ticks=stop-first,
                    motor_rows=(stop-first)*8,seconds=(stop-first)/50,limited_packets=int(changed[first:stop].sum()),
                    peak_historical_pd_ratio=v[peak,axis], peak_axis=names[axis], peak_tick=first+peak,
                    peak_recorded_control_times_gear_ratio=motor_ratio[sl].max(),
                    over_historical_limit_packets=int(np.any(v>1,axis=1).sum()),
                    min_support_n=loads[sl].min(0),both_opposed_rows=int(opp[sl].all(axis=1).sum()),
                    peak_foot_change_mm=1000*np.linalg.norm(feet[sl]-feet[first*8],axis=2).max(0),
                    peak_ankle_distance_change_mm=abs(spacing[first:stop]-spacing[first]).max())
    stages={k:section(*segments[k]) for k in ("raise","over","lower","grip","secure")}
    whole=section(fixed,end)
    need(stages["secure"]["both_opposed_rows"]==grip["both"]==grip["samples"] and
         np.allclose(whole["min_support_n"],grip["minimum_foot_N"],rtol=0,atol=1e-9) and
         np.allclose(whole["peak_foot_change_mm"],grip["peak_foot_motion_mm"],rtol=0,atol=1e-9),
         "independent result drift")
    return dict(schema="chair3-grip-archive/1",simulation_only=True, new_experiments=0,
                closed_sha256=CLOSED, files=len(closed["files"]),program=PROGRAM,
                calibration_qualified=vision["calibration_qualified"], frame=vision["frame_id"],
                plan=preview["plan_id"], preceding_change_xy_m=stance["actual_xy_m"],
                preceding_change_yaw_rad=stance["actual_yaw_rad"],fixed_from_start=False,
                full_policy_ticks=n, full_previous_actions_verified=n, full_q_dq_transitions=n-1,
                total_limited=int(changed.sum()), archived_sim_motor_checks=sim_replay["body_axis_checks"],
                single_writer_proven=False, independent_substep_receipts=False, physical_grip_verified=None,
                fixed_through_secure=whole, reach_to_secure=section(begin,end),stages=stages,
                field_commands=0,hardware_ready=False)


if __name__=="__main__":
    sys.stdout.write(encode(review()))
