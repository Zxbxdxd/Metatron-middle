"""g0001 sensor-to-FK and first-input CPU diagnostic. Closed local records only, no actuator or scene stepping."""
import contextlib
import copy
import hashlib
import importlib
import io
import json
import os
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
PROJECT=HERE.parents[1]
ENV=ROOT/"data/validation/rsi-compact-20261224"
sys.path[:0]=[str(f) for f in (HERE,ROOT/"src",ROOT/"extensions",ENV/"sim-deps",ENV/"agent-deps",
          ROOT/"data/baselines/RSI-Baseline-1.0/dependencies/RPent")]
os.environ.update(MUJOCO_GL="disable",CUDA_VISIBLE_DEVICES="",USE_GPU="0",
                  OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",MKL_NUM_THREADS="1")
import numpy as np
import feedback
import preflight as p
from preflight import ensure,site

RUN=PROJECT/"runs/r3-g0001-13316"
RELEASE="8b9678c4828f22617795241c0194183f36ee60479aa20453f0ed5abd5a12aff2"
BINDING="05cd4e22fc2d82e4e80ae62efd5891a7a8f3d15bdbc3725c2e4513aaf0c7326b"


def resolve():
    ensure(site.fingerprint(RUN/"binding.json")==BINDING and site.fingerprint(RUN/"release.json")==RELEASE,
           "g0001_release_drift")
    seal=json.loads((RUN/"binding.json").read_bytes())
    release=json.loads((RUN/"release.json").read_bytes())
    evidence=json.loads((p.GATE/"evidence/binding.json").read_bytes())
    ensure(seal["task"]==p.TASK and seal["original"]==evidence["source_release"] and
           seal["program"]==p.PROGRAM and seal["release_sha"]==RELEASE and
           seal["robot_output"] is release["robot_output"] is False and
           release["control"]==evidence["control"] and seal["simulation_only"] is True,
           "wrong_diagnostic_runtime")
    ensure(site.fingerprint(site.MODEL)==release["models"][p.TASK] and
           site.fingerprint(site.METATRON/"robot37.json")=="7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82",
           "model_or_registry_drift")
    # Use the deployment's bytes. The unversioned minimal.py and tracking.py in src differ.
    src=ROOT/"data/validation/compact-push-20261224/records/r08/rsi_sim2real"
    modules=("metatron_runtime","metatron_walk","direct_pose","tracking","minimal","native_plant",
             "free_arm_arrival","compact_approach")
    for k in modules:
        expected=release["files"]["rsi_sim2real/"+k+".py"]
        ensure(site.fingerprint(src/(k+".py"))==expected,"native_source_"+k)
        if k in ("metatron_runtime","metatron_walk"):
            ensure(site.fingerprint(ROOT/"src/rsi_sim2real"/(k+".py"))==expected,"native_loader_"+k)
    import mujoco as mj
    import rsi_sim2real
    from rsi_sim2real import metatron_runtime as runtime
    rsi_sim2real.__path__.insert(0,str(src))
    profile="631c444131fe92842ca2d8141983cecaa968a97bd98fb8c210ee253ee249fd34"
    ensure(site.fingerprint(ROOT/"src/rsi_sim2real/paired_profile.py")==profile,"paired_profile")
    bundle={}
    for k in modules:
        module=importlib.import_module("rsi_sim2real."+k)
        ensure(site.fingerprint(Path(module.__file__))==release["files"]["rsi_sim2real/"+k+".py"],"module_"+k)
        bundle[k]=module
    ensure(site.fingerprint(Path(sys.modules["rsi_sim2real.paired_profile"].__file__))==profile,"profile_origin")
    ensure(bundle["minimal"].control_manifest()==release["control"] and mj.__version__=="3.3.6",
           "manifest_or_model_ABI")
    ensure(site.fingerprint(site.STATION/"native_shadow.py")==
           "f2d5e99dd471e3a458577d9c26ed7e2dd5cb12a353928c72534e3c2da72cf3f1","alignment_helper")
    from native_shadow import project,quaternion
    model=mj.MjModel.from_binary_path(str(site.MODEL))
    layout=bundle["native_plant"].BodyLayout(model,mj.MjData(model))
    cfg=json.loads((site.METATRON/"robot37.json").read_bytes())
    ensure(cfg["graph_sha256"]==release["graph"]==evidence["graph"],"model_id")
    return runtime,model,layout,cfg,project,quaternion


def bind_sample(w,qv,imu,quaternion,position=None):
    # origin is the *local pelvis* for relative FK, never fill in absent world measurements.
    d=w.data
    d.qpos[:3]=0. if position is None else position
    d.qpos[3:7]=quaternion(imu[:4])
    d.qpos[w.q]=qv[:,0]
    d.qvel[w.v]=qv[:,1]
    d.qvel[3:6]=imu[4:]
    w.sense(d.qpos,d.qvel,0.)
    five=w.measured()[0]
    ensure(five.shape==(5,4,4) and np.isfinite(five).all() and
           np.allclose(np.linalg.det(five[:,:3,:3]),1,atol=1e-8,rtol=0),"five_point_FK")
    return five


def propose(runtime,model,layout,cfg,policy,series,i,position,quaternion):
    # Never advance or commit. Each input is a separate cold first policy invocation.
    actor=copy.copy(policy)
    actor.inputs={key:value.copy() for key,value in policy.inputs.items()}
    actor.yesterday=copy.copy(policy.yesterday)
    actor.previous=policy.previous.copy()
    w=runtime.Walker(model,layout,runtime=(actor,cfg))
    points=bind_sample(w,series["qv"][i],series["imu"][i],quaternion,position)
    native=w.bind_native({},require_cuda=False)
    # Native._history seeds raw_action from the measured pose while binding.
    # Check the analytic seed independently of the policy's initially empty buffer.
    prior=((series["qv"][i,:,0]-np.asarray(cfg["control"]["pd_action_offset"]))/
           np.asarray(cfg["control"]["action_scale"])).astype(np.float32)
    ensure(np.array_equal(actor.previous,prior),"native_bind_seed")
    ensure(np.allclose(native.last,points,rtol=0,atol=1e-12),"marker_binding")
    packet=native.command(w,"hold")
    seq=native.samples(packet)
    ensure(packet.shape==(3,29) and seq.shape==(8,3,29) and np.isfinite(packet).all() and
           np.isfinite(seq).all() and not packet.flags.writeable and not seq.flags.writeable,
           "native_packet")
    ensure(np.array_equal(actor.inputs["noisy_dof_pos"][0],series["qv"][i,:,0].astype("f")) and
           np.array_equal(actor.inputs["noisy_dof_vel"][0],series["qv"][i,:,1].astype("f")) and
           np.array_equal(actor.inputs["noisy_root_local_ang_vel"][0],series["imu"][i,4:].astype("f")) and
           np.array_equal(actor.inputs["noisy_anchor_rot"][0],np.roll(w.data.xquat[w.torso],-1).astype("f")),
           "sensor_to_graph")
    for field in ("dof_pos","dof_vel","anchor_rot","root_local_ang_vel","raw_actions"):
        history=actor.inputs["noisy_historical_"+field][0]
        val=prior if field=="raw_actions" else actor.inputs["noisy_"+field][0]
        ensure(len(history)==8 and np.all(history==val),"history_seed_"+field)
    try:
        native.command(w,"hold")
    except RuntimeError as e:
        ensure(str(e)=="previous action has not reached the motors","history_guard")
    else:
        raise RuntimeError("advanced_without_confirmation")
    ensure(native.stats["committed"]==0 and len(actor.yesterday)==0 and np.array_equal(actor.previous,prior),
           "unexpected_history_mutation")
    delta=np.abs(packet[0]-series["qv"][i,:,0])
    return dict(digest=hashlib.sha256(packet.astype("<f8").tobytes()).hexdigest(),
                peak_axis=cfg["joint_names"][int(delta.argmax())],peak_delta_rad=float(delta.max()),
                native_limited=int(native.stats["limited"]))


def analyze(out,filename):
    snap=json.loads((out/filename).read_bytes())
    series=feedback.read(out,snap)
    stat,slots=feedback.schedule(series,20_000_000)
    due,indices,ok,paired=slots
    runtime,model,layout,cfg,project,quaternion=resolve()
    from rsi_vision import insight9
    w=runtime.Walker(model,layout,runtime=(None,cfg))
    camera=insight9.camera_config()
    ensure(camera["profile_sha256"]==snap["optics"]["profile"] and not camera["calibration_qualified"],
           "camera_binding")
    poses=series["history"]["vio"]
    anchor=None
    policy=None
    if paired.any():
        ensure(series["pose_values"] is not None and len(poses)==len(series["pose_values"]),"invalid_vio")
        history=series["history"]["body"]
        world,anchor=project(dict(estimate=history[:,1],p=poses,t=history[:,0],pose_value=series["pose_values"],
                                 imu=series["imu"],qv=series["qv"],tick=series["tick"]),w)
        policy,graph_cfg=runtime.policy_from_release(diagnostic_cpu=True)
        ensure(policy.graph.get_providers()==["CPUExecutionProvider"] and len(policy.inputs)==37 and
               graph_cfg==cfg,"diagnostic_cpu_graph")
    evidence=[]
    rows=[]
    for n,ts in enumerate(due):
        if not ok["body"][n]:continue
        i=indices["body"][n]
        ensure(i>=0 and series["history"]["body"][i,0]<=ts,"future_body")
        five=bind_sample(w,series["qv"][i],series["imu"][i],quaternion)
        # Keep native torso roll, pitch and yaw. Only relative optical geometry in this step.
        head=np.stack([insight9.mounted(lens,five[0,:3,3],five[0,:3,:3]) for lens in (camera,camera["depth"])])
        wrists=np.asarray([runtime.matrix(w.data,j) for j in w.wrists])
        mounts=np.asarray([runtime.matrix(w.data,j) for j in w.palms])
        ensure(np.allclose(wrists@w.marker,five[3:,:],rtol=0,atol=1e-12),"hand_marker_is_not_wrist")
        item=dict(slot=n+1,tick=int(series["tick"][i]),time_ns=int(ts),
             FK_sha256=hashlib.sha256(np.vstack([five,wrists,mounts,head]).astype("<f8").tobytes()).hexdigest(),
             palm_span_m=float(np.linalg.norm(mounts[0,:3,3]-mounts[1,:3,3])),
             torso_angle_deg=float(np.degrees(np.arccos(np.clip(five[0,2,2],-1,1)))))
        rows.append(item)
        if not paired[n]:continue
        vi=indices["vio"][n]
        if vi<anchor["first_vio_index"]:continue
        for k in ("left","right","vio"):
            j=indices[k][n]
            ensure(j>=0 and series["history"][k][j,0]<=ts,"future_"+k)
            if k!="vio":
                values=series["hands"][k][j]
                ensure(values.shape==(6,4) and not values[:,3].any() and np.isfinite(values).all(),
                       "invalid_hand_feedback")
        proposal=propose(runtime,model,layout,cfg,policy,series,i,world[vi],quaternion)
        evidence.append({**proposal,"tick":item["tick"],"slot":n+1,
                         "indices":{k:int(indices[k][n]) for k in feedback.STATES}})
    ensure(len(rows)==stat["body_candidates"],"FK_coverage")
    return dict(schema="g0001-native-input-review/1",task=p.TASK,program=p.PROGRAM,release=RELEASE,
        source=str(out.relative_to(ROOT)),source_sha256=site.fingerprint(out/filename),
        actor="independent CPU first proposals only" if policy is not None else "no paired input",
        real_device_feedback=True,executed_motion=False,closed_loop=False,physical_commands=0,
        owner_bound=False,history_commits=0,acquisitions=0,foot_load_N=None,stationary_ready=None,
        timing=feedback.summarize(series),axes=29,graph_sha256=cfg["graph_sha256"],FK_frames=len(rows),
        FK_coordinates="pelvis origin, measured IMU, torso, both ankles and two policy markers",
        computed_optical_poses=2*len(rows),field_camera_qualified=None,
        policy_hz=50,actor_inputs=37 if policy is not None else None,
        first_proposals=len(evidence),expanded_rows=8*len(evidence),
        native_limits=sum(v["native_limited"] for v in evidence),
        no_ack_second_calls_blocked=len(evidence),
        highest_delta=max(evidence,key=lambda x:x["peak_delta_rad"]) if evidence else None,
        reference_basis=anchor,FK=rows,proposals=evidence)


def main():
    ensure(len(sys.argv)==2,"expects one local snapshot folder")
    out=Path(sys.argv[1]).resolve(strict=True)
    top=ROOT/"data/hardware"
    root=out.parent if out.name in ("after_hands","after_vio") else out
    ensure(root.parent==top and root.name.startswith("chair3-preflight-"),"local field folder required")
    receipt=json.loads((root/"receipt.json").read_bytes())
    ensure(receipt["task"]==p.TASK and receipt["verification"]["program"]==p.PROGRAM and
           receipt["control_acquired"] is False and receipt["adapter_motor_commands"]==0,
           "not_a_closed_g0001_read")
    fn="before.json" if out==root else "summary.json"
    ensure((out/fn).resolve()==out/fn,"snapshot_symlink")
    ref="snapshot" if out==root else "after"
    ensure(receipt[ref]==json.loads((out/fn).read_bytes()),"not_the_recorded_snapshot")
    with contextlib.redirect_stdout(io.StringIO()):
        result=analyze(out,fn)
    sys.stdout.write(site.diagnose.encode(result))


if __name__=="__main__":
    main()
