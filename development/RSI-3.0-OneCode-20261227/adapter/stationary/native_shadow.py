"""Run independent cold first proposals on saved feedback. No command transport, no actuation or history commit."""
from __future__ import annotations

import contextlib
import copy
import importlib
import io
import json
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
PROJECT = HERE.parents[1]
sys.path.insert(0,str(ROOT/"data/validation/rsi-compact-20261224/sim-deps"))
os.environ.update(MUJOCO_GL="disable", CUDA_VISIBLE_DEVICES="", USE_GPU="0")

from measured import reconstruct, read_pin, need, encode, sha
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
import rsi_sim2real as package
from rsi_sim2real import metatron_runtime as runtime


def verify():
    release = read_pin(PROJECT/"runs/r3-c0006-13316/release.json",
                       "9ee7195be2238e73248a3a5bff3a79e4c740ed543a7402ac6d486df61d1b736e")
    source = ROOT / "data/validation/compact-push-20261224/records/r08/rsi_sim2real"
    package.__path__.insert(0,str(source))
    # The loader's workspace-relative release paths are valid under src. The
    # loader and encoder have the exact bytes in the closed release. Import
    # the release-specific control code from r08 rather than a moving tree.
    modules = {}
    for key in ("metatron_runtime","metatron_walk","direct_pose","tracking","minimal","native_plant"):
        path = source/(key+".py")
        pin = release["files"]["rsi_sim2real/"+key+".py"]
        need(sha(path.read_bytes()) == pin, "changed source: "+key)
        module = importlib.import_module("rsi_sim2real."+key)
        need(sha(Path(module.__file__).read_bytes()) == pin, "unexpected module: "+key)
        modules[key] = module
    need(modules["minimal"].control_manifest()==release["control"] and release["control"]["simulation_only"],
         "native contract")
    need(mj.__version__=="3.3.6", "model ABI")
    model_path=ROOT/"data/validation/agent-hand-20261215/dev/b64/worker/runtimes/chair_alone/model.mjb"
    need(ROOT in model_path.resolve().parents and sha(model_path.read_bytes())==release["models"]["chair_push"],
         "model changed")
    return release, modules["native_plant"], mj.MjModel.from_binary_path(str(model_path))


def yaw(r):
    return np.arctan2(r[1,0],r[0,0])


def quaternion(wxyz):
    norm = np.linalg.norm(wxyz)
    need(abs(norm-1)<1e-4,"IMU norm")
    return wxyz/norm


def project(data, w):
    t0 = data["estimate"][0]
    j = int(np.searchsorted(data["p"][:,1], t0, "right"))
    while j < len(data["p"]):
        k = np.searchsorted(data["estimate"], data["p"][j,1], "right") - 1
        if (k>=0 and data["t"][k]<=data["p"][j,0]
                and data["p"][j,1]-data["estimate"][k] <= 2_500_000):
            break
        j += 1
    need(j < len(data["p"]), "no common start")
    xyzq = data["pose_value"][j]
    ori = quaternion(data["imu"][k,:4])
    delta = yaw(Rot.from_quat(np.roll(ori,-1)).as_matrix())-yaw(Rot.from_quat(xyzq[3:]).as_matrix())
    rot = Rot.from_euler("z",delta)
    d=w.data
    d.qpos[:3]=0.
    d.qpos[3:7]=ori
    d.qpos[w.q]=data["qv"][k,:,0]
    w.sense(d.qpos,d.qvel,0.)
    height = -w.floor_z()
    # Model sole geometry supplies a relative Z datum only, never foot force.
    zero = xyzq[:3].copy()
    xyz = rot.apply(data["pose_value"][:,:3]-zero)
    xyz[:,2]+=height
    return xyz, dict(first_vio_index=int(j), base_tick=data["tick"][k], model_height_m=height,
                     source_alignment_residual_us=(data["p"][j,1]-data["estimate"][k])/1e3,
                     yaw_offset_rad=float(delta), support_load_verified=None)


def run():
    release, plant, model = verify()
    series = reconstruct()
    policy, cfg = runtime.policy_from_release(diagnostic_cpu=True)
    rig=read_pin(ROOT/"data/hardware/put_cup-20261217/metatron/robot37.json",
                 "7c882e56e2238830ed11dd0bea254c8c1c72251776c3e64c8363065391876f82")
    limits=np.asarray(rig["control"]["effort_limits"])
    need(list(cfg["joint_names"])==rig["joint_names"] and (limits>0).all()
         and limits.shape==(29,), "diagnostic effort axes")
    need(policy.graph.get_providers()==["CPUExecutionProvider"] and len(policy.inputs)==37
         and cfg["graph_sha256"]==release["graph"], "unexpected inference provider")
    layout = plant.BodyLayout(model,mj.MjData(model))
    shell = runtime.Walker(model,layout,runtime=(None,cfg))
    world, basis = project(series,shell)
    need(len(series["test_rows"])>0,"no usable offline probes")
    trials=[]
    for step, i in zip(series["test_slots"],series["test_rows"]):
        # Each case is a new isolated first sample, with a fresh input buffer
        # and history. The immutable ORT graph instance can be reused.
        p=copy.copy(policy)
        p.inputs={name:a.copy() for name,a in policy.inputs.items()}
        p.yesterday=copy.copy(policy.yesterday)
        p.previous=policy.previous.copy()
        w=runtime.Walker(model,layout,runtime=(p,cfg))
        d=w.data
        vi=series["paired_vio"][i]
        need(vi>=basis["first_vio_index"] and series["p"][vi,0]<=series["t"][i], "future VIO")
        d.qpos[:3]=world[vi]
        d.qpos[3:7]=quaternion(series["imu"][i,:4])
        d.qpos[w.q]=series["qv"][i,:,0]
        d.qvel[w.v]=series["qv"][i,:,1]
        d.qvel[3:6]=series["imu"][i,4:]
        w.sense(d.qpos,d.qvel,0.)
        log={}
        native=w.bind_native(log,require_cuda=False)
        measured=w.measured()[0]
        need(measured.shape==(5,4,4) and np.allclose(native.last,measured,atol=1e-12,rtol=0),
             "measured marker order")
        prior=p.previous.copy()
        packet=native.command(w,"hold")
        seq=native.samples(packet)
        need(packet.shape==(3,29) and seq.shape==(8,3,29) and np.isfinite(seq).all()
             and np.isfinite(packet).all() and not packet.flags.writeable, "packet")
        need(np.array_equal(p.inputs["noisy_dof_pos"][0],d.qpos[w.q].astype(np.float32))
             and np.array_equal(p.inputs["noisy_dof_vel"][0],d.qvel[w.v].astype(np.float32))
             and np.array_equal(p.inputs["noisy_anchor_rot"][0],np.roll(d.xquat[w.torso],-1).astype(np.float32))
             and np.array_equal(p.inputs["noisy_root_local_ang_vel"][0],d.qvel[3:6].astype(np.float32)),
             "sensor mapping")
        for field in ("dof_pos","dof_vel","anchor_rot","root_local_ang_vel","raw_actions"):
            hist=p.inputs["noisy_historical_"+field][0]
            value=prior if field=="raw_actions" else p.inputs["noisy_"+field][0]
            need(len(hist)==8 and np.all(hist==value), "history seed "+field)
        try:
            native.command(w,"hold")
        except RuntimeError as ex:
            need(str(ex)=="previous action has not reached the motors", "unexpected stop")
        else:
            raise RuntimeError("unconfirmed advance")
        need(len(p.yesterday)==0 and np.array_equal(p.previous,prior)
             and native.stats["committed"]==0 and native.stats["inferences"]==1, "history committed")
        q = d.qpos[w.q]
        error = np.abs(packet[0]-q)
        inc = np.abs(np.diff(np.vstack([q,seq[:,0,:]]),axis=0))
        ax = int(error.argmax())
        # Compare only with the legacy pre-submit formula using this same input.
        # No next-state prediction, new limit, clamping, or change to the native packet.
        need(np.max(abs(packet[1]-rig["control"]["stiffness"]))<.001 and
             np.max(abs(packet[2]-rig["control"]["damping"]))<.001, "gain drift")
        estimate=packet[1]*(packet[0]-q)-packet[2]*d.qvel[w.v]
        ratio=abs(estimate)/limits
        j=int(ratio.argmax())
        wrist=rig["joint_names"].index("right_wrist_pitch_joint")
        trials.append(dict(slot=int(step), tick=int(series["tick"][i]), vio_row=int(vi),
                           proposal_digest=sha(packet.astype("<f8").tobytes()),
                           historical_effort_ratio=float(ratio[j]), effort_axis=rig["joint_names"][j],
                           right_wrist_pitch_ratio=float(ratio[wrist]), predicted_nm=float(estimate[j]),
                           feedback_peak_ratio=float(max(abs(series["qv"][i,:,2])/limits)),
                           max_position_delta_rad=float(error[ax]), max_axis=cfg["joint_names"][ax],
                           expansion_max_step_rad=float(inc.max()), span=int(native.ramps[0]),
                           limited=int(native.stats["limited"])))
    peak=max(trials,key=lambda row:row["max_position_delta_rad"])
    effort=max(trials,key=lambda row:row["historical_effort_ratio"])
    return dict(schema="chair3-archived-first-proposals/1",runtime="ONNX Runtime CPU",source="r3-c0006-13316",
                evidence="separate first proposals, standing hold reference from measured five points",
                alignment=basis, controls=release["control"], graph_sha256=cfg["graph_sha256"],
                inputs=37, body_axes=29, policy_hz=50, inspected_checks=300,
                independent_first_packets=len(trials), unavailable=300-len(trials),
                expanded_rows=8*len(trials), proposal_limits=sum(v["limited"] for v in trials),
                gain_checked=len(trials), unconfirmed_next_call_blocked=len(trials),
                historical_comparison=dict(same_sample_only=True, peak=effort,
                    over_limit=sum(v["historical_effort_ratio"]>1 for v in trials),
                    wrist_peak_ratio=max(v["right_wrist_pitch_ratio"] for v in trials),
                    observed_telemetry_peak_ratio=max(v["feedback_peak_ratio"] for v in trials)),
                maximum=peak, maximum_expansion_rad=max(v["expansion_max_step_rad"] for v in trials),
                history_commits=0, physical_commands=0, hardware_ready=False, control_acquired=False,
                live_loop_tested=False, closed_loop_tested=False, evidence_rows=trials)


if __name__=="__main__":
    with contextlib.redirect_stdout(io.StringIO()):
        summary=run()
    sys.stdout.write(encode(summary))
